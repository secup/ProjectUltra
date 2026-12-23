#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <span>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

RobustShape shapeOf(std::uint8_t code) {
    return robustDataShape(*rungOfCode(RungCode{code}));
}

// The spread read's tail past a one-member rung-1 burst at the widest spans rx gives it (three
// lock spreads and the steepest clocks over the burst, the phantom CFO, the whole drift span):
// SpreadDemodulator::tailSamples there, rounded up, as measured (24.6 ms: its paths' search span,
// the drift's reach over the frame, its noise delays and its reference). A change to the spread
// search or to the spans rx gives it moves it.
constexpr SampleTime kRungOneTail = 1182;

// One burst of `members` data frames of `sent` under an UpDown chirp, then quiet.
Transmission burstOf(const RobustShape& sent, std::size_t members) {
    std::vector<std::vector<std::uint8_t>> infos;
    infos.reserve(members);
    for (std::size_t k = 0; k < members; ++k)
        infos.push_back(test::randomInfo(sent.code.info_bits / 8, 40 + k));
    Transmission transmission;
    test::appendMarkedBurst(transmission, sent, 1.0, infos, sync::ChirpOrder::UpDown);
    transmission.audio.resize(
        transmission.audio.size() + 4 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    return transmission;
}

struct Received {
    std::vector<RxEvent> events;
    std::size_t held = 0;
};

// `heard` pushed in pieces of 0.1 s, under the burst named `named` and `others`.
Received receive(const Heard& heard, const Transmission& sent,
                 const std::vector<RobustShape>& shapes, const BurstExpectation& named,
                 std::vector<BurstExpectation> others) {
    RobustReceiver receiver(Band::Wide, shapes, test::sentBlocks(sent.infos));
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                             .known = {},
                             .burst = named,
                             .other_bursts = std::move(others)},
                            0);
    Received received;
    constexpr auto kPiece = static_cast<std::size_t>(kSampleRateHz / 10.0);
    const std::span<const float> audio(heard.audio);
    for (std::size_t at = 0; at < audio.size(); at += kPiece)
        receiver.push(audio.subspan(at, std::min(kPiece, audio.size() - at)), received.events);
    receiver.finish(received.events);
    received.held = receiver.heldReceptions();
    return received;
}

// Every member decoded as itself at `shape`, in order, the last marked.
void checkDecodedAt(const Received& received, const Transmission& sent, const RobustShape& shape) {
    CHECK(received.events.size() == sent.infos.size());
    for (std::size_t k = 0; k < received.events.size() && k < sent.infos.size(); ++k) {
        const RxEvent& event = received.events[k];
        CHECK(event.kind == RxEventKind::FrameDecoded && event.member == k);
        CHECK(sameShape({.modulation = event.modulation, .code = event.code}, shape));
        CHECK(event.info == sent.infos[k]);
        CHECK(event.last == (k + 1 == received.events.size()));
    }
}

}  // namespace

// The sender stepped to DQPSK on its own (docs/design/link.md) while the mark still names rung 2
// (spread R3/7): the first frame decodes as DQPSK, a burst other_bursts lists, and every member
// follows at DQPSK's places. Without other_bursts the first frame stands alone, as a control frame
// would, and the rest of the burst is lost.
ULTRA_TEST(aBurstOpensAtTheShapeItsFirstFrameDecodes) {
    const RobustShape half = shapeOf(2);
    const RobustShape dqpsk = shapeOf(3);
    const Transmission sent = burstOf(dqpsk, 4);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 5.0, .seed = 3});
    const std::vector<RobustShape> shapes{half, dqpsk};
    const BurstExpectation named{.member = half, .members = 4};
    checkDecodedAt(receive(heard, sent, shapes, named, {named, {.member = dqpsk, .members = 4}}),
                   sent, dqpsk);
    const Received alone = receive(heard, sent, shapes, named, {});
    CHECK(alone.events.size() == 1);
}

// The mark names DQPSK, the sender sent rung 1 (the spread modem): while the first frame waits for
// rung 1's length (10.5 s) the members at DQPSK's places are read ahead and refused. Once it
// decodes as rung 1 they are dropped with their holds and the members are read at rung 1's
// places: both decode, and nothing stays held.
ULTRA_TEST(membersReadAheadAtTheNamedPlacesAreDroppedForTheDecodedShape) {
    const RobustShape longest = shapeOf(1);
    const RobustShape dqpsk = shapeOf(3);
    const Transmission sent = burstOf(longest, 2);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 5.0, .seed = 4});
    const Received received =
        receive(heard, sent, {dqpsk, longest}, {.member = dqpsk, .members = 4},
                {{.member = longest, .members = 2}, {.member = dqpsk, .members = 4}});
    checkDecodedAt(received, sent, longest);
    CHECK(received.held == 0);
}

// A burst of one member whose data never reached the air, under a mark naming it, ends in exactly
// one event, refused, reported at the named shape and marked last: not before the longest shape's
// frame has arrived (its first frame is tried as every shape), and by the burst's last place plus
// closureLag. Nothing follows it. For rung 1, the longest shape, that is the decision lag plus the
// chirp's stretch (29), the rounding (2) and the spread read's tail (kRungOneTail); a DQPSK burst
// waits for rung 1's length.
ULTRA_TEST(anErasedBurstClosesOnceWithinItsClosureLag) {
    const RobustShape longest = shapeOf(1);
    const std::vector<RobustShape> shapes{longest, shapeOf(2), shapeOf(3)};
    const auto chirp = static_cast<std::size_t>(2 * sync::sweepSpacingSamples(sync::kWideChirp));
    for (const RobustShape& sent_shape : {longest, shapeOf(3)}) {
        Transmission sent = burstOf(sent_shape, 1);
        sent.audio.resize(  // past rung 1's length after the chirp, whatever was sent
            sent.audio.size() + 10 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
        const auto member = static_cast<std::size_t>(frameSamples(Band::Wide, sent_shape));
        std::fill_n(sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.frame_starts[0] + chirp),
                    member, 0.0F);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 5.0, .seed = 5});
        const BurstExpectation named{.member = sent_shape, .members = 1};
        RobustReceiver receiver(Band::Wide, shapes, test::sentBlocks(sent.infos));
        std::vector<BurstExpectation> others;
        others.reserve(shapes.size());
        for (const RobustShape& shape : shapes)
            others.push_back({.member = shape, .members = 1});
        receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                                 .known = {},
                                 .burst = named,
                                 .other_bursts = std::move(others)},
                                0);
        const std::size_t first = heard.delay + sent.frame_starts[0] + chirp;
        const std::size_t longest_end =
            first + static_cast<std::size_t>(frameSamples(Band::Wide, longest));
        const std::size_t bound =
            first + member + static_cast<std::size_t>(receiver.closureLag(named));
        const std::span<const float> audio(heard.audio);
        std::vector<RxEvent> events;
        receiver.push(audio.first(longest_end - 1), events);
        CHECK(events.empty());
        receiver.push(audio.subspan(longest_end - 1, bound - (longest_end - 1)), events);
        CHECK(events.size() == 1);
        if (events.size() == 1) {
            CHECK(events[0].kind == RxEventKind::FrameFailed && events[0].last);
            CHECK(sameShape({.modulation = events[0].modulation, .code = events[0].code},
                            sent_shape));
        }
        receiver.push(audio.subspan(bound), events);
        receiver.finish(events);
        CHECK(events.size() == 1);
        if (sameShape(sent_shape, longest))
            CHECK(receiver.closureLag(named) == receiver.decisionLag() + 31 + kRungOneTail);
    }
}

}  // namespace ultra::rx
