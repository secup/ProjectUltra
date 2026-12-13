#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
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
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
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

// The sender stepped to DQPSK on its own (docs/design/link.md) while the mark still names 16-FSK
// R1/2: the first frame decodes as DQPSK, a burst other_bursts lists, and every member follows at
// DQPSK's places. Without other_bursts the first frame stands alone, as a control frame would, and
// the rest of the burst is lost.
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

// The mark names DQPSK, the sender sent 16-FSK R1/4: while the first frame waits for R1/4's
// length (10.5 s) the members at DQPSK's places are read ahead and refused. Once it decodes as
// R1/4 they are dropped with their holds and the members are read at R1/4's places: both decode,
// and nothing stays held.
ULTRA_TEST(membersReadAheadAtTheNamedPlacesAreDroppedForTheDecodedShape) {
    const RobustShape quarter = shapeOf(1);
    const RobustShape dqpsk = shapeOf(3);
    const Transmission sent = burstOf(quarter, 2);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 5.0, .seed = 4});
    const Received received =
        receive(heard, sent, {dqpsk, quarter}, {.member = dqpsk, .members = 4},
                {{.member = quarter, .members = 2}, {.member = dqpsk, .members = 4}});
    checkDecodedAt(received, sent, quarter);
    CHECK(received.held == 0);
}

}  // namespace ultra::rx
