#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "phy/ofdm.hpp"
#include "phy/robust.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

constexpr fec::CodeSpec kShort{.info_bits = 160, .air_bits = 648};
constexpr fec::CodeSpec kLong{.info_bits = 320, .air_bits = 1296};
constexpr std::array<RobustShape, 1> kDbpskOnly{
    {{.modulation = Modulation::Dbpsk, .code = kShort}}};
constexpr std::array<RobustShape, 4> kEveryShape{
    {{.modulation = Modulation::Dbpsk, .code = kShort},
     {.modulation = Modulation::Fsk16, .code = kShort},
     {.modulation = Modulation::Dbpsk, .code = kLong},
     {.modulation = Modulation::Fsk16, .code = kLong}}};

// The probe's six (tools/frame_probe): the engine's four, the fast Connect and the DQPSK control.
constexpr std::array<RobustShape, 6> kProbeShapes{
    {{.modulation = Modulation::Fsk16, .code = kLong},
     {.modulation = Modulation::Fsk16, .code = kShort},
     {.modulation = Modulation::Dbpsk, .code = kLong},
     {.modulation = Modulation::Dbpsk, .code = {.info_bits = 320, .air_bits = 648}},
     {.modulation = Modulation::Dbpsk, .code = kShort},
     {.modulation = Modulation::Dqpsk, .code = {.info_bits = 160, .air_bits = 656}}}};

struct Outcome {
    SampleTime start;
    RxEventKind kind;
    std::size_t copies;
    bool operator==(const Outcome&) const = default;
};

// Each frame's event, in the order the frames started.
std::vector<Outcome> outcomes(const test::Heard& heard, std::span<const RobustShape> shapes,
                              const Acceptance& accepts) {
    RobustReceiver receiver(sync::kWideChirp, shapes, accepts);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    std::vector<Outcome> seen;
    seen.reserve(events.size());
    for (const RxEvent& event : events)
        seen.push_back({.start = event.evidence.start, .kind = event.kind, .copies = event.copies});
    std::ranges::sort(seen, {}, &Outcome::start);
    return seen;
}

// Whether a decode joining `copies` receptions has come by the push that takes the stream to the
// last symbol's end of the frame starting at `start` plus decisionLag(): the receiver's promise for
// a frame it accepts, a joined copy's included.
bool joinedBy(const test::Heard& heard, std::span<const RobustShape> shapes,
              const Acceptance& accepts, std::size_t start, std::size_t copies) {
    RobustReceiver receiver(sync::kWideChirp, shapes, accepts);
    const std::size_t end =
        start + heard.delay +
        2 * static_cast<std::size_t>(sync::sweepSpacingSamples(sync::kWideChirp)) +
        phy::robustSymbols(Modulation::Dbpsk, kShort.air_bits) * phy::kRobustSymbolSamples;
    const auto by = static_cast<std::size_t>(static_cast<SampleTime>(end) + receiver.decisionLag());
    std::vector<RxEvent> events;
    receiver.push(std::span(heard.audio).first(std::min(by, heard.audio.size())), events);
    return std::ranges::any_of(events, [copies](const RxEvent& event) {
        return event.kind == RxEventKind::FrameDecoded && event.copies == copies;
    });
}

}  // namespace

// Copies of a short DBPSK frame 1 s apart, too weak to decode alone, join as they do when the
// receiver expects only their shape: a refused reading is offered to the next copy at once, not
// once the longest shape has refused it too (16-FSK 1296 ends after the next copy's DBPSK 648).
// Two copies at -8 dB, and three at -9 dB where the second joins nothing and the third both; under
// the engine's four shapes and the probe's six. The join is timely too: it has come by the last
// copy's end plus decisionLag(), not at the stream's end (a join deferred until its first copy
// is decided would come up to 5 s later, past session's answer envelope).
ULTRA_TEST(closeCopiesJoinWhateverShapesAreExpected) {
    for (const auto& [copies, snr_db] : {std::pair{2, -8.0}, std::pair{3, -9.0}}) {
        test::Transmission sent;
        for (int copy = 0; copy < copies; ++copy)
            test::appendFrame(sent, Modulation::Dbpsk, kShort, 1.0, 500);
        const test::Heard heard =
            test::overTheAir(sent.audio, test::Air{.snr_db = snr_db, .seed = 1});
        const Acceptance accepts = test::sentBlocks(sent.infos);
        const std::vector<Outcome> alone = outcomes(heard, kDbpskOnly, accepts);
        const auto count = static_cast<std::size_t>(copies);
        CHECK(alone.size() == count);
        if (alone.size() != count) continue;
        CHECK(alone.back().kind == RxEventKind::FrameDecoded && alone.back().copies == count);
        for (const std::span<const RobustShape> shapes :
             {std::span<const RobustShape>(kEveryShape),
              std::span<const RobustShape>(kProbeShapes)}) {
            CHECK(outcomes(heard, shapes, accepts) == alone);
            CHECK(joinedBy(heard, shapes, accepts, sent.frame_starts.back(), count));
        }
    }
}

namespace {

void checkControlRetry(const test::Transmission& sent, const test::Heard& heard,
                       std::size_t members, bool change_epoch) {
    const auto accepts = test::sentBlocks(sent.infos);
    const auto audio = std::span(heard.audio);
    const auto split = sent.frame_starts.back();
    RobustReceiver receiver(sync::kWideChirp, kEveryShape, accepts);
    Expectation expected{.accepts = accepts, .known = {}};
    if (members != 0)
        expected.ofdm_burst = OfdmBurstExpectation{.geometry = &phy::kWideOfdm,
                                                   .rung = {5},
                                                   .members = members,
                                                   .order = sync::ChirpOrder::UpDown,
                                                   .accepts = accepts};
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    receiver.push(audio.first(split), events);
    CHECK(!events.empty() && events.front().kind == RxEventKind::FrameFailed);
    // Three slots end before the retry. A full window is still open.
    CHECK(!events.empty() && events.back().last == (members != 13));
    CHECK(receiver.heldReceptions() > 0);
    if (change_epoch) receiver.setExpectation(expected, static_cast<SampleTime>(split));
    receiver.push(audio.subspan(split), events);
    receiver.finish(events);
    const auto score = test::score(sent, heard.delay, events);
    CHECK(score.decoded == 0 && score.unmatched == 0);
    CHECK(score.joined == (change_epoch ? 0U : 1U));
    if (!change_epoch)
        CHECK(std::ranges::any_of(events, [](const RxEvent& event) {
            return event.kind == RxEventKind::FrameDecoded && event.copies == 2;
        }));
}

}  // namespace

// Neither copy decodes alone. A shared chirp permits DATA, but only a decoded member
// rules out a control retry. Exercise both sides of the burst boundary at each gain.
ULTRA_TEST(weakControlCopiesJoinAcrossAnUnprovenBurst) {
    for (const double gain_db : {-40.0, 0.0, 10.0}) {
        test::Transmission sent;
        for (int copy = 0; copy < 2; ++copy)
            test::appendFrame(sent, Modulation::Dbpsk, kShort, 1.0, 500);
        auto heard =
            test::overTheAir(sent.audio, {.snr_db = -8.0, .rx_gain_db = gain_db, .seed = 1});
        // Extend only the quiet gap beyond the longest control attempt so both recordings
        // retain the exact noise of the close pair above.
        const auto pause = static_cast<std::size_t>(frameSamples(kEveryShape.back()));
        const auto middle = sent.frame_starts.back() - static_cast<std::size_t>(kSampleRateHz / 2);
        heard.audio.insert(heard.audio.begin() + static_cast<std::ptrdiff_t>(middle), pause, 0.0F);
        sent.frame_starts.back() += pause;
        for (const std::size_t members : {0U, 3U, 13U}) {
            checkControlRetry(sent, heard, members, false);
            checkControlRetry(sent, heard, members, true);
        }
    }
}

// A frame that decodes withdraws the readings it held while shorter shapes refused it, and so does
// a chirp inside a decoded frame (a strong 16-FSK payload passes the detector now and then; the
// first frame here holds one): after frames that all decode, nothing stays held.
ULTRA_TEST(framesThatDecodeLeaveNothingHeld) {
    test::Transmission sent;
    test::appendFrame(sent, Modulation::Fsk16, kShort, 1.0, 50);
    test::appendFrame(sent, Modulation::Fsk16, kShort, 1.0, 51);
    test::appendFrame(sent, Modulation::Fsk16, kLong, 1.0, 52);
    test::appendFrame(sent, Modulation::Dbpsk, kLong, 1.0, 53);
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const test::Heard heard = test::overTheAir(sent.audio, test::Air{});
    RobustReceiver receiver(sync::kWideChirp, kEveryShape, test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    CHECK(events.size() == sent.infos.size());
    for (const RxEvent& event : events)
        CHECK(event.kind == RxEventKind::FrameDecoded);
    CHECK(receiver.heldReceptions() == 0);
}

}  // namespace ultra::rx
