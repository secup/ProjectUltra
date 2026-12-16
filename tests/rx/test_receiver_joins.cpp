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
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "phy/robust.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

constexpr auto kShort = test::kShortControl.code;
constexpr auto kLong = test::kLongControl.code;
constexpr std::array kShortOnly{test::kShortControl};

// Put the longest data hypothesis first. Its 160 blocks outlast even two close
// short frames, so waiting for it before offering a refused copy would lose a join.
constexpr std::array kMixedShapes{
    test::kFullSlot, test::kLongControl, test::kHalfSlot, test::kShortControl,
    RobustShape{.modulation = Modulation::Dqpsk, .code = {.info_bits = 480, .air_bits = 1920}}};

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
        phy::robustSymbols(Modulation::Spread, kShort.air_bits) * phy::kRobustSymbolSamples;
    const auto by = static_cast<std::size_t>(static_cast<SampleTime>(end) + receiver.decisionLag());
    std::vector<RxEvent> events;
    receiver.push(std::span(heard.audio).first(std::min(by, heard.audio.size())), events);
    return std::ranges::any_of(events, [copies](const RxEvent& event) {
        return event.kind == RxEventKind::FrameDecoded && event.copies == copies;
    });
}

}  // namespace

// Two and three weak short copies must join by the last copy's decision deadline,
// even when longer hypotheses are still pending.
ULTRA_TEST(closeCopiesJoinWhateverShapesAreExpected) {
    for (const auto& [copies, snr_db] : {std::pair{2, -16.5}, std::pair{3, -17.5}}) {
        test::Transmission sent;
        for (int copy = 0; copy < copies; ++copy)
            test::appendFrame(sent, Modulation::Spread, kShort, 1.0, 500);
        const test::Heard heard =
            test::overTheAir(sent.audio, test::Air{.snr_db = snr_db, .seed = 1});
        const Acceptance accepts = test::sentBlocks(sent.infos);
        const std::vector<Outcome> alone = outcomes(heard, kShortOnly, accepts);
        const auto count = static_cast<std::size_t>(copies);
        CHECK(alone.size() == count);
        if (alone.size() != count) continue;
        CHECK(alone.back().kind == RxEventKind::FrameDecoded && alone.back().copies == count);
        for (const std::span<const RobustShape> shapes :
             {std::span<const RobustShape>(test::kControlShapes),
              std::span<const RobustShape>(kMixedShapes)}) {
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
    RobustReceiver receiver(sync::kWideChirp, test::kControlShapes, accepts);
    Expectation expected{.accepts = accepts, .known = {}};
    if (members != 0)
        expected.ofdm_burst = burst_test::burstExpectation(phy::kWideOfdm, sync::ChirpOrder::UpDown,
                                                           members, accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    receiver.push(audio.first(split), events);
    const auto first = members == 0 ? RxEventKind::FrameFailed : RxEventKind::DescriptorLost;
    CHECK(!events.empty() && events.front().kind == first);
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
            test::appendFrame(sent, Modulation::Spread, kShort, 1.0, 500);
        auto heard =
            test::overTheAir(sent.audio, {.snr_db = -16.5, .rx_gain_db = gain_db, .seed = 1});
        // Extend only the quiet gap beyond the longest control attempt so both recordings
        // retain the exact noise of the close pair above.
        const auto pause = static_cast<std::size_t>(frameSamples(test::kControlShapes.back()));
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
// a chirp inside a decoded frame. After frames that all decode, nothing stays held.
ULTRA_TEST(framesThatDecodeLeaveNothingHeld) {
    test::Transmission sent;
    test::appendFrame(sent, Modulation::Spread, kShort, 1.0, 50);
    test::appendFrame(sent, Modulation::Spread, kShort, 1.0, 51);
    test::appendFrame(sent, Modulation::Spread, kLong, 1.0, 52);
    test::appendFrame(sent, Modulation::Spread, kLong, 1.0, 53);
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const test::Heard heard = test::overTheAir(sent.audio, test::Air{});
    RobustReceiver receiver(sync::kWideChirp, test::kControlShapes, test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    CHECK(events.size() == sent.infos.size());
    for (const RxEvent& event : events)
        CHECK(event.kind == RxEventKind::FrameDecoded);
    CHECK(receiver.heldReceptions() == 0);
}

}  // namespace ultra::rx
