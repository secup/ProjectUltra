#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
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
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

constexpr auto kShort = test::kShortControl.code;
constexpr auto kLong = test::kLongControl.code;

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
    RobustReceiver receiver(Band::Wide, shapes, accepts);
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

// Whether a decode joining every copy has come by the push that takes the stream to the
// last symbol's end, the read's search tail and decisionLag(): the receiver's promise for
// a frame it accepts, a joined copy's included.
bool joinedBy(const test::Heard& heard, std::span<const RobustShape> shapes,
              const test::Transmission& sent) {
    RobustReceiver receiver(Band::Wide, shapes, test::sentBlocks(sent.infos));
    const std::size_t start = sent.frame_starts.back();
    const std::size_t copies = sent.frame_starts.size();
    const auto& shape = sent.shapes.back();
    const std::size_t end =
        start + heard.delay +
        2 * static_cast<std::size_t>(sync::sweepSpacingSamples(sync::kWideChirp)) +
        static_cast<std::size_t>(frameSamples(Band::Wide, shape)) + test::firstReadTail(shape);
    const auto by = static_cast<std::size_t>(static_cast<SampleTime>(end) + receiver.decisionLag());
    std::vector<RxEvent> events;
    receiver.push(std::span(heard.audio).first(std::min(by, heard.audio.size())), events);
    return std::ranges::any_of(events, [copies](const RxEvent& event) {
        return event.kind == RxEventKind::FrameDecoded && event.copies == copies;
    });
}

}  // namespace

// Two weak short copies and three weak long copies must join by the last copy's deadline,
// even when longer hypotheses are still pending.
ULTRA_TEST(closeCopiesJoinWhateverShapesAreExpected) {
    struct Case {
        RobustShape shape;
        std::size_t copies;
        test::Air air;
    };
    for (const auto& [shape, count, air] :
         {Case{test::kShortControl, 2, test::kWeakShortAir},
          Case{test::kLongControl, 3, {.snr_db = -17.5, .seed = 1}}}) {
        const auto sent = test::controlRetries(shape, count);
        const auto heard = test::overTheAir(sent.audio, air);
        const Acceptance accepts = test::sentBlocks(sent.infos);
        const auto alone = outcomes(heard, std::span(&shape, 1), accepts);
        CHECK(alone.size() == count);
        if (alone.size() != count) continue;
        CHECK(alone.back().kind == RxEventKind::FrameDecoded && alone.back().copies == count);
        for (const std::span<const RobustShape> shapes :
             {std::span<const RobustShape>(test::kControlShapes),
              std::span<const RobustShape>(kMixedShapes)}) {
            CHECK(outcomes(heard, shapes, accepts) == alone);
            CHECK(joinedBy(heard, shapes, sent));
        }
    }
}

namespace {

// What happens at the retry: nothing, a new expectation (a new epoch), or the next frame's chirp
// named Short (the same exchange).
enum class AtRetry : std::uint8_t { Nothing, NewExpectation, ShortNamed };

void checkControlRetry(const test::Transmission& sent, const test::Heard& heard,
                       std::size_t members, AtRetry at_retry) {
    const auto accepts = test::sentBlocks(sent.infos);
    const auto audio = std::span(heard.audio);
    const auto split = sent.frame_starts.back();
    RobustReceiver receiver(Band::Wide, test::kControlShapes, accepts);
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
    if (at_retry == AtRetry::NewExpectation)
        receiver.setExpectation(expected, static_cast<SampleTime>(split));
    if (at_retry == AtRetry::ShortNamed)
        receiver.nameShortChirp(sync::CfoPrior{.hz = 0.0, .bound_hz = 1.0, .certified = false},
                                static_cast<SampleTime>(split));
    const bool change_epoch = at_retry == AtRetry::NewExpectation;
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
// rules out a control retry. Exercise both sides of the burst boundary at each gain. A new
// expectation at the retry keeps the copies apart; naming the next chirp Short does not.
ULTRA_TEST(weakControlCopiesJoinAcrossAnUnprovenBurst) {
    for (const double gain_db : {-40.0, 0.0, 10.0}) {
        auto sent = test::controlRetries(test::kShortControl, 2);
        auto air = test::kWeakShortAir;
        air.rx_gain_db = gain_db;
        auto heard = test::overTheAir(sent.audio, air);
        // Extend only the quiet gap beyond the longest control attempt so both recordings
        // retain the exact noise of the close pair above.
        const auto pause =
            static_cast<std::size_t>(frameSamples(Band::Wide, test::kControlShapes.back()));
        const auto middle = sent.frame_starts.back() - static_cast<std::size_t>(kSampleRateHz / 2);
        heard.audio.insert(heard.audio.begin() + static_cast<std::ptrdiff_t>(middle), pause, 0.0F);
        sent.frame_starts.back() += pause;
        for (const std::size_t members : {0U, 3U, 13U}) {
            for (const AtRetry at_retry :
                 {AtRetry::Nothing, AtRetry::NewExpectation, AtRetry::ShortNamed})
                checkControlRetry(sent, heard, members, at_retry);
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
    RobustReceiver receiver(Band::Wide, test::kControlShapes, test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    CHECK(events.size() == sent.infos.size());
    for (const RxEvent& event : events)
        CHECK(event.kind == RxEventKind::FrameDecoded);
    CHECK(receiver.heldReceptions() == 0);
}

}  // namespace ultra::rx
