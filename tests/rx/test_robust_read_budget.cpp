#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "phy/robust_family.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

// fec's iterations per decode, and the receiver's passes on a refused DATA frame.
constexpr int kDecodeIterations = 16;
constexpr std::size_t kPasses = 8;

// Below the full slot's floor for the single-frame recording at seed 70.
constexpr double kHopelessSnrDb = -18.5;

std::vector<RxEvent> receive(const Heard& heard, std::span<const RobustShape> shapes,
                             const Expectation& expected, DecodeWork* work = nullptr) {
    RobustReceiver receiver(sync::kWideChirp, shapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    if (work != nullptr) *work = receiver.work();
    receiver.finish(events);
    return events;
}

constexpr ReadBudget kSlowest{
    .decode_bound = 18'144,
    .robust = {{{.read = 2'816, .pass = 963}, {.read = 13'838, .pass = 785}}}};

// Two frames of `rung` on the slowest station, the second a copy of the first or another block.
DecodeWork pairsWork(RungCode rung, double snr_db, bool copy) {
    const RobustShape shape = robustDataShape(*rungOfCode(rung));
    Transmission sent;
    test::appendFrame(sent, shape.modulation, shape.code, 1.0, 901);
    test::appendFrame(sent, shape.modulation, shape.code, 1.0, copy ? 901 : 902);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = snr_db, .seed = 1});
    DecodeWork work;
    const std::vector<RxEvent> events = receive(
        heard, std::span(&shape, 1),
        {.accepts = test::sentBlocks(sent.infos), .known = {}, .read_budget = kSlowest}, &work);
    CHECK(events.size() == 2);
    return work;
}

// Of six frames of `rung` sent twice, how many the slowest station decodes; from both copies only.
std::size_t pairsJoined(RungCode rung, double snr_db) {
    const RobustShape shape = robustDataShape(*rungOfCode(rung));
    std::size_t joined = 0;
    for (std::uint64_t seed = 1; seed <= 6; ++seed) {
        Transmission sent;
        for (int copy = 0; copy < 2; ++copy)
            test::appendFrame(sent, shape.modulation, shape.code, 1.0, 900 + seed);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = snr_db, .seed = seed});
        const Expectation expected{
            .accepts = test::sentBlocks(sent.infos), .known = {}, .read_budget = kSlowest};
        for (const RxEvent& event : receive(heard, std::span(&shape, 1), expected)) {
            const bool decoded = event.kind == RxEventKind::FrameDecoded;
            CHECK(!decoded || event.copies == 2);
            joined += decoded ? 1 : 0;
        }
    }
    return joined;
}

}  // namespace

// rx.md, Read budget: a lone frame may spend decode_bound after its last sample. Its first reading
// always runs; each later pass only while what was spent plus a pass fits. A refused DATA frame
// with room for three passes runs three; with room for none, none; without a budget, all seven.
// The frame is charged its own modem's row: every other row prices a pass at one sample, so a
// frame charged any other row would run all seven under every bound here.
ULTRA_TEST(aLoneRefusedFrameRunsThePassesItsBudgetAffords) {
    Transmission sent;
    test::appendFrame(sent, test::kFullSlot.modulation, test::kFullSlot.code, 1.0, 70);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = kHopelessSnrDb});
    const Acceptance accepts = test::sentBlocks(sent.infos);
    constexpr RobustReadCosts kCosts{.read = 1000, .pass = 100};
    RobustCostTable table = sameForEveryModem({.read = 1, .pass = 1});
    const std::optional<std::size_t> row = phy::robustModemRow(test::kFullSlot.modulation);
    CHECK(row.has_value());
    table.at(row.value_or(0)) = kCosts;
    const auto budgeted = [&](SampleTime bound) {
        return Expectation{.accepts = accepts,
                           .known = {},
                           .read_budget = ReadBudget{.decode_bound = bound, .robust = table}};
    };
    const auto rereads_under = [&](const Expectation& expected) {
        DecodeWork work;
        const std::vector<RxEvent> events =
            receive(heard, std::span(&test::kFullSlot, 1), expected, &work);
        CHECK(events.size() == 1);
        for (const RxEvent& event : events)
            CHECK(event.kind == RxEventKind::FrameFailed);
        CHECK(work.reads == 1);
        return work.rereads;
    };
    CHECK(rereads_under(budgeted(kCosts.read + 3 * kCosts.pass)) == 3);
    CHECK(rereads_under(budgeted(kCosts.read + 3 * kCosts.pass - 1)) == 2);
    CHECK(rereads_under(budgeted(kCosts.read)) == 0);
    CHECK(rereads_under({.accepts = accepts, .known = {}}) == kPasses - 1);
}

ULTRA_TEST(aStationWithNoTimeForPassesLosesTheFramesTheyDecode) {
    // Rung 2's golden recording (goldenHalfSlotSpreadOnAwgn): the first two frames
    // are refused, the third decodes at once and the fourth needs its second pass.
    Transmission sent;
    for (std::size_t f = 0; f < 4; ++f)
        test::appendFrame(sent, test::kHalfSlot.modulation, test::kHalfSlot.code, 1.0, 7200 + f);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -13.0, .seed = 1});
    const Expectation expected{
        .accepts = test::sentBlocks(sent.infos),
        .known = {},
        .read_budget =
            ReadBudget{.decode_bound = 1, .robust = sameForEveryModem({.read = 1, .pass = 1})}};
    DecodeWork work;
    const std::vector<RxEvent> events =
        receive(heard, std::span(&test::kHalfSlot, 1), expected, &work);
    const test::Score score = test::score(sent, heard.delay, events);
    CHECK(score.decoded == 1);
    CHECK(events.size() == 4);
    if (events.size() == 4) {
        CHECK(events[2].info == sent.infos[2]);
        CHECK(events[3].kind == RxEventKind::FrameFailed);
    }
    CHECK(score.unmatched == 0);
    CHECK(work.rereads == 0);
}

// A burst member may spend decode_bound and the air of the members after it: its burst fills its
// W places (link.md), so the answer waits on the last. With a decode bound of one read, the last
// of three refused members runs no pass and the two before it run all theirs; without a budget
// every member does. A pass costs a 22nd of a member's air less its two readings, so a member's
// worst decodes (rx asserts) fit its own air.
ULTRA_TEST(aBurstMemberMaySpendTheAirOfTheMembersAfterIt) {
    constexpr std::size_t kMembers = 3;
    std::vector<std::vector<std::uint8_t>> infos;
    infos.reserve(kMembers);
    for (std::size_t k = 0; k < kMembers; ++k)
        infos.push_back(test::randomInfo(kDataInfoBits / 8, 710 + k));
    Transmission sent;
    test::appendBurst(sent, test::kHalfSlot.modulation, test::kHalfSlot.code, 1.0, infos);
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    // The half slot's floor is near -13 dB. At -16 the chirp still locks, so the
    // test charges all three members. A missed chirp would spend no reads at all.
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -16.0, .seed = 71});
    constexpr SampleTime kRead = 1000;
    const SampleTime pass = (frameSamples(test::kHalfSlot) - 2 * kRead) / 22;
    Expectation expected{.accepts = test::sentBlocks(sent.infos),
                         .known = {},
                         .burst = BurstExpectation{.member = test::kHalfSlot, .members = kMembers}};
    for (const bool budgeted : {false, true}) {
        if (budgeted)
            expected.read_budget = ReadBudget{
                .decode_bound = kRead, .robust = sameForEveryModem({.read = kRead, .pass = pass})};
        const std::vector<RxEvent> events =
            receive(heard, std::span(&test::kHalfSlot, 1), expected);
        CHECK(events.size() == kMembers);
        for (std::size_t k = 0; k < events.size(); ++k) {
            CHECK(events[k].kind == RxEventKind::FrameFailed);
            const bool passed = events[k].outcome.iterations > kDecodeIterations;
            CHECK(passed == (!budgeted || k + 1 < kMembers));
        }
    }
}

// The other CFO's reading costs a read and a join a pass, each run only if it fits. Two copies of a
// synthetic short DQPSK frame: the second decodes only joined with the first
// (spread searches CFO internally, so only DQPSK exercises both readings). The first is read at
// both; the second's join comes before its other reading, so room for one of them decodes it, as no
// budget does; with room for one reading alone, each frame is read once.
ULTRA_TEST(theOtherReadingAndAJoinRunOnlyWithinTheBudget) {
    constexpr RobustShape kDqpsk{.modulation = Modulation::Dqpsk,
                                 .code = {.info_bits = 160, .air_bits = 656}};
    Transmission sent;
    for (int copy = 0; copy < 2; ++copy)
        test::appendFrame(sent, kDqpsk.modulation, kDqpsk.code, 1.0, 500);
    // One copy 1.5 dB below the quarter-rate DQPSK operating point (-4.25 dB),
    // the pair about as far above it with a 3 dB gain.
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -5.75, .seed = 1});
    const Acceptance accepts = test::sentBlocks(sent.infos);
    constexpr RobustReadCosts kCosts{.read = 1, .pass = 1};
    struct Arm {
        std::optional<SampleTime> bound;
        std::size_t reads;
        bool joined;
    };
    for (const Arm arm : {Arm{.bound = 2 * kCosts.read, .reads = 4, .joined = true},
                          Arm{.bound = kCosts.read, .reads = 2, .joined = false},
                          Arm{.bound = std::nullopt, .reads = 4, .joined = true}}) {
        Expectation expected{.accepts = accepts, .known = {}};
        if (arm.bound)
            expected.read_budget =
                ReadBudget{.decode_bound = *arm.bound, .robust = sameForEveryModem(kCosts)};
        DecodeWork work;
        const std::vector<RxEvent> events = receive(heard, std::span(&kDqpsk, 1), expected, &work);
        CHECK(events.size() == 2);
        if (events.size() != 2) continue;
        CHECK(events[0].kind == RxEventKind::FrameFailed);
        CHECK((events[1].kind == RxEventKind::FrameDecoded) == arm.joined);
        CHECK(events[1].copies == (arm.joined ? 2U : 1U));
        CHECK(work.reads == arm.reads);
    }
}

// A burst's last frame, every frame of rung 1's, is answered a decode bound after its end. On the
// slowest station a resend's passes and its join do not both fit, and the sum takes them: where
// neither copy decodes alone, the pair does. At rung 1 seed 3's first chirp is missed, and seed 2's
// pair is too weak.
ULTRA_TEST(theSlowestStationSpendsAResendsPassesOnTheSum) {
    CHECK(pairsJoined({1}, -17.4) >= 4);
    CHECK(pairsJoined({3}, -5.0) >= 5);
}

// A copy held of another frame costs a refused frame no pass; one of the same frame costs it the
// sum's.
ULTRA_TEST(onlyAMatchingCopyTakesAPass) {
    const DecodeWork others = pairsWork({1}, -17.0, false);
    CHECK(others.reads == 2);
    CHECK(others.rereads == 10);
    const DecodeWork copies = pairsWork({1}, -17.0, true);
    CHECK(copies.reads == 3);
    CHECK(copies.rereads == 9);
}

// A sum that is refused leaves the frame's other CFO reading its time: here each frame is read at
// both, and the second as the sum between them.
ULTRA_TEST(aRefusedSumLeavesTheOtherReadingItsTime) {
    CHECK(pairsWork({3}, -7.5, true).reads == 5);
}

}  // namespace ultra::rx
