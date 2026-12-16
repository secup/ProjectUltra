#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "air.hpp"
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

// The DATA block on 16-FSK at R1/4 (480 bits in 1920: rung 1's frame before the spread modem, kept
// here as the frame whose passes rx.md's Decode measured) and R1/2 (in 960, rung 2's before it).
constexpr RobustShape kFskData{.modulation = Modulation::Fsk16,
                               .code = {.info_bits = kDataInfoBits, .air_bits = 4 * kDataInfoBits}};
constexpr RobustShape kFskHalfData{
    .modulation = Modulation::Fsk16,
    .code = {.info_bits = kDataInfoBits, .air_bits = 2 * kDataInfoBits}};

// fec's iterations per decode, and the receiver's passes on a refused DATA frame.
constexpr int kDecodeIterations = 16;
constexpr std::size_t kPasses = 8;

// Far under every shape's floor and far over the chirp's: every frame found, none decoded.
constexpr double kHopelessSnrDb = -15.0;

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

}  // namespace

// rx.md, Read budget: a lone frame may spend decode_bound after its last sample. Its first reading
// always runs; each later pass only while what was spent plus a pass fits. A refused DATA frame
// with room for three passes runs three; with room for none, none; without a budget, all seven.
// The frame is charged its own modem's row: every other row prices a pass at one sample, so a
// frame charged any other row would run all seven under every bound here.
ULTRA_TEST(aLoneRefusedFrameRunsThePassesItsBudgetAffords) {
    Transmission sent;
    test::appendFrame(sent, kFskData.modulation, kFskData.code, 1.0, 70);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = kHopelessSnrDb});
    const Acceptance accepts = test::sentBlocks(sent.infos);
    constexpr RobustReadCosts kCosts{.read = 1000, .pass = 100};
    RobustCostTable table = sameForEveryModem({.read = 1, .pass = 1});
    const std::optional<std::size_t> row = phy::robustModemRow(kFskData.modulation);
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
            receive(heard, std::span(&kFskData, 1), expected, &work);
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

// The passes the budget denies are decodes lost: the ten frames at -13.25 dB AWGN that the
// iterative receiver decodes 7 or more of (test_iterative_demapping, the same frames and air),
// read by a station whose decode bound affords no pass. The single decode takes 0 of 200 there
// (robust_fer, rx.md): 3 or more of 10 has odds about 1e-3 even at its rate's 95 % Wilson bound.
ULTRA_TEST(aStationWithNoTimeForPassesLosesTheFramesTheyDecode) {
    constexpr std::size_t kFrames = 10;
    Transmission sent;
    for (std::size_t f = 0; f < kFrames; ++f)
        test::appendFrame(sent, kFskData.modulation, kFskData.code, 1.0, 100 + f);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -13.25, .seed = 7});
    const Expectation expected{
        .accepts = test::sentBlocks(sent.infos),
        .known = {},
        .read_budget =
            ReadBudget{.decode_bound = 1, .robust = sameForEveryModem({.read = 1, .pass = 1})}};
    DecodeWork work;
    const std::vector<RxEvent> events = receive(heard, std::span(&kFskData, 1), expected, &work);
    const test::Score score = test::score(sent, heard.delay, events);
    CHECK(score.decoded <= 2);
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
    test::appendBurst(sent, kFskHalfData.modulation, kFskHalfData.code, 1.0, infos);
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = kHopelessSnrDb, .seed = 71});
    constexpr SampleTime kRead = 1000;
    const SampleTime pass = (frameSamples(kFskHalfData) - 2 * kRead) / 22;
    Expectation expected{.accepts = test::sentBlocks(sent.infos),
                         .known = {},
                         .burst = BurstExpectation{.member = kFskHalfData, .members = kMembers}};
    for (const bool budgeted : {false, true}) {
        if (budgeted)
            expected.read_budget = ReadBudget{
                .decode_bound = kRead, .robust = sameForEveryModem({.read = kRead, .pass = pass})};
        const std::vector<RxEvent> events = receive(heard, std::span(&kFskHalfData, 1), expected);
        CHECK(events.size() == kMembers);
        for (std::size_t k = 0; k < events.size(); ++k) {
            CHECK(events[k].kind == RxEventKind::FrameFailed);
            const bool passed = events[k].outcome.iterations > kDecodeIterations;
            CHECK(passed == (!budgeted || k + 1 < kMembers));
        }
    }
}

// The other CFO's reading costs a read and a join a pass, each run only if it fits. Two copies of a
// DBPSK control frame at -8 dB: the second decodes only joined with the first
// (test_receiver_joins). With room for both readings but no join, each frame is read twice and the
// second is refused; with room for one reading, each is read once; without a budget the join
// decodes it.
ULTRA_TEST(theOtherReadingAndAJoinRunOnlyWithinTheBudget) {
    constexpr RobustShape kDbpskControl{.modulation = Modulation::Dbpsk,
                                        .code = {.info_bits = 160, .air_bits = 648}};
    Transmission sent;
    for (int copy = 0; copy < 2; ++copy)
        test::appendFrame(sent, kDbpskControl.modulation, kDbpskControl.code, 1.0, 500);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -8.0, .seed = 1});
    const Acceptance accepts = test::sentBlocks(sent.infos);
    constexpr RobustReadCosts kCosts{.read = 1, .pass = 1};
    struct Arm {
        std::optional<SampleTime> bound;
        std::size_t reads;
        bool joined;
    };
    for (const Arm arm : {Arm{.bound = 2 * kCosts.read, .reads = 4, .joined = false},
                          Arm{.bound = kCosts.read, .reads = 2, .joined = false},
                          Arm{.bound = std::nullopt, .reads = 5, .joined = true}}) {
        Expectation expected{.accepts = accepts, .known = {}};
        if (arm.bound)
            expected.read_budget =
                ReadBudget{.decode_bound = *arm.bound, .robust = sameForEveryModem(kCosts)};
        DecodeWork work;
        const std::vector<RxEvent> events =
            receive(heard, std::span(&kDbpskControl, 1), expected, &work);
        CHECK(events.size() == 2);
        if (events.size() != 2) continue;
        CHECK(events[0].kind == RxEventKind::FrameFailed);
        CHECK((events[1].kind == RxEventKind::FrameDecoded) == arm.joined);
        CHECK(events[1].copies == (arm.joined ? 2U : 1U));
        CHECK(work.reads == arm.reads);
    }
}

}  // namespace ultra::rx
