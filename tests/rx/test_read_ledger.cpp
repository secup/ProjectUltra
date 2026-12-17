#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

// rx.md, Read budget: one CPU, so a read starts once its frame has arrived and the reads before
// it have ended; a further read runs only if the reserved primaries after it still end by the
// deadline, or no later than without it.
ULTRA_TEST(aFurtherReadRunsOnlyIfTheReservedPrimariesStayOnTime) {
    const Reservation last{.reads = {{.ready = 1000, .cost = 100}}, .deadline = 1200};
    ReadLedger ledger;
    CHECK(ledger.tryRun(500, 300, 5000, last));   // ends 800: the primary still ends at 1100
    ledger.run(900, 50);                          // busy until 950
    CHECK(!ledger.tryRun(900, 200, 5000, last));  // 1150: the primary would end at 1250
    CHECK(ledger.tryRun(900, 100, 5000, last));   // 1050: it ends at 1150
    CHECK(!ledger.tryRun(0, 1, 1050, last));      // past its own frame's limit
}

ULTRA_TEST(aReadThatDelaysNoReservedPrimaryRunsThoughTheDeadlineIsLost) {
    const Reservation lost{.reads = {{.ready = 1000, .cost = 500}}, .deadline = 1200};
    ReadLedger ledger;
    CHECK(ledger.tryRun(0, 400, 5000, lost));           // ends before the primary's frame arrives
    CHECK(!ledger.tryRun(0, 700, 5000, lost));          // 1100: it would push the primary to 1600
    CHECK(ledger.tryRun(0, 600, 5000, Reservation{}));  // nothing reserved
}

ULTRA_TEST(aFrameWithoutABudgetKeepsNoLedger) {
    const auto ledger = std::make_shared<ReadLedger>();
    const Reservation tight{.reads = {{.ready = 0, .cost = 10}}, .deadline = 0};
    FrameAllowance unbounded(std::nullopt, LedgerEntry{.ledger = ledger, .reserved = tight});
    CHECK(unbounded.trySpend(1'000'000));
    FrameAllowance bounded(100, LedgerEntry{.ledger = ledger, .reserved = tight});
    bounded.charge(50);
    CHECK(!bounded.trySpend(10));  // within its 100, but the primary would end later still
}

namespace burst_test {

namespace {

constexpr auto kOrder = sync::ChirpOrder::UpDown;
constexpr RobustShape kStepDown = robustDataShape(*rungOfCode(RungCode{2}));
constexpr std::array kWithData{test::kShortControl, kStepDown};
constexpr std::size_t kMembers = 13;

// The slowest station's (engine's kSlowestStationDecodeCosts, a Pi 5), its robust rows in
// phy::kRobustModulations' order.
constexpr ReadBudget kPi5{
    .decode_bound = 18'144,
    .ofdm = {.read = 18'144, .reread = 19'152},
    .robust = {{{.read = 2'816, .pass = 963}, {.read = 13'838, .pass = 785}}}};

struct Heard {
    std::vector<RxEvent> events;
    std::size_t last_push = 0;  // the push that gave the last event
    std::size_t held = 0;
};

Heard hear(std::span<const float> audio, const Expectation& expected) {
    RobustReceiver receiver(sync::kWideChirp, kWithData, expected.accepts);
    receiver.setExpectation(expected, 0);
    Heard out;
    for (std::size_t at = 0, push = 0; at < audio.size(); at += 480, ++push) {
        const std::size_t before = out.events.size();
        receiver.push(audio.subspan(at, std::min<std::size_t>(480, audio.size() - at)), out.events);
        if (out.events.size() > before) out.last_push = push;
    }
    receiver.finish(out.events);
    out.held = receiver.heldReceptions();
    return out;
}

// A W13 burst whose descriptor and first `lost` members are silent, member 11 cut after six
// symbols when it is not lost: anchored with the Pi 5's budget, the step-down shape listed, and
// with it named (the robust hypothesis reads its members beside the anchor's).
std::array<Heard, 2> listedAndNamed(std::size_t lost, std::uint64_t seed) {
    auto sent = render(phy::kWideOfdm, kOrder, kMembers);
    const auto silence = [&sent](std::size_t from, std::size_t to) {
        std::fill(sent.audio.begin() + static_cast<std::ptrdiff_t>(from),
                  sent.audio.begin() + static_cast<std::ptrdiff_t>(to), 0.0F);
    };
    silence(sent.descriptor, sent.boundaries[lost]);
    if (lost <= 11)
        silence(sent.boundaries[11] + 6 * phy::symbolSamples(phy::kWideOfdm), sent.boundaries[12]);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 15.0, .dial_offset_hz = 7.3, .seed = seed});
    auto listed = expect(phy::kWideOfdm, kOrder, kMembers);
    listed.read_budget = kPi5;
    listed.other_bursts.push_back({.member = kStepDown, .members = 2});
    auto named = listed;
    named.burst = BurstExpectation{.member = kStepDown, .members = 3};
    return {hear(heard.audio, listed), hear(heard.audio, named)};
}

}  // namespace

// Codex on #333: the hypothesis's third member is read 6k samples before member 11 ends, so
// member 11's alternate and re-read beside it would end the last member's primary 2.5k samples
// past its deadline; the re-read yields to it. Listed only, nothing shares the time and member 11
// is re-read. Either way member 12 decodes.
ULTRA_TEST(aReReadBesideTheRobustHypothesisYieldsToTheLastPrimary) {
    for (const std::uint64_t seed : {52016U, 52017U}) {
        const auto [listed, named] = listedAndNamed(11, seed);
        for (const Heard* heard : {&listed, &named}) {
            CHECK(heard->events.size() == kMembers + 1);
            if (heard->events.size() != kMembers + 1) continue;
            CHECK(heard->events.front().kind == RxEventKind::DescriptorLost);
            CHECK(heard->events[12].kind == RxEventKind::FrameFailed);
            CHECK(heard->events[13].kind == RxEventKind::FrameDecoded);
        }
        if (listed.events.size() != kMembers + 1 || named.events.size() != kMembers + 1) continue;
        CHECK(listed.events[12].evidence.reread_attempted);
        CHECK(!named.events[12].evidence.reread_attempted);
    }
}

// The descriptor and twelve members lost: the hypothesis reads on to its end beside a burst that
// gives one member, and leaves the same events, the same last push and the same holds.
ULTRA_TEST(aHypothesisBesideALostBurstDelaysNothing) {
    const auto [listed, named] = listedAndNamed(12, 52016);
    CHECK(named.events.size() == listed.events.size());
    for (std::size_t k = 0; k < std::min(named.events.size(), listed.events.size()); ++k) {
        CHECK(named.events[k].kind == listed.events[k].kind);
        CHECK(named.events[k].info == listed.events[k].info);
    }
    CHECK(!named.events.empty() && named.events.back().kind == RxEventKind::FrameDecoded);
    CHECK(named.last_push == listed.last_push);
    CHECK(named.held == listed.held);
}

}  // namespace burst_test

}  // namespace ultra::rx
