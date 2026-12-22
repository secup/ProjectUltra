#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "rx/data_shape.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/prior_pool.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "tx/signature_tx.hpp"

namespace ultra::rx {

namespace {

bool tryRun(ReadLedger& ledger, SampleTime ready, SampleTime cost, SampleTime limit,
            const Reservation& reserved) {
    if (!ledger.canRun(ready, cost, limit, reserved)) return false;
    ledger.run(ready, cost);
    return true;
}

}  // namespace

// rx.md, Read budget: one CPU, so a read starts once its frame has arrived and the reads before
// it have ended; a further read runs only if the reserved primaries after it still end by the
// deadline, or no later than without it.
ULTRA_TEST(aFurtherReadRunsOnlyIfTheReservedPrimariesStayOnTime) {
    const Reservation last{{.ready = 1000, .cost = 100, .deadline = 1200}};
    ReadLedger ledger;
    CHECK(tryRun(ledger, 500, 300, 5000, last));   // ends 800: the primary still ends at 1100
    ledger.run(900, 50);                           // busy until 950
    CHECK(!tryRun(ledger, 900, 200, 5000, last));  // 1150: the primary would end at 1250
    CHECK(tryRun(ledger, 900, 100, 5000, last));   // 1050: it ends at 1150
    CHECK(!tryRun(ledger, 0, 1, 1050, last));      // past its own frame's limit
}

ULTRA_TEST(aReadThatDelaysNoReservedPrimaryRunsThoughTheDeadlineIsLost) {
    const Reservation lost{{.ready = 1000, .cost = 500, .deadline = 1200}};
    ReadLedger ledger;
    CHECK(tryRun(ledger, 0, 400, 5000, lost));           // ends before the primary's frame arrives
    CHECK(!tryRun(ledger, 0, 700, 5000, lost));          // 1100: it would push the primary to 1600
    CHECK(tryRun(ledger, 0, 600, 5000, Reservation{}));  // nothing reserved
}

// A control frame the chirp may head has its own deadline, before the anchor's: a further read of
// a member leaves both on time, until the ledger is told the chirp heads the anchor's burst.
ULTRA_TEST(aFurtherReadLeavesAnExpectedControlOnTimeToo) {
    const Reservation members{{.ready = 1000, .cost = 100, .deadline = 5000},
                              {.ready = 2000, .cost = 100, .deadline = 5000}};
    ReadLedger ledger;
    ledger.expectControls({{.ready = 1050, .cost = 100, .deadline = 1300}});
    // The member ending at 1000 is read first: the control then ends 200 after this read.
    CHECK(ledger.canRun(900, 200, 5000, members));   // 1100: 1300, on time
    CHECK(!ledger.canRun(900, 201, 5000, members));  // one sample late
    CHECK(ledger.canRun(0, 1000, 5000, members));    // delays nothing
    ledger.expectControls({});
    CHECK(ledger.canRun(900, 201, 5000, members));
    // Already lost, a control asks no more than to end no later.
    ledger.expectControls({{.ready = 1050, .cost = 100, .deadline = 1100}});
    CHECK(ledger.canRun(0, 1000, 5000, members));
    CHECK(!ledger.canRun(0, 1001, 5000, members));
}

ULTRA_TEST(aFrameWithoutABudgetKeepsNoLedger) {
    const auto ledger = std::make_shared<ReadLedger>();
    const Reservation tight{{.ready = 0, .cost = 10, .deadline = 0}};
    FrameAllowance unbounded(std::nullopt, LedgerEntry{.ledger = ledger, .reserved = tight});
    CHECK(unbounded.trySpend(1'000'000));
    FrameAllowance bounded(100, LedgerEntry{.ledger = ledger, .reserved = tight});
    bounded.charge(50);
    CHECK(!bounded.affords(10));  // within its 100, but the primary would end later still
    CHECK(!bounded.trySpend(10));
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

// A frequency step of three eighths of a turn per symbol: resolvable by the LTS, outside the
// chirp's phantom bound. The descriptor needs the alternate. A different DATA key forces every
// member before the last to fail even there, leaving energy for a soft re-read.
test::Heard shiftedPrefix(const Burst& sent, double gain_db) {
    const auto& g = phy::kWideOfdm;
    const std::size_t count = sent.blocks.size();
    auto path =
        test::Air{.snr_db = 30.0, .dial_offset_hz = 7.3, .rx_gain_db = gain_db, .seed = 52016};
    auto heard = test::overTheAir(sent.audio, path);
    path.dial_offset_hz += 3.0 * kSampleRateHz / (8.0 * static_cast<double>(phy::symbolSamples(g)));
    const auto other = render(g, kOrder, count, {.data_key = keyFor(kCall + 1)});
    const auto shifted = test::overTheAir(other.audio, path);
    for (std::size_t n = sent.descriptor + heard.delay;
         n < sent.boundaries[count - 1] + heard.delay; ++n)
        heard.audio[n] = shifted.audio[n];
    return heard;
}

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

void checkAttempts(const Burst& sent, std::span<const RxEvent> events, SampleTime busy,
                   bool bounded) {
    CHECK(events.size() == 1 + sent.blocks.size());
    if (events.size() != 1 + sent.blocks.size()) return;
    CHECK(events.front().kind == RxEventKind::DescriptorDecoded);
    for (std::size_t k = 1; k + 1 < events.size(); ++k)
        CHECK(events[k].kind == RxEventKind::FrameFailed);
    CHECK(events.back().kind == RxEventKind::FrameDecoded &&
          events.back().info == sent.blocks.back());
    // With the tighter detector bound all four re-reads fit. A late
    // report leaves room for three, then the final primary.
    const auto rereads =
        std::ranges::count_if(events, [](const RxEvent& e) { return e.evidence.reread_attempted; });
    CHECK(rereads == (bounded ? 4 : 3));
    const auto deadline = events.back().evidence.end + kPi5.decode_bound;
    CHECK_NEAR(std::max<SampleTime>(0, busy - deadline), 0, 0);
}

// Count the actual attempts serially from the detector's report. Remove the
// analytic filter delay so the report and frame ends use the same clock.
void checkPlacement(const Burst& sent, const test::Heard& heard, std::optional<SampleTime> lag) {
    const auto& g = phy::kWideOfdm;
    sync::ChirpDetector detector(sync::kWideChirp, 1.0, lag);
    std::vector<sync::ChirpDetection> found;
    constexpr std::size_t kStep = RobustReceiver::kStepSamples;
    std::size_t end = 0;
    while (found.empty() && end + kStep <= heard.audio.size()) {
        detector.push(std::span(heard.audio).subspan(end, kStep), found);
        end += kStep;
    }
    CHECK(found.size() == 1);
    if (found.size() != 1) return;
    dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
    std::vector<dsp::Complex> samples(heard.audio.size());
    filter.process(heard.audio, samples);
    const auto pool = std::make_shared<PriorPool>(PriorPath{{1}, {2}, g.carriers});
    const auto decoder =
        prepareOfdmBurst(expect(g, kOrder, kMembers).ofdm_burst, sync::kWideChirp, pool, kPi5);
    CHECK(decoder != nullptr);
    if (!decoder) return;
    OfdmBurstReader burst(decoder, OfdmAnchor{.chirp = found.front()}, {}, filter.delaySamples(),
                          std::make_shared<ReadLedger>());
    SampleTime busy = static_cast<SampleTime>(end - filter.delaySamples());
    std::vector<RxEvent> events;
    for (; end <= samples.size() && !burst.done(); end += kStep) {
        while (auto event = burst.next(std::span(samples).first(end), 0, false)) {
            const auto attempts = static_cast<SampleTime>(burst.lastAttempts());
            const SampleTime reread = event->evidence.reread_attempted ? 1 : 0;
            CHECK(attempts > reread);
            if (events.empty()) CHECK(attempts == 2);
            busy = std::max(busy, event->evidence.end) + (attempts - reread) * kPi5.ofdm.read +
                   reread * kPi5.ofdm.reread;
            events.push_back(std::move(*event));
        }
    }
    checkAttempts(sent, events, busy, lag.has_value());
}

}  // namespace

// Compare the ordinary detector with the tighter signature-length bound
// used for short calls. Both must leave time for the last member's primary.
ULTRA_TEST(aLateAnchorLeavesTheLastOfFivePrimariesOnTime) {
    const auto sent = render(phy::kWideOfdm, kOrder, 5);
    const auto bound = tx::signatureSamples(Band::Wide, wire::SignatureKind::Call);
    for (const double gain_db : {-40.0, 0.0, 10.0}) {
        const auto heard = shiftedPrefix(sent, gain_db);
        checkPlacement(sent, heard, std::nullopt);
        checkPlacement(sent, heard, bound);
    }
}

// The hypothesis's third member is read 6k samples before member 11 ends, so member 11's alternate
// and re-read beside it would end the last member's primary 2.5k samples past its deadline; the
// re-read yields to it. Listed only, nothing shares the time and member 11 is re-read. Either way
// member 12 decodes.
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
