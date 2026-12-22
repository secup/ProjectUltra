// Inline's hold (engine.md, Threads): a control frame reaches control once its own declared reads
// have ended, not an OFDM member's later, and the answer leaves that much sooner.

#include <cstdint>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "phy/robust_family.hpp"
#include "receiver_gate.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

struct Answer {
    SampleTime decided = -1;  // B's event for A's Connect
    SampleTime keyed = -1;    // the first audible sample of B's answer
};

// A calls B, whose receiver declares `costs`.
Answer answerAt(const DecodeCosts& costs) {
    Station a(settingsFor("VE2ABC", 1));
    StationSettings settings = settingsFor("W1AW", 2);
    settings.decode_bound = kSlowestStationDecodeCosts.ofdm.read;
    settings.decode_costs = costs;
    Station b(settings);
    Air air{0, 11, 22};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 40.0, [&] { return a.saw(StationEventKind::Connected); }) > 0.0);
    Answer answer;
    CHECK(!b.frames_heard.empty() && b.decoded > 0);
    if (!b.frames_heard.empty()) answer.decided = b.frames_heard.front().at;
    const auto keyed = transmissions(b);
    CHECK(!keyed.empty());
    if (!keyed.empty()) answer.keyed = keyed.front().first;
    return answer;
}

}  // namespace

ULTRA_TEST(aControlFrameWaitsForItsOwnReads) {
    const Answer undeclared = answerAt({});
    const Answer slowest = answerAt(kSlowestStationDecodeCosts);
    const auto spread = rx::robustCosts(kSlowestStationDecodeCosts.robust, Modulation::Spread);
    CHECK(spread.has_value());
    if (!spread) return;
    // One clean read: the bound less that read, to the sample.
    const SampleTime sooner = kSlowestStationDecodeCosts.ofdm.read - spread->read;
    CHECK(undeclared.decided - slowest.decided == sooner);
    // The answer keys at a callback, so it gains whole periods.
    const SampleTime gained = undeclared.keyed - slowest.keyed;
    const auto period = static_cast<SampleTime>(kPeriod);
    CHECK(gained > sooner - period && gained < sooner + period);
}

// Control takes results in the receiver's order, so a cheap frame behind a costly one, or behind an
// ACK's outcome, reaches it no sooner, and its time says so. Progress alone it passes.
ULTRA_TEST(aCheapEventIsNoEarlierThanTheOneBeforeIt) {
    constexpr SampleTime kEnd = 48'000;
    constexpr SampleTime kBound = 18'144;
    constexpr SampleTime kCostly = 3'779;  // a DQPSK read and a pass
    constexpr SampleTime kCheap = 2'816;   // one read
    const auto event = [](SampleTime delay) {
        RxItem item;
        item.event.emplace();
        item.event->read_delay = delay;
        item.at = kEnd + kBound;
        return item;
    };
    const auto delay_of = [](const RxItem& item) {
        return item.event ? item.event->read_delay : SampleTime{-1};
    };
    RxItem ack;
    ack.ack.emplace();
    ack.at = kEnd + kBound;
    RxItem progress;
    progress.at = kEnd + kBound;

    StationCore core(settingsFor("VE2ABC", 1));
    ReceiverGate::hold(core, event(kCostly), kEnd);
    ReceiverGate::hold(core, event(kCheap), kEnd);
    ReceiverGate::hold(core, progress, kEnd);
    CHECK(ReceiverGate::release(core, kEnd + kCostly - 1).empty());
    const std::vector<RxItem> both = ReceiverGate::release(core, kEnd + kCostly);
    CHECK(both.size() == 2);
    if (both.size() != 2) return;
    CHECK(delay_of(both[0]) == kCostly && delay_of(both[1]) == kCheap);
    CHECK(both[0].at == kEnd + kCostly && both[1].at == kEnd + kCostly);

    // The progress is still held: a cheap event passes it at its own time.
    ReceiverGate::hold(core, event(kCheap), kEnd);
    const std::vector<RxItem> passed = ReceiverGate::release(core, kEnd + kCheap);
    CHECK(passed.size() == 1 && passed.front().event && passed.front().at == kEnd + kCheap);
    CHECK(ReceiverGate::release(core, kEnd + kBound).size() == 1);

    ReceiverGate::hold(core, ack, kEnd);
    ReceiverGate::hold(core, event(kCheap), kEnd);
    CHECK(ReceiverGate::release(core, kEnd + kBound - 1).empty());
    const std::vector<RxItem> after = ReceiverGate::release(core, kEnd + kBound);
    CHECK(after.size() == 2);
    if (after.size() != 2) return;
    CHECK(after[0].ack && after[1].event && after[1].at == kEnd + kBound);
}

}  // namespace ultra::engine
