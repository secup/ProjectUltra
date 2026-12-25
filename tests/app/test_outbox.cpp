// The queue against a core that answers late: its word, not the operator's click, says what went.

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "app/outbox.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

using Kind = engine::StationEventKind;
using Ids = Outbox::Ids;

wire::Callsign theOther() {
    return wire::makeCallsign("W1AW").value_or(wire::Callsign{});
}

engine::StationEvent eventOf(Kind kind, std::uint32_t items = 0) {
    engine::StationEvent event{};
    event.kind = kind;
    event.peer = wire::hashCallsign(theOther());
    event.items = items;
    return event;
}

// A station whose core carries out nothing: a test speaks for it.
struct Waiting {
    ContactLog log;
    EventFeed feed;
    CallTracker calls{log, feed};
    Outbox outbox{log, calls};
    engine::StationCore core;
    std::string error;

    Waiting() : core(settingsOf()) {}
    static engine::StationSettings settingsOf() {
        std::string error;
        const std::optional<StationPlan> plan = planStation(operatorOf("VE2ABC"), error);
        CHECK(plan.has_value());
        engine::StationSettings settings = plan.value_or(StationPlan{}).station;
        settings.threading = engine::Threading::Inline;
        return settings;
    }
    std::uint64_t queue(const std::string& text) {
        LogEntry entry;
        entry.bytes.assign(text.begin(), text.end());
        CHECK(outbox.queue(theOther(), std::move(entry), error));
        outbox.hand(core);
        return log.entries().back().id;
    }
    bool remove(const Ids& ids) { return outbox.remove(ids, &core, error); }
    void takes(const engine::StationEvent& event) { calls.taken(event, outbox.taken(event)); }
};

}  // namespace

ULTRA_TEST(aDeletionTheCallWasFasterThanIsToldAndItsEntryStays) {
    Waiting on;
    const std::uint64_t one = on.queue("one");
    const std::uint64_t two = on.queue("two");
    const std::uint64_t three = on.queue("three");
    CHECK(on.remove({one}) && on.outbox.waiting("W1AW") == Ids({two, three}));
    CHECK(!on.outbox.handed("W1AW"));
    // The call's sender took two before it heard of the drop, which then found one.
    on.takes(eventOf(Kind::ItemsTaken, 2));
    CHECK(on.log.entry(one).progress == Progress::Sending &&
          on.log.entry(two).progress == Progress::Sending);
    CHECK(on.calls.notices().back().starts_with("1 deleted too late"));
    on.outbox.dropped(1);
    CHECK(on.log.find(three) != nullptr && !on.outbox.handed("W1AW"));
    on.outbox.hand(on.core);
    CHECK(on.outbox.handed("W1AW") && on.outbox.waiting("W1AW") == Ids{three});
}

ULTRA_TEST(whatWasQueuedBehindADropStaysBehindWhatItSpared) {
    Waiting on;
    const std::uint64_t one = on.queue("one");
    const std::uint64_t two = on.queue("two");
    CHECK(on.remove({one}));
    const std::uint64_t three = on.queue("three");
    CHECK(on.remove({three}));  // the core has not seen it yet
    CHECK(on.log.find(three) == nullptr && on.log.find(one) != nullptr);
    const std::uint64_t four = on.queue("four");
    on.outbox.dropped(2);
    CHECK(on.log.find(one) == nullptr);
    on.outbox.hand(on.core);
    on.takes(eventOf(Kind::ItemsTaken, 1));
    CHECK(on.log.entry(two).progress == Progress::Sending &&
          on.log.entry(four).progress == Progress::Queued);
}

ULTRA_TEST(aStationGoneTakesItsDeletedEntriesWithIt) {
    Waiting on;
    const std::uint64_t one = on.queue("one");
    const std::uint64_t two = on.queue("two");
    CHECK(on.remove({one}));
    on.outbox.stationGone();
    CHECK(on.log.queued() == Ids{two} && !on.outbox.handed("W1AW"));
}

// A first burst and the full call behind it differ in seq; what a call that came in carries is
// named by its seq; and a batch's failure may follow its call's end.
ULTRA_TEST(eachBatchHasItsOwnOutcomeWheneverItComes) {
    Waiting on;
    const std::uint64_t one = on.queue("one");
    const std::uint64_t two = on.queue("two");
    on.calls.dialled(9, theOther(), {one, two});
    CHECK(on.calls.carries(two) && !on.remove({two}));
    const auto of = [](Kind kind, std::uint32_t dial, std::uint16_t seq, std::uint16_t turn) {
        engine::StationEvent event = eventOf(kind, kind == Kind::ItemsTaken ? 2 : 0);
        event.dial = dial;
        event.seq = seq;
        event.turn = turn;
        return event;
    };
    on.takes(of(Kind::ItemsTaken, 9, 100, 0));
    const std::uint64_t three = on.queue("three");
    on.calls.take(of(Kind::FileSent, 9, 101, 0));
    on.calls.take(of(Kind::Disconnected, 9, 101, 0));
    CHECK(on.calls.status().phase == CallPhase::Idle);
    CHECK(on.log.entry(two).progress == Progress::Sending);
    on.takes(of(Kind::ItemsTaken, 0, 7, 1));
    engine::StationEvent lost = of(Kind::TransferFailed, 9, 101, 0);
    lost.transfer_end = engine::TransferEnd::LinkLost;
    on.calls.take(lost);
    CHECK(on.log.entry(one).progress == Progress::Delivered &&
          on.log.entry(two).progress == Progress::Failed);
    CHECK(on.log.entry(three).progress == Progress::Sending);
    on.calls.take(of(Kind::FileSent, 0, 7, 1));
    CHECK(on.log.entry(three).progress == Progress::Delivered);
}

}  // namespace ultra::app
