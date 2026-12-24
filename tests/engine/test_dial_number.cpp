// Every event of a call this station places carries the number its frontend gave, and each number
// gets exactly one end (docs/design/engine.md, A call's number).

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "check.hpp"
#include "engine/station_core.hpp"
#include "station_pair.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;
using Kind = StationEventKind;

std::size_t countOf(const Station& s, std::uint32_t dial, Kind kind) {
    return static_cast<std::size_t>(std::ranges::count_if(
        s.dials, [&](const StationEvent& e) { return e.dial == dial && e.kind == kind; }));
}

// The call's ends: one for every number, whatever became of it.
std::size_t endsOf(const Station& s, std::uint32_t dial) {
    return countOf(s, dial, Kind::CallFailed) + countOf(s, dial, Kind::Disconnected) +
           countOf(s, dial, Kind::Yielded);
}

std::size_t eventsOf(const Station& s, std::uint32_t dial) {
    return static_cast<std::size_t>(std::ranges::count(s.dials, dial, &StationEvent::dial));
}

}  // namespace

// Dialled, hung up and dialled again before the station's first step, to the same station.
ULTRA_TEST(aRedialInOneStepKeepsTheTwoCallsApart) {
    Station a(ofdmSettingsFor("VE2ABC", 7));
    Station b(ofdmSettingsFor("W1AW", 8));
    Air air{0, 71, 72};
    CHECK(a.core.sendFile(fileOf(40, 3)));
    CHECK(a.core.call(callsignOf("W1AW"), 11) && a.core.hangUp());
    CHECK(a.core.call(callsignOf("W1AW"), 12));
    CHECK(runUntil(a, b, air, 150.0, [&] { return countOf(a, 12, Kind::Disconnected) == 1; }) >
          0.0);
    CHECK(eventsOf(a, 11) == 2);
    CHECK(countOf(a, 11, Kind::Calling) == 1 && countOf(a, 11, Kind::Disconnected) == 1);
    CHECK(endsOf(a, 12) == 1 && countOf(a, 12, Kind::Connected) == 1);
    CHECK(countOf(a, 12, Kind::ItemsTaken) == 1 && countOf(a, 12, Kind::FileSent) == 1);
    CHECK(countOf(a, 12, Kind::TransferFailed) == 0);
    CHECK(b.dials.empty());  // the call came in
}

// A call the station cannot place fails under its own number, and the one under way goes on.
ULTRA_TEST(aCallPlacedDuringAnotherFailsAlone) {
    Station a(ofdmSettingsFor("VE2ABC", 7));
    Station b(ofdmSettingsFor("W1AW", 8));
    Air air{0, 71, 72};
    CHECK(a.core.call(callsignOf("W1AW"), 21) && a.core.call(callsignOf("K1ABC"), 22));
    CHECK(runUntil(a, b, air, 60.0, [&] { return countOf(a, 21, Kind::Connected) == 1; }) > 0.0);
    CHECK(eventsOf(a, 22) == 1 && countOf(a, 22, Kind::CallFailed) == 1);
    CHECK(endsOf(a, 21) == 0);
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, 60.0, [&] { return endsOf(a, 21) == 1; }) > 0.0);
    CHECK(a.core.call(callsignOf("VE2ABC"), 23));  // its own callsign
    CHECK(runUntil(a, b, air, 5.0, [&] { return endsOf(a, 23) == 1; }) > 0.0);
    CHECK(eventsOf(a, 23) == 1 && countOf(a, 23, Kind::CallFailed) == 1);
}

// The operator hangs up with two of three items to go: every item taken still has its outcome, and
// the queue keeps none of them for the next call.
ULTRA_TEST(aHangUpMidTransferEndsEveryItemTaken) {
    Station a(ofdmSettingsFor("VE2ABC", 7));
    Station b(ofdmSettingsFor("W1AW", 8));
    Air air{0, 71, 72};
    const wire::Callsign to = callsignOf("W1AW");
    CHECK(a.core.queueItem(to, {}, fileOf(20, 1)) && a.core.queueItem(to, {}, fileOf(9'000, 2)) &&
          a.core.queueItem(to, {}, fileOf(9'000, 3)));
    CHECK(a.core.call(to, 41));
    CHECK(runUntil(a, b, air, 150.0, [&] { return countOf(a, 41, Kind::FileSent) == 1; }) > 0.0);
    CHECK(a.taken == std::vector<std::uint32_t>{3});
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, 150.0, [&] { return b.saw(Kind::Disconnected); }) > 0.0);
    CHECK(countOf(a, 41, Kind::FileSent) == 1 && countOf(a, 41, Kind::TransferFailed) == 1);
    CHECK((a.failed_why == std::vector{TransferEnd::HungUp}) && endsOf(a, 41) == 1);
    CHECK(a.core.call(to, 42));
    CHECK(runUntil(a, b, air, 150.0, [&] { return countOf(a, 42, Kind::Connected) == 1; }) > 0.0);
    CHECK(countOf(a, 42, Kind::ItemsTaken) == 0);
}

// The same before any receipt: the one item fails, once.
ULTRA_TEST(aHangUpBeforeAnyReceiptFailsTheItem) {
    Station a(ofdmSettingsFor("VE2ABC", 7));
    Station b(ofdmSettingsFor("W1AW", 8));
    Air air{0, 71, 72};
    CHECK(a.core.sendFile(fileOf(9'000, 2)) && a.core.call(callsignOf("W1AW"), 51));
    CHECK(runUntil(a, b, air, 150.0, [&] { return countOf(a, 51, Kind::ItemsTaken) == 1; }) > 0.0);
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, 150.0, [&] { return b.saw(Kind::Disconnected); }) > 0.0);
    CHECK(countOf(a, 51, Kind::FileSent) == 0 && endsOf(a, 51) == 1);
    CHECK((a.failed_why == std::vector{TransferEnd::HungUp}));
}

// Both call at once: the one that answers instead is told its own call is over, and the call it
// takes is not one it placed.
ULTRA_TEST(aCallThatGivesWayEndsUnderItsNumber) {
    Station a(ofdmSettingsFor("VE2ABC", 7));
    Station b(ofdmSettingsFor("W1AW", 8));
    Air air{0, 71, 72};
    CHECK(a.core.call(callsignOf("W1AW"), 31) && b.core.call(callsignOf("VE2ABC"), 32));
    CHECK(runUntil(a, b, air, 300.0,
                   [&] { return a.saw(Kind::Connected) && b.saw(Kind::Connected); }) > 0.0);
    CHECK(a.saw(Kind::Yielded) != b.saw(Kind::Yielded));
    const bool a_answers = a.saw(Kind::Yielded);
    const Station& answerer = a_answers ? a : b;
    const Station& caller = a_answers ? b : a;
    CHECK(endsOf(answerer, a_answers ? 31 : 32) == 1);
    CHECK(answerer.connected.size() == 1 && answerer.connected.front().dial == 0);
    CHECK(caller.connected.size() == 1 && endsOf(caller, a_answers ? 32 : 31) == 0);
    CHECK(caller.connected.front().dial == (a_answers ? 32U : 31U));
    const auto at = [&](Kind kind) { return std::ranges::find(answerer.events, kind); };
    CHECK(at(Kind::Yielded) < at(Kind::Connected));
}

}  // namespace ultra::engine
