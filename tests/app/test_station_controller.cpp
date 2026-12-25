// The controller's calls, whole: two of them over one simulated air.

#include <cstdint>
#include <string>
#include <vector>

#include "app/station_controller.hpp"
#include "check.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

std::string textOf(const LogEntry& entry) {
    return {entry.bytes.begin(), entry.bytes.end()};
}

}  // namespace

ULTRA_TEST(aMessageAndAFileGoEachWayInTheirOwnCalls) {
    SimulatedStations on;
    std::string error;
    const std::vector<std::uint8_t> file = incompressible(600);
    CHECK(on.a.sendText("w1aw", "good morning", error));
    CHECK(on.a.sendFile("W1AW", "log.txt", file, error));
    CHECK(on.a.log().entries().front().progress == Progress::Queued);
    CHECK(on.a.call("W1AW", error));
    CHECK(on.a.snapshot().call.phase == CallPhase::Calling && on.a.snapshot().call.peer == "W1AW");
    CHECK(on.runUntil(60.0, [&on] { return on.b.snapshot().call.phase == CallPhase::Connected; }));
    CHECK(on.runUntilIdle(300.0));
    CHECK(on.a.log().entries().size() == 2 && on.b.log().entries().size() == 2);
    if (on.a.log().entries().size() != 2 || on.b.log().entries().size() != 2) return;
    for (const LogEntry& sent : on.a.log().entries())
        CHECK(sent.progress == Progress::Delivered && sent.peer == "W1AW");
    const LogEntry& text = on.b.log().entry(0);
    CHECK(text.direction == Direction::Received && textOf(text) == "good morning");
    CHECK(text.peer == "VE2ABC");  // proven in the call, though never dialled from here
    CHECK(on.b.log().entry(1).content.name == "log.txt" && on.b.log().entry(1).bytes == file);
    const CallStatus& heard = on.b.snapshot().call;
    CHECK(heard.snr_db && *heard.snr_db > 14.0 && *heard.snr_db < 26.0);

    CHECK(on.b.sendText("VE2ABC", "and to you", error));
    CHECK(on.b.sendFile("VE2ABC", "reply.bin", file, error));
    CHECK(on.b.call("VE2ABC", error));
    CHECK(on.runUntil(60.0, [&on] { return on.a.snapshot().call.phase == CallPhase::Connected; }));
    CHECK(on.a.snapshot().call.peer == "W1AW");
    CHECK(on.runUntilIdle(300.0));
    CHECK(on.a.log().entries().size() == 4);
    if (on.a.log().entries().size() != 4) return;
    CHECK(textOf(on.a.log().entry(2)) == "and to you" && on.a.log().entry(3).bytes == file);
    CHECK(on.b.log().entry(2).progress == Progress::Delivered &&
          on.b.log().entry(3).progress == Progress::Delivered);
}

// The receiver commands the rung (StationSettings::ofdm_rate): without a policy no call ever climbs
// by command, and nothing says so.
ULTRA_TEST(aFilesReceiverRaisesTheSpeed) {
    SimulatedStations on;
    std::string error;
    CHECK(on.a.sendFile("W1AW", "big.bin", incompressible(24'000), error) &&
          on.a.call("W1AW", error));
    std::optional<RungCode> first;
    std::optional<RungCode> top;
    std::optional<RungCode> top_heard;  // what the receiving operator is shown
    CHECK(on.runUntil(300.0, [&] {
        const std::optional<RungCode> heard = on.b.snapshot().call.rung;
        if (heard && (!top_heard || top_heard->value < heard->value)) top_heard = heard;
        const std::optional<RungCode> rung = on.a.snapshot().call.rung;
        if (rung && !first) first = rung;
        if (rung && (!top || top->value < rung->value)) top = rung;
        return on.a.log().entry(0).progress == Progress::Delivered;
    }));
    CHECK(first && top && first->value < top->value);
    CHECK(top_heard == top);
    // A burst heard as the call closes is not the next call's.
    CHECK(on.runUntilIdle(300.0));
    CHECK(!on.b.snapshot().call.rung);
}

ULTRA_TEST(aCallNobodyTakesLeavesItsMessageQueuedForTheNext) {
    SimulatedStations on;
    std::string error;
    on.b.stopAtOnce();
    CHECK(on.a.sendText("W1AW", "are you there", error) && on.a.call("W1AW", error));
    CHECK(on.runUntilIdle(300.0));
    CHECK(on.a.log().entry(0).progress == Progress::Queued);
    CHECK(on.b.start(error));
    CHECK(on.a.call("W1AW", error));
    CHECK(on.runUntil(300.0, [&on] {
        return on.a.log().entry(0).progress == Progress::Delivered &&
               on.a.snapshot().call.phase == CallPhase::Idle;
    }));
    CHECK(on.b.log().entries().size() == 1);
}

// Both dial at once: one call is made, and the answerer's message waits for its own next one.
ULTRA_TEST(crossedCallsLoseNeitherMessage) {
    SimulatedStations on;
    std::string error;
    CHECK(on.a.sendText("W1AW", "from A", error) && on.b.sendText("VE2ABC", "from B", error));
    CHECK(on.a.call("W1AW", error) && on.b.call("VE2ABC", error));
    const auto delivered = [](const StationController& station) {
        return station.log().entry(0).progress == Progress::Delivered;
    };
    CHECK(on.runUntilIdle(400.0));
    CHECK(delivered(on.a) != delivered(on.b));  // one call served both dials
    for (int call = 0; call < 5 && !(delivered(on.a) && delivered(on.b)); ++call) {
        CHECK(on.a.log().entry(0).progress != Progress::Failed);
        CHECK(on.b.log().entry(0).progress != Progress::Failed);
        const bool a_waits = !delivered(on.a);
        CHECK((a_waits ? on.a : on.b).call(a_waits ? "W1AW" : "VE2ABC", error));
        CHECK(on.runUntilIdle(400.0));
    }
    CHECK(delivered(on.a) && delivered(on.b));
    CHECK(on.a.log().entries().size() == 2 && on.b.log().entries().size() == 2);
}

ULTRA_TEST(aHangUpFailsWhatWasStillGoing) {
    SimulatedStations on;
    std::string error;
    CHECK(on.a.sendFile("W1AW", "long.bin", incompressible(20'000), error) &&
          on.a.call("W1AW", error));
    CHECK(on.runUntil(100.0, [&on] { return on.a.log().entry(0).progress == Progress::Sending; }));
    CHECK(on.a.hangUp(error));
    CHECK(on.runUntilIdle(300.0));
    CHECK(on.a.log().entry(0).progress == Progress::Failed && !on.a.log().entry(0).why.empty());
    CHECK(on.b.log().entries().empty());
}

ULTRA_TEST(aStopLetsTheCallCloseAndThenTurnsTheStationOff) {
    SimulatedStations on;
    std::string error;
    CHECK(on.a.call("W1AW", error));
    CHECK(on.runUntil(60.0, [&on] { return on.a.snapshot().call.phase == CallPhase::Connected; }));
    on.a.stop();
    CHECK(on.a.snapshot().power == Power::Stopping && !on.a.call("W1AW", error));
    CHECK(on.runUntil(120.0, [&on] { return on.a.snapshot().power == Power::Off; }));
    CHECK(on.a.snapshot().fault.empty() && on.a.snapshot().call.phase == CallPhase::Idle);
    CHECK(on.runUntil(30.0, [&on] { return on.b.snapshot().call.phase == CallPhase::Idle; }));
    CHECK(on.a.start(error));
}

ULTRA_TEST(aLostCardTurnsTheStationOffAndSaysWhy) {
    SimulatedStations on;
    std::string error;
    CHECK(on.a.sendText("W1AW", "hello", error) && on.a.call("W1AW", error));
    on.a_computer.fault = "the sound card is gone";
    on.a.update();
    CHECK(on.a.snapshot().power == Power::Off && on.a.snapshot().fault == "the sound card is gone");
    CHECK(on.a.snapshot().call.phase == CallPhase::Idle && !on.a.snapshot().transmitting);
    CHECK(on.a.log().entry(0).progress == Progress::Queued);
    // The next station is handed the message anew.
    on.a_computer.fault.clear();
    CHECK(on.a.start(error) && on.a.snapshot().fault.empty() && on.a.call("W1AW", error));
    CHECK(
        on.runUntil(300.0, [&on] { return on.a.log().entry(0).progress == Progress::Delivered; }));
}

// The card has delivered nothing yet.
ULTRA_TEST(aStationJustTurnedOnSaysHowItAnswers) {
    SimulatedComputer computer(1);
    StationController station(operatorOf("VE2ABC"), computer.machine());
    std::string error;
    CHECK(station.start(error));
    station.update();
    CHECK(station.answering() == session::Answering::Automatic);
}

ULTRA_TEST(aRefusedCommandSaysWhyAndChangesNothing) {
    SimulatedComputer computer(1);
    StationController station(operatorOf("VE2ABC"), computer.machine());
    std::string error;
    const auto refused = [&error](bool done) {
        const bool explained = !error.empty();
        error.clear();
        return !done && explained;
    };
    CHECK(refused(station.call("W1AW", error)));  // off
    CHECK(refused(station.hangUp(error)));
    CHECK(refused(station.sendText("W1AW", "", error)));
    CHECK(refused(station.sendText("not a call", "hi", error)));
    CHECK(refused(station.sendFile("W1AW", "../etc", {1}, error)));
    CHECK(refused(
        station.sendFile("W1AW", "big", std::vector<std::uint8_t>(std::size_t{1} << 24), error)));
    CHECK(station.log().entries().empty());
    OperatorSettings changed = operatorOf("VE2ABC");
    changed.capture = "missing";
    CHECK(station.configure(changed, error));
    CHECK(refused(station.start(error)) && station.snapshot().power == Power::Off);
    changed.capture.clear();
    CHECK(station.configure(changed, error));
    CHECK(refused(station.start(error)));  // and no other device stands in
    changed.capture = "simulated";
    CHECK(station.configure(changed, error) && station.start(error));
    CHECK(refused(station.start(error)));
    CHECK(refused(station.call("VE2ABC", error)));  // itself
    CHECK(station.call("W1AW", error) && refused(station.call("K1ABC", error)));
    CHECK(refused(station.configure(changed, error)));  // a call is up
    CHECK(station.hangUp(error) && station.snapshot().call.phase == CallPhase::Idle);
}

}  // namespace ultra::app
