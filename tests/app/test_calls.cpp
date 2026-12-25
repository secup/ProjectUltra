// What becomes of each call and of what it carries: crossed, refused, cut, and kept open for both.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "app/station_controller.hpp"
#include "check.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

using Texts = std::vector<std::string>;

void queueText(StationController& station, const std::string& to, const std::string& text) {
    std::string error;
    CHECK(station.sendText(to, text, error));
}

Texts receivedBy(const StationController& station) {
    Texts texts;
    for (const LogEntry& entry : station.log().entries())
        if (entry.direction == Direction::Received)
            texts.emplace_back(entry.bytes.begin(), entry.bytes.end());
    return texts;
}

std::ptrdiff_t told(const StationController& station, const std::string& notice) {
    return std::ranges::count(station.notices(), notice);
}

void keepCallsOpen(StationController& station) {
    OperatorSettings settings = station.settings();
    settings.keep_open = true;
    std::string error;
    station.stopAtOnce();
    CHECK(station.configure(settings, error) && station.start(error));
}

bool delivered(const StationController& station) {
    return std::ranges::all_of(station.log().entries(), [](const LogEntry& entry) {
        return entry.progress == Progress::Delivered;
    });
}

}  // namespace

// The operator dials while the station, unseen, already answers another: that dial alone ends.
ULTRA_TEST(aDialRefusedForAnotherCallLeavesThatCallAndItsOwnQueueAlone) {
    SimulatedStations on;
    std::string error;
    // More than the first burst holds: under way still when A's operator dials.
    CHECK(on.b.sendFile("VE2ABC", "long.bin", incompressible(20'000), error));
    queueText(on.a, "K1ABC", "for K1ABC");
    CHECK(on.b.call("VE2ABC", error));
    // A's frontend looks away while its station answers.
    for (int k = 0; k < 1200 && on.b.snapshot().call.phase != CallPhase::Connected; ++k) {
        on.air.run(samplesFromMs(50));
        on.b.update();
    }
    CHECK(on.b.snapshot().call.phase == CallPhase::Connected);
    CHECK(on.a.call("K1ABC", error));
    CHECK(on.runUntil(
        10.0, [&] { return told(on.a, "K1ABC was not called: another call was under way") == 1; }));
    CHECK(on.a.snapshot().call.phase == CallPhase::Connected);
    CHECK(on.a.log().queued("K1ABC").size() == 1);
    CHECK(on.runUntilIdle(300.0));
    CHECK(receivedBy(on.a).size() == 1 && delivered(on.b));
    CHECK(on.a.log().queued("K1ABC").size() == 1);
}

ULTRA_TEST(aCrossedCallSaysSoAndCarriesOneSidesMessage) {
    SimulatedStations on;
    std::string error;
    queueText(on.a, "W1AW", "from A");
    queueText(on.b, "VE2ABC", "from B");
    CHECK(on.a.call("W1AW", error) && on.b.call("VE2ABC", error));
    CHECK(on.runUntilIdle(400.0));
    StationController& yielded = receivedBy(on.a).empty() ? on.b : on.a;
    const StationController& caller = receivedBy(on.a).empty() ? on.a : on.b;
    const std::string other = &yielded == &on.a ? "W1AW" : "VE2ABC";
    CHECK(told(yielded, other + " called at the same time: its call is answered first") == 1);
    CHECK(told(yielded, "connected to " + other) == 1);
    CHECK(delivered(caller) && yielded.log().queued(other).size() == 1);
}

ULTRA_TEST(aHangUpInMidTransferFailsWhatWasNotConfirmedAndSaysWhy) {
    SimulatedStations on;
    std::string error;
    queueText(on.a, "W1AW", "first");
    CHECK(on.a.sendFile("W1AW", "long.bin", incompressible(20'000), error));
    CHECK(on.a.call("W1AW", error));
    CHECK(on.runUntil(
        100.0, [&on] { return on.a.log().entries().front().progress == Progress::Delivered; }));
    CHECK(on.a.hangUp(error) && on.runUntilIdle(300.0));
    const LogEntry& file = on.a.log().entries().back();
    CHECK(file.progress == Progress::Failed &&
          file.why == "you hung up before the other station confirmed it");
    CHECK(on.a.log().entries().front().progress == Progress::Delivered);
}

// One call, several batches each way: what is queued during it goes at that station's next turn.
ULTRA_TEST(aCallKeptOpenCarriesWhatEitherStationQueues) {
    SimulatedStations on;
    std::string error;
    keepCallsOpen(on.a);
    queueText(on.a, "W1AW", "a1");
    queueText(on.b, "VE2ABC", "b1");
    CHECK(on.a.call("W1AW", error));
    CHECK(on.runUntil(300.0, [&] { return receivedBy(on.a) == Texts{"b1"}; }));
    CHECK(on.b.snapshot().call.peer == "VE2ABC" && on.a.snapshot().call.peer == "W1AW");
    queueText(on.a, "W1AW", "a2");
    queueText(on.b, "VE2ABC", "b2");
    queueText(on.b, "VE2ABC", "b3");
    CHECK(on.runUntil(300.0, [&] {
        return receivedBy(on.a).size() == 3 && receivedBy(on.b).size() == 2 && delivered(on.a) &&
               delivered(on.b);
    }));
    CHECK(on.a.hangUp(error) && on.runUntilIdle(300.0));
    CHECK(receivedBy(on.a) == Texts({"b1", "b2", "b3"}) && receivedBy(on.b) == Texts({"a1", "a2"}));
    CHECK(delivered(on.a) && delivered(on.b));
    CHECK(told(on.a, "connected to W1AW") == 1 && told(on.b, "connected to VE2ABC") == 1);
}

ULTRA_TEST(whatIsDeletedDuringACallKeptOpenIsNeverSentAndTheRestOnce) {
    SimulatedStations on;
    std::string error;
    keepCallsOpen(on.a);
    CHECK(on.a.call("W1AW", error));
    CHECK(on.runUntil(100.0, [&] {
        return on.b.snapshot().call.phase == CallPhase::Connected &&
               on.b.snapshot().call.peer == "VE2ABC";
    }));
    for (const char* text : {"one", "two", "three"})
        queueText(on.b, "VE2ABC", text);
    const std::uint64_t two = on.b.log().queued().at(1);
    CHECK(!on.runUntil(0.1, [] { return false; }));  // the station's core has them now
    CHECK(on.b.remove(std::vector{two}, error));
    queueText(on.b, "VE2ABC", "four");
    CHECK(on.runUntil(300.0, [&] { return receivedBy(on.a).size() == 3; }));
    CHECK(on.b.log().find(two) == nullptr);
    CHECK(!on.runUntil(40.0, [&] { return receivedBy(on.a).size() > 3; }));
    CHECK(receivedBy(on.a) == Texts({"one", "three", "four"}) && delivered(on.b));
}

namespace {

// Two stations with no latency set, `periods` card periods (10 ms) from one program to the other:
// one text delivered within `limit` periods.
void callsAcross(std::size_t periods, Band band, int limit) {
    constexpr std::size_t kPeriod = 480;
    const std::size_t one_way = periods * kPeriod;
    struct Side {
        SimulatedComputer computer;
        StationController station;
        std::vector<float> heard = std::vector<float>(kPeriod);
        std::vector<float> played = std::vector<float>(kPeriod);
        std::deque<float> cable;  // out of this one

        Side(const char* callsign, std::uint64_t seed, std::size_t samples, Band band)
            : computer(seed),
              station(settingsOf(callsign, band), computer.machine()),
              cable(samples, 0.0F) {}
        static OperatorSettings settingsOf(const char* callsign, Band band) {
            OperatorSettings settings = operatorOf(callsign);
            settings.band = band;
            settings.input_latency_ms.reset();
            settings.output_latency_ms.reset();
            return settings;
        }
        void period(std::deque<float>& from) {
            std::copy_n(from.begin(), kPeriod, heard.begin());
            from.erase(from.begin(), from.begin() + kPeriod);
            computer.period(heard, played);
            cable.insert(cable.end(), played.begin(), played.end());
            station.update();
        }
    };
    Side a("VE2ABC", 1, one_way, band);
    Side b("W1AW", 1001, one_way, band);
    std::string error;
    CHECK(a.station.start(error) && b.station.start(error));
    queueText(a.station, "W1AW", "quick");
    CHECK(a.station.call("W1AW", error));
    for (int k = 0; k < limit && !delivered(a.station); ++k) {
        a.period(b.cable);
        b.period(a.cable);
    }
    CHECK(delivered(a.station) && receivedBy(b.station) == Texts{"quick"});
}

}  // namespace

ULTRA_TEST(dataWithNoNameArrivesInItsOrder) {
    SimulatedStations on;
    std::string error;
    CHECK(on.a.sendData("W1AW", {0, 13, 10, 255}, error) && on.a.sendData("W1AW", {1}, error));
    CHECK(!on.a.sendData("not a callsign", {1}, error) && !error.empty());
    CHECK(on.a.call("W1AW", error) && on.runUntilIdle(120.0));
    CHECK((receivedBy(on.b) == Texts{std::string("\0\r\n\xff", 4), "\x01"}) && delivered(on.a));
    for (const LogEntry& entry : on.b.log().entries())
        CHECK(entry.content.type == link::ContentType::Opaque && entry.content.name.empty());
}

// No program can read a card's latency. Unset, a call goes through at once from the quickest cards
// there can be to slow ones: a short call takes some 10 s, one whose answer was refused 20 more.
ULTRA_TEST(aCallNeedsNoLatencySetOnTheQuickestCards) {
    callsAcross(1, Band::Wide, 1500);
}

ULTRA_TEST(aCallNeedsNoLatencySetOnQuickCards) {
    callsAcross(3, Band::Wide, 1500);
}

ULTRA_TEST(aCallNeedsNoLatencySetOnSlowCards) {
    callsAcross(15, Band::Wide, 1500);
}

ULTRA_TEST(aNarrowCallNeedsNoLatencySetOnTheQuickestCards) {
    callsAcross(1, Band::Narrow, 3000);
}

ULTRA_TEST(aNarrowCallNeedsNoLatencySetOnSlowCards) {
    callsAcross(15, Band::Narrow, 3000);
}

}  // namespace ultra::app
