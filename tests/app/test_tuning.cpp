// How far off the other station is tuned, against the dials the simulated radios are set to.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>

#include "app/tuning.hpp"
#include "check.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

// What a station said of the other's tuning through a whole call.
struct Said {
    std::size_t times = 0;
    double furthest_wrong_hz = 0.0;

    void look(const StationController& station, double truth_hz) {
        const std::optional<Tuning> tuning = tuningOf(station.snapshot().call);
        if (!tuning) return;
        ++times;
        furthest_wrong_hz = std::max(furthest_wrong_hz, std::abs(tuning->off_hz - truth_hz));
    }
};

// Each station reads the other's dial from its own, so the two readings have opposite signs.
void callAcross(Band band, double dial_hz) {
    SimulatedStations on(band, {.dial_hz = dial_hz});
    CHECK(on.air.truth(0, 1).dial_offset_hz == dial_hz);
    std::string error;
    CHECK(on.a.sendText("W1AW", "good morning", error) && on.a.call("W1AW", error));
    CHECK(!tuningOf(on.a.snapshot().call));  // calling, and nothing heard
    Said a;
    Said b;
    CHECK(on.runUntil(300.0, [&] {
        a.look(on.a, -dial_hz);
        b.look(on.b, dial_hz);
        return a.times != 0 && b.times != 0 && on.a.snapshot().call.phase == CallPhase::Idle &&
               on.b.snapshot().call.phase == CallPhase::Idle;
    }));
    CHECK_NEAR(a.furthest_wrong_hz, 0.0, 1.0);
    CHECK_NEAR(b.furthest_wrong_hz, 0.0, 1.0);
    CHECK(!tuningOf(on.a.snapshot().call) && !tuningOf(on.b.snapshot().call));
    CHECK(on.a.call("W1AW", error));
    CHECK(!tuningOf(on.a.snapshot().call));  // the last contact's is not this one's
}

CallStatus contactAt(double cfo_hz) {
    CallStatus call;
    call.phase = CallPhase::Connected;
    call.cfo_hz = cfo_hz;
    return call;
}

std::string textAt(double cfo_hz) {
    const std::optional<Tuning> tuning = tuningOf(contactAt(cfo_hz));
    return tuning ? tuningText(*tuning) : "";
}

}  // namespace

ULTRA_TEST(aStationAboveUsReadsPlus) {
    callAcross(Band::Wide, 7.3);
}

ULTRA_TEST(aStationBelowUsReadsMinus) {
    callAcross(Band::Wide, -7.3);
}

ULTRA_TEST(theTuningReadsAlikeAt500Hz) {
    callAcross(Band::Narrow, 7.3);
}

ULTRA_TEST(aStationFarOffIsWorthRetuning) {
    CHECK(textAt(7.3) == "+7.3 Hz off, corrected");
    CHECK(textAt(-7.3) == "-7.3 Hz off, corrected");
    CHECK(textAt(kRetuneFromHz - 0.1) == "+49.9 Hz off, corrected");
    CHECK(textAt(kRetuneFromHz + 0.1) == "+50.1 Hz off, retune");
    CHECK(textAt(-62.0) == "-62.0 Hz off, retune");
    CallStatus unheard = contactAt(0.0);
    unheard.cfo_hz.reset();
    CHECK(!tuningOf(unheard));
}

// The engine holds a call back while the air is busy, and may hear a third station meanwhile.
ULTRA_TEST(aFrameFromBeforeTheCallsRequestIsNotTheContacts) {
    ContactLog log;
    CallTracker tracker(log);
    const auto take = [&tracker](engine::StationEventKind kind, double cfo_hz) {
        engine::StationEvent event{};
        event.kind = kind;
        event.frame_kind = rx::RxEventKind::FrameDecoded;
        event.evidence.cfo_hz = cfo_hz;
        tracker.take(event);
    };
    const std::optional<wire::Callsign> called = wire::makeCallsign("W1AW");
    CHECK(called.has_value());
    if (!called) return;
    tracker.dialled(*called, {});
    take(engine::StationEventKind::FrameHeard, 40.0);
    CHECK(!tuningOf(tracker.status()));
    take(engine::StationEventKind::Calling, 0.0);
    CHECK(!tuningOf(tracker.status()));
    take(engine::StationEventKind::FrameHeard, 7.3);
    const std::optional<Tuning> tuning = tuningOf(tracker.status());
    CHECK(tuning && tuning->off_hz == 7.3);
}

}  // namespace ultra::app
