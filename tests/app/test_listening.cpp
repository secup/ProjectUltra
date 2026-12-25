// Listening before a call: what the operator sees of it, and how each wait ends.

#include <algorithm>
#include <string>
#include <vector>

#include "app/contact_log.hpp"
#include "app/event_feed.hpp"
#include "app/station_controller.hpp"
#include "app/words.hpp"
#include "check.hpp"
#include "listening_station.hpp"

namespace ultra::app {

namespace {

using Air = ListeningStation::Air;

bool waits(const ListeningStation& on, double seconds) {
    const std::optional<Frequency>& frequency = on.station.snapshot().frequency;
    return frequency && frequency->waiting_s.value_or(0.0) >= seconds;
}

// Called while a carrier is on the frequency, and waiting for it to end.
struct Waiting {
    ListeningStation on;
    EventFeed::Reader told = on.station.events();

    Waiting() {
        on.air = Air::Carrier;
        CHECK(!on.hear(5.0, [] { return false; }));
        CHECK(on.station.call("W1AW", on.error));
        CHECK(on.hear(10.0, [this] { return waits(on, 8.0); }));
    }
    std::ptrdiff_t count(EventKind kind) const {
        return std::ranges::count(*told, kind, &Event::kind);
    }
};

}  // namespace

ULTRA_TEST(aCallOnAQuietFrequencyGoesOutAtOnce) {
    ListeningStation on;
    const StationSnapshot& now = on.station.snapshot();
    CHECK(headlineOf(now, on.station.answering()).detail ==
          "Answers a station that calls. The frequency: nothing heard");
    CHECK(!on.station.callAnyway(on.error) && on.error == "no call is being placed");
    CHECK(on.station.call("W1AW", on.error));
    CHECK(on.hear(1.0, [&now] { return now.transmitting; }));
}

ULTRA_TEST(aCallWaitsForTheFrequencyAndSaysWhatItHears) {
    Waiting waiting;
    ListeningStation& on = waiting.on;
    const StationSnapshot& now = on.station.snapshot();
    CHECK(now.call.phase == CallPhase::Calling && waiting.count(EventKind::Keyed) == 0);
    const Headline headline = headlineOf(now, on.station.answering());
    CHECK(headline.text == "Calling W1AW");
    CHECK(headline.detail.starts_with("Waiting: the frequency is in use, 14"));
    CHECK(headline.detail.ends_with(" dB over the noise, for 8 s"));
    CHECK(now.frequency && now.frequency->reading.signal &&
          now.frequency->reading.signal->frequency_hz);
    // The carrier ends: it goes by itself.
    on.air = Air::Quiet;
    CHECK(on.hear(20.0, [&now] { return now.transmitting; }));
    CHECK(waitingText(now).empty());
}

ULTRA_TEST(aCallGoesOutAnywayOnTheOperatorsWord) {
    Waiting waiting;
    ListeningStation& on = waiting.on;
    CHECK(on.station.callAnyway(on.error));
    CHECK(on.hear(1.0, [&on] { return on.station.snapshot().transmitting; }));
}

ULTRA_TEST(aWaitingCallIsTakenBackWithNothingSent) {
    Waiting waiting;
    ListeningStation& on = waiting.on;
    CHECK(on.station.hangUp(on.error));
    CHECK(!on.hear(2.0, [] { return false; }));
    CHECK(on.station.snapshot().call.phase == CallPhase::Idle);
    CHECK(waiting.count(EventKind::Keyed) == 0 && waiting.count(EventKind::Ended) == 1);
    CHECK(waiting.told->back().end == CallEnd::HungUp && !on.station.snapshot().ident_owed);
    CHECK(on.station.notices().back() == "the call to W1AW was taken back");
}

ULTRA_TEST(aCallWithNoSoundComingInSaysSo) {
    ListeningStation on;
    const EventFeed::Reader told = on.station.events();
    on.air = Air::NoAudio;
    CHECK(!on.hear(5.0, [] { return false; }));
    CHECK(on.station.call("W1AW", on.error));
    CHECK(on.hear(30.0, [&on] { return on.station.snapshot().call.phase == CallPhase::Idle; }));
    CHECK(std::ranges::count(*told, EventKind::Keyed, &Event::kind) == 0);
    CHECK(told->back().kind == EventKind::Ended && told->back().end == CallEnd::NoAudio);
    CHECK(on.station.notices().back() ==
          "the call to W1AW was given up: no sound comes in, check the cable and the sound card");
}

ULTRA_TEST(aStationThatDoesNotListenShowsNoFrequency) {
    SimulatedStations on;
    CHECK(!on.runUntil(1.0, [] { return false; }));
    CHECK(!on.a.settings().listen_first && !on.a.snapshot().frequency);
}

}  // namespace ultra::app
