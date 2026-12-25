// A station that answers on both bands (StationSettings::answers_both_bands; docs/design/engine.md,
// The call's band): it hears either band's call while idle, and the whole call goes on its
// caller's.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "tx/ack_tx.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

StationSettings onBand(const char* callsign, std::uint64_t seed, Band band, bool both) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.band = band;
    settings.answers_both_bands = both;
    settings.data_rung = kNoRung;
    settings.short_attempts = 1;
    return settings;
}

struct Pair {
    Station a;
    Station b;
    Air air{0, 11, 22};
};

// `caller` sends `callee` a file; both disconnect, and every frame either decoded meanwhile was on
// `band`.
void transferOn(Pair& pair, Band band, Station& caller, Station& callee, const char* callee_name) {
    constexpr double kLimit = 300.0;
    const std::size_t caller_heard = caller.frames_heard.size();
    const std::size_t callee_heard = callee.frames_heard.size();
    const auto ended = [](const Station& station) {
        return station.count(StationEventKind::Disconnected);
    };
    const auto caller_calls = ended(caller);
    const auto callee_calls = ended(callee);
    const std::vector<std::uint8_t> file = fileOf(400, callee_heard + 7);
    CHECK(caller.core.sendFile(file) && caller.core.call(callsignOf(callee_name)));
    CHECK(runUntil(pair.a, pair.b, pair.air, kLimit, [&] {
              return ended(caller) > caller_calls && ended(callee) > callee_calls;
          }) > 0.0);
    // A station that sent a Disconnect answers no one until the peer's Ident could have ended.
    const SampleTime over = pair.air.at + samplesFromMs(20'000);
    while (pair.air.at < over)
        step(pair.a, pair.b, pair.air, kQuiet);
    std::vector<std::uint8_t> received;
    CHECK(callee.core.takeFile(received) && received == file);
    const auto on_band = [band](const StationEvent& event) {
        return event.frame_kind != rx::RxEventKind::FrameDecoded || event.evidence.band == band;
    };
    const auto since = [&](const Station& station, std::size_t from) {
        const auto first = station.frames_heard.begin() + static_cast<std::ptrdiff_t>(from);
        return first != station.frames_heard.end() &&
               std::all_of(first, station.frames_heard.end(), on_band);
    };
    CHECK(since(caller, caller_heard) && since(callee, callee_heard));
}

}  // namespace

// The same two stations, one call each way: each call goes on its caller's own band, so both leave
// a call on one band ready for the next on the other.
ULTRA_TEST(aStationTakesACallOnEitherBand) {
    Pair pair{.a = Station(onBand("VE2ABC", 1, Band::Narrow, true)),
              .b = Station(onBand("W1AW", 2, Band::Wide, true))};
    transferOn(pair, Band::Narrow, pair.a, pair.b, "W1AW");
    transferOn(pair, Band::Wide, pair.b, pair.a, "VE2ABC");
    transferOn(pair, Band::Narrow, pair.a, pair.b, "W1AW");
    CHECK(pair.a.connected.size() == 3 && pair.b.connected.size() == 3);
    CHECK(std::ranges::all_of(pair.b.connected, &StationEvent::short_call));
}

// The default: a station on its own band alone answers no call on the other.
ULTRA_TEST(aStationOnItsOwnBandAnswersNoOther) {
    Pair pair{.a = Station(onBand("VE2ABC", 1, Band::Narrow, false)),
              .b = Station(onBand("W1AW", 2, Band::Wide, false))};
    CHECK(!StationSettings{}.answers_both_bands);
    CHECK(pair.a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(pair.a, pair.b, pair.air, 300.0,
                   [&] { return pair.a.saw(StationEventKind::CallFailed); }) > 0.0);
    CHECK(pair.b.sent == 0 && pair.b.connected.empty());
}

namespace {

// When B, hanging up on A's transfer, calls A back.
enum class Redial : std::uint8_t { AtHangUp, AtHangUpCloseMissed, AfterItsClose };

StationSettings closingStation(const char* callsign, std::uint64_t seed, Band band) {
    StationSettings settings = slowToHear(callsign, seed);  // 2 s: A's recovery shows in B's wait
    settings.band = band;
    settings.answers_both_bands = true;
    settings.data_rung = RungCode{2};
    return settings;
}

std::size_t keyDowns(const Station& station) {
    return transmissions(station).size();
}

// Steps until B has keyed down once more and is off the air.
void untilKeyed(Pair& pair, SampleTime limit) {
    const std::size_t before = keyDowns(pair.b);
    std::size_t seen = pair.b.controls_sent.size() + static_cast<std::size_t>(pair.b.sent);
    bool keyed = false;
    while ((!keyed || pair.b.core.transmitting()) && pair.air.at < limit) {
        step(pair.a, pair.b, pair.air, kQuiet);
        const std::size_t sent =
            pair.b.controls_sent.size() + static_cast<std::size_t>(pair.b.sent);
        if (sent == seen) continue;  // the air is scanned once per transmission B reports
        seen = sent;
        keyed = keyDowns(pair.b) > before;
    }
    CHECK(keyDowns(pair.b) == before + 1);
}

// A calls B on A's band and B hangs up during the transfer, calling A back on B's own. The first
// call closes on its own band: each Close there, heard; then B's Connect, once A hears again.
void checkRedialAcrossBands(Band called, Band own, Redial redial) {
    Pair pair{.a = Station(closingStation("VE2ABC", 1, called)),
              .b = Station(closingStation("W1AW", 2, own))};
    auto& [a, b, air] = pair;
    constexpr SampleTime kLimit = samplesFromMs(400'000);
    CHECK(a.core.sendFile(fileOf(600, 3)) && a.core.call(callsignOf("W1AW")));
    while (a.answered == 0 && air.at < kLimit)
        step(a, b, air, kQuiet);
    const SampleTime hung = air.at;
    CHECK(b.core.hangUp());
    if (redial == Redial::AfterItsClose) untilKeyed(pair, kLimit);
    CHECK(!a.saw(StationEventKind::Disconnected));
    CHECK(b.core.call(callsignOf("VE2ABC")));
    if (redial == Redial::AtHangUpCloseMissed) {
        a.deaf_to_peer = true;
        untilKeyed(pair, kLimit);
        a.deaf_to_peer = false;
    }
    CHECK(runUntil(a, b, air, 300.0,
                   [&] { return a.connected.size() == 2 && b.connected.size() == 2; }) > 0.0);
    CHECK(a.failed_why == std::vector<TransferEnd>{TransferEnd::PeerClosed});

    const SampleTime close = tx::ackShapeFor(called, RungCode{2}).rendered_samples;
    std::vector<SampleTime> closes;
    SampleTime connect = -1;
    for (const auto& [first, last] : transmissions(b)) {
        if (first < hung || connect >= 0) continue;
        if (last - first < session::CallControl::longFrameSamples(own) - 4)
            closes.push_back(last - first);
        else
            connect = first;
    }
    CHECK(closes.size() == (redial == Redial::AtHangUpCloseMissed ? 2U : 1U));
    CHECK(std::ranges::all_of(
        closes, [close](SampleTime span) { return span <= close && span > close - 480; }));
    SampleTime disconnect_end = -1;
    for (const auto& [first, last] : transmissions(a))
        if (first < connect) disconnect_end = last;
    CHECK(disconnect_end > 0 && connect >= disconnect_end + a.keying.rx_recovery);
    CHECK(connect <= disconnect_end + a.keying.rx_recovery + samplesFromMs(100));
    // A answers that Connect, as soon as B hears again.
    const SampleTime connect_end = connect + session::CallControl::longFrameSamples(own);
    SampleTime answer = -1;
    for (const auto& [first, last] : transmissions(a))
        if (answer < 0 && first > connect) answer = first;
    CHECK(answer >= connect_end + b.keying.rx_recovery);
    CHECK(answer <= connect_end + b.keying.rx_recovery + wire::kMaxAnswerLateness);
}

}  // namespace

// One test a call: each is a whole contact and a redial, among the module's longest.
ULTRA_TEST(aWideRedialAtTheHangUpLeavesTheNarrowCallItsOwn) {
    checkRedialAcrossBands(Band::Narrow, Band::Wide, Redial::AtHangUp);
}

ULTRA_TEST(aNarrowRedialAtTheHangUpLeavesTheWideCallItsOwn) {
    checkRedialAcrossBands(Band::Wide, Band::Narrow, Redial::AtHangUp);
}

ULTRA_TEST(aWideRedialWaitsForTheNarrowCallsMissedClose) {
    checkRedialAcrossBands(Band::Narrow, Band::Wide, Redial::AtHangUpCloseMissed);
}

ULTRA_TEST(aNarrowRedialWaitsForTheWideCallsMissedClose) {
    checkRedialAcrossBands(Band::Wide, Band::Narrow, Redial::AtHangUpCloseMissed);
}

ULTRA_TEST(aWideRedialAfterItsCloseLeavesTheNarrowCallItsOwn) {
    checkRedialAcrossBands(Band::Narrow, Band::Wide, Redial::AfterItsClose);
}

ULTRA_TEST(aNarrowRedialAfterItsCloseLeavesTheWideCallItsOwn) {
    checkRedialAcrossBands(Band::Wide, Band::Narrow, Redial::AfterItsClose);
}

}  // namespace ultra::engine
