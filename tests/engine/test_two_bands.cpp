// A station that answers on both bands (StationSettings::answers_both_bands; docs/design/engine.md,
// The call's band): it hears either band's call while idle, and the whole call goes on its
// caller's.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "rx/rx_event.hpp"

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

}  // namespace ultra::engine
