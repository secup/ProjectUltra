// The connect pick over the air (docs/design/session.md, The connect pick): two stations left to
// pick (data_rung kNoRung, the default) start their call at the rung the answerer named from the
// Connect's chirp reading, the same at both ends; a caller's fixed rung is named whatever the
// reading.

#include <utility>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "station_pair.hpp"

namespace ultra::engine {

using namespace station_pair;

namespace {

// Both stations' first data rung once connected: the caller's, the answerer's.
std::pair<RungCode, RungCode> connectedAt(RungCode caller_rung, RungCode answerer_rung) {
    StationSettings caller = settingsFor("VE2ABC", 7);
    StationSettings answerer = settingsFor("W1AW", 8);
    caller.data_rung = caller_rung;
    answerer.data_rung = answerer_rung;
    Station a(caller);
    Station b(answerer);
    Air air{0, 71, 72};
    CHECK(a.core.call(answerer.callsign));
    CHECK(runUntil(a, b, air, 60.0, [&] {
              return a.saw(StationEventKind::Connected) && b.saw(StationEventKind::Connected);
          }) > 0.0);
    CHECK(!a.connected.empty() && !b.connected.empty());
    if (a.connected.empty() || b.connected.empty()) return {kNoRung, kNoRung};
    return {a.connected.front().data_rung, b.connected.front().data_rung};
}

}  // namespace

// On the quiet path the chirp reads high: the pick crosses to OFDM, and both ends agree.
ULTRA_TEST(twoStationsLeftToPickStartAtTheAnswerersPick) {
    const auto [caller, answerer] = connectedAt(kNoRung, kNoRung);
    CHECK(caller == answerer && isOfdm(caller));
}

ULTRA_TEST(aCallersFixedRungIsNamedWhateverTheReading) {
    constexpr RungCode kFixed{2};
    const auto [caller, answerer] = connectedAt(kFixed, kNoRung);
    CHECK(caller == kFixed && answerer == kFixed);
}

}  // namespace ultra::engine
