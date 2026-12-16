// A station whose callsign shares the called station's 24-bit hash - a twin - hears every frame
// addressed by that hash. The keys bound to the called station's callsign (wire::callPairKey) keep
// it out of the call: it never connects, and never keys more than a short call's answer signature,
// which names only the hash.

#include <cstdint>

#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "session/call_control.hpp"
#include "wire/station.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using Kind = StationEventKind;

// N15TJZU's callsign hashes to W1AW's 24 bits (0xEFFAA8).
constexpr const char* kTwin = "N15TJZU";

StationSettings withShortAttempts(const char* callsign, std::uint64_t seed, int attempts) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = attempts;
    return settings;
}

// A calls W1AW, and only W1AW's twin listens: 60 s of air, past A's first attempts.
void callTheTwin(Station& a, Station& twin) {
    CHECK(wire::hashCallsign(callsignOf(kTwin)) == wire::hashCallsign(callsignOf("W1AW")));
    Air air{0, 11, 22};
    CHECK(a.core.call(callsignOf("W1AW")));
    (void)runUntil(a, twin, air, 60.0, [] { return false; });
    CHECK(a.sent >= 1);  // A called
}

}  // namespace

ULTRA_TEST(theFullConnectIsRefusedByTheCalledStationsHashTwin) {
    Station a(withShortAttempts("VE2ABC", 1, 0));
    Station twin(withShortAttempts(kTwin, 2, 0));
    callTheTwin(a, twin);
    CHECK(twin.sent == 0 && twin.decoded == 0);
    CHECK(!twin.saw(Kind::Connected) && !a.saw(Kind::Connected));
}

ULTRA_TEST(theShortCallIsRefusedByTheCalledStationsHashTwin) {
    Station a(withShortAttempts("VE2ABC", 1, 1));
    Station twin(withShortAttempts(kTwin, 2, 1));
    callTheTwin(a, twin);
    // The twin may answer the call signature, which names W1AW's hash alone; never more.
    CHECK(twin.controls_sent.size() <= 1);
    for (const StationEvent& sent : twin.controls_sent)
        CHECK(sent.control == session::ControlJob::AnswerSignature);
    CHECK(!twin.saw(Kind::Connected) && !a.saw(Kind::Connected));
}

}  // namespace ultra::engine
