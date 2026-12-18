// A station whose callsign shares the called station's 24-bit hash - a twin - hears every frame
// addressed by that hash. The keys bound to the called station's callsign (wire::callPairKey) keep
// it out of the call. It may answer the signature and identify when it gives up.

#include <cstdint>
#include <vector>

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
    // The twin answers the signature but cannot open frame 3. Its closing Ident must finish
    // before the caller falls back to a full Connect.
    CHECK(twin.controls_sent.size() == 2 &&
          twin.controls_sent[0].control == session::ControlJob::AnswerSignature &&
          twin.controls_sent[1].control == session::ControlJob::Ident);
    CHECK(a.controls_sent.size() >= 3 &&
          a.controls_sent[2].control == session::ControlJob::Connect);
    const auto calls = transmissions(a);
    const auto answers = transmissions(twin);
    CHECK(calls.size() >= 3 && answers.size() == 2);
    if (calls.size() >= 3 && answers.size() == 2) CHECK(calls[2].first > answers[1].second);
    CHECK(!twin.saw(Kind::Connected) && !a.saw(Kind::Connected));
}

// A and B complete a short call while B's hash twin hears A. The twin's return
// path is cut so its answer cannot collide with B's and force a full fallback.
ULTRA_TEST(onlyTheCalledStationTakesTheShortCall) {
    Station a(withShortAttempts("VE2ABC", 1, 1));
    Station b(withShortAttempts("W1AW", 2, 1));
    Station twin(withShortAttempts(kTwin, 2, 1));
    const auto target = callsignOf("W1AW");
    CHECK(wire::hashCallsign(callsignOf(kTwin)) == wire::hashCallsign(target));
    const auto file = fileOf(16, 5);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(target));

    Air air{0, 11, 22};
    std::uint64_t noise = air.noise_b;  // the same path and noise as B
    while (air.at < kLinkLost && !b.saw(Kind::Disconnected)) {
        twin.capture(a, air.at, noise, kQuiet);
        twin.transmit(air.at, twin.core.period(twin.heard, twin.played));
        twin.poll();
        step(a, b, air, kQuiet);
        CHECK(twin.core.now() == air.at);
    }

    CHECK(b.saw(Kind::Disconnected));
    CHECK(a.connected.size() == 1 && a.connected[0].short_call);
    CHECK(b.connected.size() == 1 && b.connected[0].short_call);
    CHECK(a.count(Kind::FileSent) == 1 && b.count(Kind::FileReceived) == 1);
    std::vector<std::uint8_t> bytes;
    CHECK(b.core.takeFile(bytes) && bytes == file);
    CHECK(!b.core.takeFile(bytes));

    // Require the answer so a deaf twin cannot pass this check; its Ident follows when its wait
    // for frame 3 is over (its answer did not carry its callsign).
    CHECK(twin.controls_sent.size() == 2 &&
          twin.controls_sent[0].control == session::ControlJob::AnswerSignature &&
          twin.controls_sent[1].control == session::ControlJob::Ident);
    CHECK(twin.sent == 2);
    CHECK(!twin.saw(Kind::Connected));
    CHECK(!twin.saw(Kind::FileReceived));
    CHECK(!twin.core.takeFile(bytes));
}

}  // namespace ultra::engine
