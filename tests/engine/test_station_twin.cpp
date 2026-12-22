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

// A collision between the two endpoints themselves cannot be resolved by addressing the
// called station by its full callsign. Frame 3 needs two different hashes on the air.
void callFromTwin(int attempts, bool reverse) {
    const char* me = reverse ? kTwin : "W1AW";
    const auto twin = callsignOf(reverse ? "W1AW" : kTwin);
    Station a(withShortAttempts(me, 1, attempts));
    Station b(withShortAttempts("VE2ABC", 2, attempts));
    Air air{0, 11, 22};
    CHECK(a.core.call(twin));  // command queued, outcome follows on the control step
    step(a, b, air, kQuiet);
    CHECK(a.count(Kind::CallFailed) == 1 && !a.saw(Kind::Calling));
    CHECK(a.core.settled() && a.sent == 0 && transmissions(a).empty());
    if (!a.saw(Kind::CallFailed)) return;
    CHECK(a.core.call(callsignOf("VE2ABC")));
    CHECK(runUntil(a, b, air, 60.0,
                   [&] { return a.saw(Kind::Connected) && b.saw(Kind::Connected); }) > 0.0);
    CHECK(a.count(Kind::CallFailed) == 1 && a.count(Kind::Calling) == 1);
    CHECK(!a.controls_sent.empty() &&
          a.controls_sent.front().control ==
              (attempts == 0 ? session::ControlJob::Connect : session::ControlJob::CallSignature));
}

}  // namespace

ULTRA_TEST(aCallBetweenHashTwinsFailsSilentlyOnAirAndLeavesTheStationReady) {
    for (const int attempts : {0, 1}) {
        callFromTwin(attempts, false);
        callFromTwin(attempts, true);
    }
}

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
    // The twin answers the signature but can open neither frame 3 nor the full Connect that
    // follows at once. Its closing Ident comes after that Connect.
    CHECK(twin.controls_sent.size() == 2 &&
          twin.controls_sent[0].control == session::ControlJob::AnswerSignature &&
          twin.controls_sent[1].control == session::ControlJob::Ident);
    CHECK(a.controls_sent.size() >= 3 &&
          a.controls_sent[2].control == session::ControlJob::Connect);
    const auto calls = transmissions(a);
    const auto answers = transmissions(twin);
    CHECK(calls.size() >= 3 && answers.size() == 2);
    if (calls.size() >= 3 && answers.size() == 2) CHECK(calls[2].second < answers[1].first);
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
    while (air.at < kLinkLost && (!b.saw(Kind::Disconnected) || twin.sent < 2)) {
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
