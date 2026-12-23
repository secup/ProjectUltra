// The frontend can hang up or redial as soon as an event arrives. These pairs keep playing
// beyond that instant, so a premature settled() cannot hide the next transmission.

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "session/call_control.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using Kind = StationEventKind;
using Job = session::ControlJob;

constexpr SampleTime kSecond = samplesFromMs(1000);

StationSettings defaultCall(const char* name, std::uint64_t seed) {
    StationSettings settings = settingsFor(name, seed);
    settings.short_attempts = StationSettings{}.short_attempts;
    return settings;
}

// Count actual radiated samples. A short gap between jobs can make two jobs look like one.
std::size_t simultaneous(const Station& a, const Station& b) {
    std::size_t count = 0;
    for (std::size_t i = 0; i < std::min(a.air.size(), b.air.size()); ++i)
        count += a.air[i] != 0.0F && b.air[i] != 0.0F;
    return count;
}

// A's FileSent queues the Disconnect. B's Disconnected arrives while the Ident behind that
// Disconnect is still playing. A redial from either end must respect the other end's turn.
void redial(bool sender, const char* target) {
    Station a(settingsFor("VE2ABC", 21));
    Station b(settingsFor("W1AW", 22));
    Air air{0, 11, 22};
    CHECK(a.core.sendFile(fileOf(35, 6)));
    CHECK(a.core.call(callsignOf("W1AW")));
    Station& dial = sender ? a : b;
    const Kind trigger = sender ? Kind::FileSent : Kind::Disconnected;
    while (!dial.saw(trigger) && air.at < 80 * kSecond)
        step(a, b, air, kQuiet);
    CHECK(dial.saw(trigger));
    CHECK(dial.core.call(callsignOf(target)));
    // One combined close, one possible return Ident, a Connect and its answer.
    const SampleTime limit = air.at + 50 * kSecond;
    const std::size_t sent = sender ? 3 : 2;
    while (dial.controls_sent.size() < sent && air.at < limit)
        step(a, b, air, kQuiet);
    CHECK(dial.controls_sent.size() == sent);
    if (dial.controls_sent.size() != sent) return;
    CHECK(dial.controls_sent.back().control == Job::Connect);
    CHECK(a.controls_sent.size() >= 2 && a.controls_sent[1].control == Job::Disconnect);
    if (sender) CHECK(b.controls_sent.size() >= 2 && b.controls_sent[1].control == Job::Ident);
    CHECK(simultaneous(a, b) == 0);
}

}  // namespace

ULTRA_TEST(theCloserLeavesRoomForTheOtherIdentBeforeRedialing) {
    redial(true, "W1AW");
}

ULTRA_TEST(aRedialReplacingAnIdentStillWaitsForTheClosersAir) {
    redial(false, "VE2ABC");
    redial(false, "K1ABC");
}

ULTRA_TEST(aSignatureHangUpIdentifiesAfterThePossibleAnswer) {
    CHECK(StationSettings{}.short_attempts == 1);
    for (const bool reported : {false, true}) {
        Station a(defaultCall("VE2ABC", 1));
        Station b(defaultCall("W1AW", 2));
        Air air{0, 11, 22};
        CHECK(a.core.call(callsignOf("W1AW")));
        while ((reported ? a.sent == 0 : air.at < kSecond) && air.at < 8 * kSecond)
            step(a, b, air, kQuiet);
        CHECK(reported ? a.sent == 1 : a.core.transmitting());
        CHECK(a.core.hangUp());
        bool premature = false;
        while (air.at < 70 * kSecond) {
            step(a, b, air, kQuiet);
            premature = premature || (a.core.settled() && a.controls_sent.size() < 2);
        }
        CHECK(!premature && a.core.settled());
        CHECK(a.controls_sent.size() == 2 && a.controls_sent[0].control == Job::CallSignature &&
              a.controls_sent[1].control == Job::Ident);
        CHECK(b.controls_sent.size() == 2 && b.controls_sent[0].control == Job::AnswerSignature &&
              b.controls_sent[1].control == Job::Ident);
        CHECK(simultaneous(a, b) == 0);
    }
}

ULTRA_TEST(aClosingReceiverOwingAnIdentStaysUnsettled) {
    Station a(settingsFor("VE2ABC", 21));
    Station b(settingsFor("W1AW", 22));
    Air air{0, 81, 82};
    CHECK(a.core.sendFile(fileOf(1500, 6)));
    CHECK(a.core.call(callsignOf("W1AW")));
    while (a.answered == 0 && air.at < 80 * kSecond)
        step(a, b, air, kQuiet);
    CHECK(a.answered == 1 && b.sent == 2);  // the first ACK carries no callsign
    CHECK(b.core.hangUp());
    bool premature = false;
    bool after_close = false;
    const SampleTime limit = air.at + 80 * kSecond;
    while (b.controls_sent.size() < 2 && air.at < limit) {
        step(a, b, air, kQuiet);
        if (b.controls_sent.size() >= 2) break;
        premature = premature || b.core.settled();
        after_close = after_close || (b.sent >= 3 && !b.core.transmitting());
    }
    CHECK(after_close && !premature);
    CHECK(b.controls_sent.size() == 2 && b.controls_sent.back().control == Job::Ident);
    CHECK(b.core.settled());
    CHECK(simultaneous(a, b) == 0);
}

}  // namespace ultra::engine
