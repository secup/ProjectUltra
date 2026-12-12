// Calls that cross on the air: both stations call each other, and the higher hash waits for the
// lower's answer (Mac's review of CallControl; call_harness.hpp).

#include <cstdint>
#include <optional>
#include <vector>

#include "call_harness.hpp"
#include "check.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

using namespace harness;

namespace {

// The two stations, the higher hash first: W1AW (EFFAA8) over VE2ABC (B4DC2C).
struct Crossed {
    Station higher;
    Station lower;
    OnAir from_higher;  // its Connect, first on the air
    OnAir from_lower;   // the lower's, keyed just after: it decodes the higher's while keyed
};

// The lower's radio announces `lower_deaf` (a VOX hang can make it 2.5 s, longer than the
// answer envelope).
Crossed crossedCalls(std::uint64_t seed, SampleTime lower_deaf = kDeafAfter) {
    CallSettings lower = settingsFor("VE2ABC", seed + 50);
    lower.deaf_after = lower_deaf;
    Crossed c{stationOf("W1AW", seed),
              Station{CallControl(lower), wire::hashCallsign(lower.me), lower_deaf},
              {},
              {}};
    CHECK(c.higher.hash.value > c.lower.hash.value);
    c.higher.control.call(callsignOf("VE2ABC"));
    c.from_higher = c.higher.transmit(0, c.lower.hash).value_or(OnAir{});
    c.lower.control.call(callsignOf("W1AW"));
    c.from_lower = c.lower.transmit(c.from_higher.end + 480, c.higher.hash).value_or(OnAir{});
    return c;
}

}  // namespace

ULTRA_TEST(theHigherWaitsForTheAnswerAfterTheLowersConnect) {
    // The lower heard the higher's Connect: it answers right after its own. The higher decodes
    // the lower's Connect far past its own deadline, and with back-off slot 0 used to key its
    // retry over that answer. Several seeds, so slot 0 comes up.
    for (std::uint64_t seed = 1; seed <= 8; ++seed) {
        Crossed c = crossedCalls(seed);
        c.lower.control.heard(heardOf(c.from_higher));
        CHECK(c.lower.control.state() == CallState::Answered);
        c.higher.control.heard(heardOf(c.from_lower));
        const OnAir ack = c.lower.transmit(c.from_lower.end, c.higher.hash).value_or(OnAir{});
        // Everything the higher decides before the answer's chirp: no retry.
        for (SampleTime t = c.from_lower.end; t <= ack.start; t += 480)
            c.higher.control.advance(t);
        CHECK(!c.higher.control.nextJobAt() && c.higher.control.state() == CallState::Calling);
        c.higher.control.heard(heardOf(ack));
        CHECK(c.higher.control.state() == CallState::Connected);
        CHECK(c.lower.control.state() == CallState::Connected);
    }
}

ULTRA_TEST(aCrossedRetryWaitsForThePeerToHear) {
    // The lower never heard the higher's Connect. The higher's retry comes after the lower's
    // Connect, once the lower hears again - 2.5 s on its VOX radio, past the answer wait - and the
    // lower answers it.
    constexpr SampleTime kVoxDeaf = 120000;
    for (std::uint64_t seed = 1; seed <= 8; ++seed) {
        Crossed c = crossedCalls(seed, kVoxDeaf);
        c.higher.control.heard(heardOf(c.from_lower));
        const std::optional<OnAir> retry = nextFrame(c.higher, c.from_lower.end, c.lower.hash);
        CHECK(retry.has_value());
        if (!retry) continue;
        CHECK(retry->start >= c.from_lower.end + kVoxDeaf + kReplyGuard);
        c.lower.control.heard(heardOf(*retry));
        CHECK(c.lower.control.state() == CallState::Answered);
        const OnAir ack = c.lower.transmit(retry->end, c.higher.hash).value_or(OnAir{});
        c.higher.control.heard(heardOf(ack));
        CHECK(c.higher.control.state() == CallState::Connected);
        CHECK(c.lower.control.state() == CallState::Connected);
    }
}

ULTRA_TEST(aRenewedCallEndsTheSessionFirst) {
    // The peer lost the session and calls anew: the operator sees the old one end, then the new.
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    (void)eventsOf(b.control);
    OnAir again = connect;
    again.frame.seq = static_cast<std::uint16_t>(connect.frame.seq + 1);
    again.start = ack.end + 100000;
    b.control.heard(heardOf(again));
    (void)b.transmit(again.start + 400000, a.hash);
    CHECK((eventsOf(b.control) ==
           std::vector{CallEventKind::Disconnected, CallEventKind::Connected}));
}

}  // namespace ultra::session
