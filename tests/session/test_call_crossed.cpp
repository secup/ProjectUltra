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

Station lowerStation(std::uint64_t seed, SampleTime deaf_after) {
    CallSettings settings = settingsFor("VE2ABC", seed + 50);
    settings.deaf_after = deaf_after;
    return Station{CallControl(settings), wire::hashCallsign(settings.me), deaf_after};
}

// Both call: the higher hash first, W1AW (EFFAA8) over VE2ABC (B4DC2C). The lower keys its
// Connect just after the higher's ends, so it decodes the higher's while keyed. Its radio
// announces `lower_deaf` (a VOX hang can make it 2.5 s, longer than the answer envelope).
class Crossed {
   public:
    explicit Crossed(std::uint64_t seed, SampleTime lower_deaf = kDeafAfter)
        : higher(stationOf("W1AW", seed)), lower(lowerStation(seed, lower_deaf)) {
        CHECK(higher.hash.value > lower.hash.value);
        higher.control.call(callsignOf("VE2ABC"));
        from_higher = higher.transmit(0, lower.hash).value_or(OnAir{});
        lower.control.call(callsignOf("W1AW"));
        from_lower = lower.transmit(from_higher.end + 480, higher.hash).value_or(OnAir{});
    }

    Station higher;
    Station lower;
    OnAir from_higher;
    OnAir from_lower;
};

}  // namespace

ULTRA_TEST(theHigherWaitsForTheAnswerAfterTheLowersConnect) {
    // The lower heard the higher's Connect: it answers right after its own. The higher decodes
    // the lower's Connect far past its own deadline, and with back-off slot 0 used to key its
    // retry over that answer. Several seeds, so slot 0 comes up.
    for (std::uint64_t seed = 1; seed <= 8; ++seed) {
        Crossed c(seed);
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
        Crossed c(seed, kVoxDeaf);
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

ULTRA_TEST(anUnsentConnectCostsNoAttempt) {
    // The higher calls with one attempt, but its Connect waits behind its transmitter when the
    // lower's arrives: dropping it must not spend the attempt. It keys once, after the lower hears
    // again; answered, the call connects, unanswered it fails after that one Connect.
    for (const bool answered : {true, false}) {
        CallSettings settings = settingsFor("W1AW", 3);
        settings.attempts = 1;
        Station higher{CallControl(settings), wire::hashCallsign(settings.me)};
        Station lower = stationOf("VE2ABC", 4);
        lower.control.call(callsignOf("W1AW"));
        const OnAir from_lower = lower.transmit(0, higher.hash).value_or(OnAir{});
        higher.control.call(callsignOf("VE2ABC"));  // queued, never taken
        higher.control.heard(heardOf(from_lower));
        const std::optional<OnAir> connect = nextFrame(higher, from_lower.end, lower.hash);
        CHECK(connect.has_value());
        if (!connect) continue;
        CHECK(connect->start >= from_lower.end + kDeafAfter + kReplyGuard);
        if (answered) {
            lower.control.heard(heardOf(*connect));
            const OnAir ack = lower.transmit(connect->end, higher.hash).value_or(OnAir{});
            higher.control.heard(heardOf(ack));
            CHECK(higher.control.state() == CallState::Connected);
            continue;
        }
        CHECK(!nextFrame(higher, connect->end, lower.hash));
        CHECK((eventsOf(higher.control) ==
               std::vector{CallEventKind::Calling, CallEventKind::CallFailed}));
    }
}

ULTRA_TEST(aConnectStartedPastTheEnvelopeMissedOurs) {
    // Both keyed at once, so neither heard the other; the lower's retry starts long after the
    // higher's Connect ended - had the lower heard it, it would be answering. The higher must not
    // wait for that answer: its Connect goes again as soon as the lower hears again, and the
    // lower answers it.
    Station higher = stationOf("W1AW", 3);
    Station lower = stationOf("VE2ABC", 4);
    higher.control.call(callsignOf("VE2ABC"));
    const OnAir first = higher.transmit(0, lower.hash).value_or(OnAir{});
    lower.control.call(callsignOf("W1AW"));
    const OnAir retry =
        lower.transmit(first.end + 4 * kMaxAnswerLateness, higher.hash).value_or(OnAir{});
    higher.control.heard(heardOf(retry));
    const std::optional<SampleTime> due = higher.control.nextJobAt();
    CHECK(due.has_value());
    if (!due) return;
    CHECK(*due >= retry.end + kDeafAfter + kReplyGuard && *due <= retry.end + kDeafAfter + 960);
    const OnAir again = higher.transmit(*due, lower.hash).value_or(OnAir{});
    lower.control.heard(heardOf(again));
    CHECK(lower.control.state() == CallState::Answered);
    const OnAir ack = lower.transmit(again.end, higher.hash).value_or(OnAir{});
    higher.control.heard(heardOf(ack));
    CHECK(higher.control.state() == CallState::Connected);
}

}  // namespace ultra::session
