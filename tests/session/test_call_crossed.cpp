// Calls that cross on the air: both stations call each other, and the higher hash waits for the
// lower's answer (call_harness.hpp).

#include <algorithm>
#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "call_harness.hpp"
#include "check.hpp"
#include "link/callsign_item.hpp"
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
        CHECK(higher.control.call(callsignOf("VE2ABC"), 0x1234));
        from_higher = higher.transmit(0, lower.hash).value_or(OnAir{});
        CHECK(lower.control.call(callsignOf("W1AW"), 0x5678));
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
        CHECK(retry->air == c.from_higher.air);  // the higher station keeps its own size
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
    b.control.takeCalls(Answering::Automatic);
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

namespace {

// A full-only W1AW calls independently. If its hash twin answers the signature, the
// caller still seals frame 3 to W1AW, so the twin cannot accept it. W1AW's full Connect
// starts during the wait for frame 2 or frame 4.
OnAir beforeCrossing(Station& higher, const Station& lower, bool frame_three) {
    if (!frame_three) {
        const auto call = higher.transmit(0, lower.hash).value_or(OnAir{});
        CHECK(higher.control.answerWindow() && !higher.control.acceptanceCode());
        return call;
    }
    Station twin = shortStation("N15TJZU", 5);
    CHECK(twin.hash == lower.hash && twin.control.keys().own != lower.control.keys().own);
    twin.control.takeCalls(Answering::Automatic);
    const auto exchange = sendShortRequest(higher, twin);
    const auto* brief = std::get_if<wire::ShortConnect>(&exchange.request.frame.body);
    CHECK(brief && brief->payload_bytes == 0x1234 + link::kCallsignItemBytes);
    CHECK(!higher.control.answerWindow() && higher.control.acceptanceCode() == kFrame4);
    return exchange.request;
}

void crossedShortAttempt(bool frame_three) {
    CallSettings settings = settingsFor("VE2DDD", 3);
    settings.short_attempts = 1;
    settings.attempts = 1;
    Station higher{CallControl(settings), wire::hashCallsign(settings.me)};
    Station lower = stationOf("W1AW", 4);
    CHECK(higher.hash.value > lower.hash.value);
    CHECK(higher.control.call(callsignOf("W1AW"), 0x1234));
    const auto first = beforeCrossing(higher, lower, frame_three);
    CHECK(lower.control.call(settings.me, 0x5678));
    const auto crossing =
        lower.transmit(first.end + kReplySlack / 2, higher.hash).value_or(OnAir{});
    CHECK(crossing.decoded && std::holds_alternative<wire::Connect>(crossing.frame.body));
    CHECK(crossing.start >= higher.ready);
    higher.control.advance(crossing.start);
    CHECK(!higher.control.nextJob() && higher.control.state() == CallState::Calling);
    higher.control.heard(heardOf(crossing));
    CHECK(higher.control.state() == CallState::Calling && !higher.control.takeSetup());
    CHECK(higher.control.acceptance() == Acceptance::FromPeer &&
          higher.control.peer() == lower.hash);
    CHECK(!higher.control.answerWindow() && !higher.control.acceptanceCode());
    CHECK(higher.control.keys().callee == lower.control.keys().own);

    const auto full = nextFrame(higher, crossing.end, lower.hash);
    CHECK(full && full->decoded && full->start >= crossing.end + kDeafAfter + kReplyGuard);
    if (!full) return;
    const auto* request = std::get_if<wire::Connect>(&full->frame.body);
    CHECK(request && request->caller == settings.me && request->payload_bytes == 0x1234);
    CHECK(full->frame.seq == higher.control.callSeq());
    if (frame_three) CHECK(full->frame.seq != first.frame.seq);
    lower.control.heard(heardOf(*full));
    const auto lost = lower.transmit(full->end, higher.hash).value_or(OnAir{});
    CHECK(lost.decoded && std::holds_alternative<wire::ConnectAck>(lost.frame.body));
    CHECK(lost.frame.seq == full->frame.seq);
    CHECK(!nextFrame(higher, lost.end, lower.hash));
    CHECK(higher.control.state() == CallState::Idle && !higher.control.takeSetup());
    CHECK((eventsOf(higher.control) ==
           std::vector{CallEventKind::Calling, CallEventKind::CallFailed}));
}

}  // namespace

ULTRA_TEST(aFullCallCrossingTheSignatureRetiresTheShortAttempt) {
    crossedShortAttempt(false);
}

ULTRA_TEST(aFullCallCrossingFrameThreeRetiresTheShortAnswer) {
    crossedShortAttempt(true);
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

namespace {

// A first Connect nobody heard, then decisions until its retry is due (bounded). The time reached.
SampleTime untilRetryDue(Station& caller, wire::StationHash to) {
    const OnAir lost = caller.transmit(0, to).value_or(OnAir{});
    SampleTime t = lost.end;
    while (!caller.control.nextJobAt() && t < lost.end + 400 * kReplySlack) {
        caller.control.advance(t);
        t += kReplySlack / 4;
    }
    return t;
}

// The higher's Connect keyed (taken, unreported) when the lower's earlier one is decoded; the
// receiver's decisions run on through it. Then the report, and the lower's answer if `answered`.
void crossedWhileOursIsOnTheAir(bool retry, int attempts, bool answered) {
    CallSettings settings = settingsFor("W1AW", 3);
    settings.attempts = retry ? attempts + 1 : attempts;
    Station higher{CallControl(settings), wire::hashCallsign(settings.me)};
    Station lower = stationOf("VE2ABC", 4);
    higher.control.call(callsignOf("VE2ABC"));
    const SampleTime t = retry ? untilRetryDue(higher, lower.hash) : 0;
    lower.control.call(callsignOf("W1AW"));
    const OnAir from_lower = lower.transmit(t, higher.hash).value_or(OnAir{});
    const std::optional<tx::TxJob> ours = higher.control.takeJob();
    CHECK(ours.has_value());
    if (!ours) return;
    const OnAir on_air =
        airOf(*ours, from_lower.end + 7200,
              wire::callPairKey(higher.hash, lower.hash, higher.control.keys().callee));
    higher.control.heard(heardOf(from_lower));
    for (SampleTime d = from_lower.end; d <= on_air.end; d += kReplySlack / 4) {
        higher.control.advance(d);
        CHECK(higher.control.state() == CallState::Calling && !higher.control.nextJobAt());
    }
    higher.control.sent(Sent{on_air.end, on_air.end + kDeafAfter});
    CHECK(!higher.control.nextJobAt());
    lower.control.heard(heardOf(on_air));
    CHECK(lower.control.state() == CallState::Answered);
    const OnAir ack = lower.transmit(on_air.end + kDeafAfter, higher.hash).value_or(OnAir{});
    if (!answered) {  // no time-out before our own reply window has passed
        higher.control.advance(on_air.end + kDeafAfter + kReplyGuard + kReplySlack);
        CHECK(higher.control.state() == CallState::Calling);
        return;
    }
    higher.control.advance(ack.start);
    CHECK(!higher.control.nextJobAt());
    higher.control.heard(heardOf(ack));
    const std::vector<CallEventKind> events = eventsOf(higher.control);
    CHECK(std::count(events.begin(), events.end(), CallEventKind::Connected) == 1);
    CHECK(std::count(events.begin(), events.end(), CallEventKind::CallFailed) == 0);
}

}  // namespace

ULTRA_TEST(aConnectOnTheAirIsNotSentAgainWhenTheCrossedOneIsHeard) {
    // The lower hears ours and answers: while ours is on the air the call neither times out nor
    // queues another Connect - first call or a retry, on the last attempt or not - and the answer
    // connects it once. Unanswered, it times out only after ours.
    for (const bool retry : {false, true})
        for (const int attempts : {1, 2, 6})
            for (const bool answered : {true, false})
                crossedWhileOursIsOnTheAir(retry, attempts, answered);
}

ULTRA_TEST(theMissedCallShortcutKeepsTheAttemptLimit) {
    // One attempt, spent: a crossed Connect that missed ours sends no second one, and the call
    // still ends - CallFailed once its wait runs out. With two, exactly one more Connect goes.
    for (const int attempts : {1, 2}) {
        CallSettings settings = settingsFor("W1AW", 3);
        settings.attempts = attempts;
        Station higher{CallControl(settings), wire::hashCallsign(settings.me)};
        Station lower = stationOf("VE2ABC", 4);
        higher.control.call(callsignOf("VE2ABC"));
        const OnAir first = higher.transmit(0, lower.hash).value_or(OnAir{});
        lower.control.call(callsignOf("W1AW"));
        const OnAir late =
            lower.transmit(first.end + 4 * kMaxAnswerLateness, higher.hash).value_or(OnAir{});
        higher.control.heard(heardOf(late));
        const std::optional<OnAir> again = nextFrame(higher, late.start, lower.hash);
        CHECK(again.has_value() == (attempts == 2));
        if (attempts == 2) continue;
        CHECK((eventsOf(higher.control) ==
               std::vector{CallEventKind::Calling, CallEventKind::CallFailed}));
    }
}

ULTRA_TEST(aRetryNeverKeysInsideTheHangOfAnAnswerItFailedToDecode) {
    // The caller's receiver found the answer but could not decode it. Its decisions reach the
    // deadline at the answer's end (one pending chirp), or partway through it (a second chirp
    // found inside the answer, pending: progress jumps). Either way the answerer is deaf for a
    // deaf-after the caller never heard - up to the wire's 2550 ms - and the retry, in every
    // slot, must not key before it hears again.
    for (const SampleTime jump : {SampleTime{-1}, SampleTime{96000}}) {
        for (std::uint64_t seed = 1; seed <= 8; ++seed) {
            Station caller = stationOf("VE2ABC", seed);
            Station answerer = stationOf("W1AW", seed + 100);
            answerer.control.takeCalls(Answering::Automatic);
            caller.control.call(callsignOf("W1AW"));
            const OnAir connect = caller.transmit(0, answerer.hash).value_or(OnAir{});
            answerer.control.heard(heardOf(connect));
            const std::optional<OnAir> answer = answerer.transmit(connect.end, caller.hash);
            CHECK(answer.has_value());
            if (!answer) continue;
            const OnAir& ack = *answer;
            const SampleTime decided = jump < 0 ? ack.end : ack.start + jump;
            caller.control.advance(ack.start);  // undecoded: held at the answer's start
            const std::optional<OnAir> retry = nextFrame(caller, decided, answerer.hash);
            CHECK(retry.has_value());
            if (!retry) continue;
            CHECK(retry->start >= ack.end + SampleTime{2550} * 48 + kReplyGuard);
        }
    }
}

ULTRA_TEST(retrySlotsStayAWholeExchangeApart) {
    // Two callers that timed out together, on different slots, must not overlap: the later
    // retry's chirp starts after the earlier one's Connect, its sender's recovery and the guard.
    // Each seed's unanswered caller times out at the same moment; its retry starts at one of the
    // slots' times, and the two slots' times must be that far apart.
    std::vector<SampleTime> starts;
    SampleTime connect_samples = 0;
    for (std::uint64_t seed = 1; seed <= 16; ++seed) {
        Station caller = stationOf("VE2ABC", seed);
        caller.control.call(callsignOf("W1AW"));
        const OnAir first =
            caller.transmit(0, wire::hashCallsign(callsignOf("W1AW"))).value_or(OnAir{});
        connect_samples = first.end - first.start;
        const std::optional<OnAir> retry =
            nextFrame(caller, first.end, wire::hashCallsign(callsignOf("W1AW")));
        CHECK(retry.has_value());
        if (retry) starts.push_back(retry->start);
    }
    std::sort(starts.begin(), starts.end());
    starts.erase(std::unique(starts.begin(), starts.end()), starts.end());
    CHECK(starts.size() == 2);  // both slots drawn
    if (starts.size() != 2) return;
    CHECK(starts[1] - starts[0] >= connect_samples + kDeafAfter + kReplyGuard);
}

}  // namespace ultra::session
