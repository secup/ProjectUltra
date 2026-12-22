// The full Connect after a short call that failed (session.md, A short call): it starts as soon as
// the reply it missed is over, while the callee still listens for it.

#include <optional>
#include <variant>

#include "call_harness.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "tx/signature_tx.hpp"
#include "wire/field_widths.hpp"

namespace ultra::session {

using namespace harness;

namespace {

constexpr SampleTime kLongestDeaf = samplesFromMs(wire::kMaxDeafMs);

Station deafStation(const char* callsign, std::uint64_t seed, SampleTime deaf_after) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = 1;
    settings.deaf_after = deaf_after;
    Station station{CallControl(settings), wire::hashCallsign(settings.me)};
    station.deaf_after = deaf_after;
    return station;
}

struct Failure {
    bool answer_heard;       // and frame 3 lost; else A missed B's answer
    SampleTime answer_late;  // of B's answer
    SampleTime a_deaf;
    SampleTime b_deaf;
};

// A's full Connect starts once B hears again and, keyed as late as the protocol allows, while B
// still listens. Left without it, B identifies only when it could have ended.
void connectReachesTheCallee(const Failure& failure) {
    Station a = deafStation("VE2ABC", 1, failure.a_deaf);
    Station b = deafStation("W1AW", 2, failure.b_deaf);
    b.control.takeCalls(true);
    CHECK(a.control.call(callsignOf("W1AW")));
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignature(b.control, call, wire::SignatureKind::Call, b.hash, kFrame3));
    const SampleTime due = link::replyNotBefore(call.end, failure.a_deaf);
    const OnAir answer = b.transmit(due + failure.answer_late, wire::kNoStation).value_or(OnAir{});
    a.control.advance(answer.start);
    if (failure.answer_heard) {
        CHECK(hearSignature(a.control, answer, wire::SignatureKind::Answer, b.hash, kFrame4));
        const OnAir lost = a.transmit(answer.end, b.hash).value_or(OnAir{});
        CHECK(std::holds_alternative<wire::ShortConnect>(lost.frame.body));
    }
    const std::optional<OnAir> next = nextFrame(a, answer.start, b.hash);
    CHECK(next && next->decoded && std::holds_alternative<wire::Connect>(next->frame.body));
    if (!next) return;
    CHECK(next->start >= b.ready);
    const SampleTime latest = next->start + kReplySlack + link::kRoundTrip;
    b.control.advance(latest);
    CHECK(b.control.acceptanceCode() == kFrame3 && !b.control.nextJob());
    giveUp(b, latest);
    CHECK(b.control.state() == CallState::Idle);
    const std::optional<SampleTime> ident = b.control.nextJobAt();
    CHECK(ident && *ident >= latest + (next->end - next->start));
}

}  // namespace

ULTRA_TEST(aFullConnectReachesACalleeStillInTheAttempt) {
    for (const bool answer_heard : {false, true})
        for (const SampleTime answer_late : {SampleTime{0}, kReplySlack})
            for (const SampleTime a_deaf : {SampleTime{0}, kLongestDeaf})
                for (const SampleTime b_deaf : {SampleTime{0}, kLongestDeaf})
                    connectReachesTheCallee({answer_heard, answer_late, a_deaf, b_deaf});
}

// The callee that missed even the full Connect identifies; the Connect's retry waits that out.
ULTRA_TEST(aSecondConnectWaitsOutTheCalleesIdent) {
    Station a = deafStation("VE2ABC", 1, kDeafAfter);
    Station b = deafStation("W1AW", 2, kDeafAfter);
    b.control.takeCalls(true);
    CHECK(a.control.call(callsignOf("W1AW")));
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignature(b.control, call, wire::SignatureKind::Call, b.hash, kFrame3));
    const OnAir answer = b.transmit(call.end, wire::kNoStation).value_or(OnAir{});
    const auto first = nextFrame(a, answer.end, b.hash).value_or(OnAir{});
    giveUp(b, answer.end);
    const OnAir ident = b.transmit(first.start, wire::kEveryStation).value_or(OnAir{});
    CHECK(ident.decoded && std::holds_alternative<wire::Ident>(ident.frame.body));
    const auto second = nextFrame(a, first.end, b.hash).value_or(OnAir{});
    CHECK(second.decoded && second.air == first.air);
    CHECK(second.start >= ident.end + kDeafAfter);
}

}  // namespace ultra::session
