// A call kept open (docs/design/link.md, Turn hand-over): the words on the air and the setup each
// turn publishes at both ends.

#include <cstdint>
#include <optional>
#include <variant>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "session/turn_keeper.hpp"
#include "wire/control_frame.hpp"

namespace ultra::session {

using namespace harness;

namespace {

constexpr RungCode kAsked{3};

link::GrantTiming timingOf(Band /*band*/, RungCode /*rung*/, SampleTime granter,
                           SampleTime grantee) {
    return {.granter_deaf_after = granter,
            .grantee_deaf_after = grantee,
            .burst = 600'000,
            .answer = 80'000,
            .grant = CallControl::longFrameSamples(Band::Wide)};
}

Station turnStation(const char* callsign, std::uint64_t seed) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.grant_timing = timingOf;
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

// VE2ABC called W1AW and keeps the call open; its first batch is acknowledged.
struct OpenCall {
    Station a = turnStation("VE2ABC", 1);
    Station b = turnStation("W1AW", 2);
    SampleTime now = 0;

    OpenCall() {
        b.control.takeCalls(Answering::Automatic);
        a.control.call(callsignOf("W1AW"), 100, 1, true);
        pass(a, b);
        pass(b, a);
        CHECK(a.control.state() == CallState::Connected && a.control.keepsOpen());
        CHECK(a.control.takeSetup() && b.control.takeSetup());
        a.control.turns().batchDone();
    }

    // The next key-down of `from`, heard by `to`.
    OnAir pass(Station& from, Station& to, bool heard = true) {
        const OnAir air = from.transmit(now, to.hash).value_or(OnAir{});
        CHECK(air.decoded);
        now = air.end;
        if (heard) to.control.heard(heardOf(air));
        return air;
    }
};

TurnState stateOf(Station& station) {
    return station.control.turns().state();
}

}  // namespace

ULTRA_TEST(aGrantSwapsTheRolesUnderOneTurn) {
    OpenCall call;
    call.a.control.queueWord(wire::TurnWord::Grant, kAsked);
    const OnAir grant = call.pass(call.a, call.b);
    CHECK(std::holds_alternative<wire::TurnOver>(grant.frame.body));
    CHECK(stateOf(call.a) == TurnState::Granting && stateOf(call.b) == TurnState::Granted);
    const auto listens = call.a.control.takeSetup();
    CHECK(!call.b.control.takeSetup());  // the engine has yet to say what it carries
    call.b.control.takeTurn();
    const auto sends = call.b.control.takeSetup();
    CHECK(listens && sends);
    if (!listens || !sends) return;
    CHECK(listens->role == DataRole::Receiver && sends->role == DataRole::Sender);
    CHECK(listens->turn == 1 && sends->turn == 1);
    CHECK(listens->first_rung == kAsked && sends->first_rung == kAsked);
    CHECK(sends->peer == call.a.hash && sends->peer_frame_start == grant.start);
    CHECK(sends->peer_free_at > grant.end + kDeafAfter);
    CHECK(listens->dataKey(call.b.hash, call.a.hash) == sends->dataKey(call.b.hash, call.a.hash));
    CHECK(listens->ackKey(call.a.hash, call.b.hash) == sends->ackKey(call.a.hash, call.b.hash));
    CHECK(listens->generation == call.a.control.setupGeneration());
}

ULTRA_TEST(anEmptyGivesTheTurnBack) {
    OpenCall call;
    call.a.control.queueWord(wire::TurnWord::Grant, kAsked);
    call.pass(call.a, call.b);
    CHECK(call.a.control.takeSetup());
    call.b.control.queueWord(wire::TurnWord::Empty, RungCode{5});
    call.pass(call.b, call.a);
    CHECK(stateOf(call.a) == TurnState::Holding && stateOf(call.b) == TurnState::Waiting);
    const auto listens = call.b.control.takeSetup();
    call.a.control.takeTurn();
    const auto sends = call.a.control.takeSetup();
    CHECK(listens && sends);
    if (!listens || !sends) return;
    CHECK(listens->role == DataRole::Receiver && listens->turn == 2 && sends->turn == 2);
    CHECK(sends->role == DataRole::Sender && sends->first_rung == RungCode{5});
    CHECK(listens->dataKey(call.a.hash, call.b.hash) == sends->dataKey(call.a.hash, call.b.hash));
}

ULTRA_TEST(aLostGrantIsRepeatedInTheSameTurn) {
    OpenCall call;
    call.a.control.queueWord(wire::TurnWord::Grant, kAsked);
    call.pass(call.a, call.b, false);
    const auto first = call.a.control.takeSetup();
    const SampleTime fence = call.a.control.turns().fence().value_or(0);
    CHECK(fence > call.now && !call.a.control.turns().mayGrant(fence - 1));
    call.now = fence;
    call.a.control.queueWord(wire::TurnWord::Grant, RungCode{1});
    call.pass(call.a, call.b);
    const auto second = call.a.control.takeSetup();
    CHECK(first && second && second->turn == 1 && second->first_rung == RungCode{1});
    CHECK(first && second && second->generation != first->generation);
    CHECK(stateOf(call.b) == TurnState::Granted && call.b.control.turns().attempt() == 2);
}

// The holder's Disconnect waits out the span it gave away. The station just granted may answer with
// its own; once its burst went out it starts nothing, and names itself alone.
ULTRA_TEST(aHangUpRespectsTheGrantedSpan) {
    for (const bool reported : {true, false}) {
        OpenCall call;
        call.a.control.queueWord(wire::TurnWord::Grant, kAsked);
        const auto job = call.a.control.takeJob();
        CHECK(job.has_value());
        const SampleTime end = call.now + 300'000;
        const SampleTime fence = link::grantFence(end, timingOf(Band::Wide, kAsked, 4800, 4800));
        if (reported) call.a.control.sent({.frame_end = end, .hears_again = end + kDeafAfter});
        call.a.control.hangUp();
        if (!reported) call.a.control.sent({.frame_end = end, .hears_again = end + kDeafAfter});
        const auto next = call.a.control.nextJob();
        CHECK(next && next->kind == ControlJob::Disconnect);
        CHECK(call.a.control.nextJobAt().value_or(0) >= fence);
    }
    for (const bool begun : {false, true}) {
        OpenCall call;
        call.a.control.queueWord(wire::TurnWord::Grant, kAsked);
        call.pass(call.a, call.b);
        if (begun) call.b.control.turns().burstTaken();
        call.b.control.hangUp();
        const auto next = call.b.control.nextJob();
        if (begun)
            CHECK(!next || next->kind == ControlJob::Ident);
        else
            CHECK(next && next->kind == ControlJob::Disconnect);
    }
}

// The answer to a Grant that missed its place never went out: the peer grants again, and a redial
// waits until its attempts have run out.
ULTRA_TEST(aSkippedDisconnectHoldsTheRedial) {
    OpenCall call;
    call.a.control.queueWord(wire::TurnWord::Grant, kAsked);
    call.pass(call.a, call.b);
    const SampleTime by = call.b.control.turns().replyBy();
    call.b.control.hangUp();
    const auto job = call.b.control.takeJob();
    CHECK(job && job->start_by == by);
    CHECK(call.b.control.call(callsignOf("K1ABC")));
    const SampleTime missed = by + 1;
    call.b.control.sent({.frame_end = missed,
                         .hears_again = missed,
                         .whole = false,
                         .planned_end = missed + 300'000,
                         .skipped = true});
    const auto next = call.b.control.nextJob();
    CHECK(next && next->kind == ControlJob::Connect);
    const SampleTime fence = link::grantFence(0, timingOf(Band::Wide, kAsked, 4800, 4800));
    CHECK(call.b.control.nextJobAt().value_or(0) >= missed + TurnKeeper::kMaxAttempts * fence);
}

// B's Disconnect is held, and a call to another station begins and is cancelled behind it, before
// or after the held one turns out not to be needed, or missed its place. B names itself to the call
// it was in, not to the one it never made.
ULTRA_TEST(aCancelledRedialLeavesTheClosingIdentItsCall) {
    enum class Order : std::uint8_t { CancelFirst, DropFirst, Skipped };
    for (const Order order : {Order::CancelFirst, Order::DropFirst, Order::Skipped}) {
        OpenCall call;
        CallControl& b = call.b.control;
        call.a.control.queueWord(wire::TurnWord::Grant, kAsked);
        const OnAir grant = call.pass(call.a, call.b);
        b.keyedWithoutCallsign(call.now);
        b.hangUp({.ending = CallClose::Ending::Receiving});
        if (order == Order::Skipped) CHECK(b.takeJob());
        CHECK(b.call(callsignOf("K1ABC")));
        if (order == Order::CancelFirst) b.hangUp();
        if (order == Order::Skipped)
            b.sent(
                {.frame_end = call.now, .hears_again = call.now, .whole = false, .skipped = true});
        else
            b.dropDisconnect(true);
        if (order != Order::CancelFirst) b.hangUp();
        const OnAir named = call.pass(call.b, call.a, false);
        const auto* ident = std::get_if<wire::Ident>(&named.frame.body);
        CHECK(ident && ident->peer == callsignOf("VE2ABC"));
        CHECK(named.frame.to == call.a.hash && named.frame.seq == grant.frame.seq);
        CHECK(named.idents_behind.empty() && !b.nextJobAt());
    }
}

// The full exchange proves both callsigns, which a turn either way needs.
ULTRA_TEST(aCallKeptOpenNamesBothStations) {
    CallSettings settings = settingsFor("VE2ABC", 1);
    settings.short_attempts = 1;
    const auto first_job = [&](std::size_t bytes, bool keep_open) {
        CallControl control(settings);
        control.call(callsignOf("W1AW"), bytes, 1, keep_open);
        const auto job = control.nextJob();
        CHECK(job.has_value());
        return job ? job->kind : ControlJob::Ident;
    };
    CHECK(first_job(0, true) == ControlJob::Connect);
    CHECK(first_job(0, false) == ControlJob::CallSignature);
    CHECK(first_job(100, true) == ControlJob::Connect);
    CHECK(first_job(100, false) == ControlJob::CallSignature);
}

}  // namespace ultra::session
