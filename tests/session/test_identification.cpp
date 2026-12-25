// What session learns from the frames it hears, besides the exchange itself: whether the peer
// proved its callsign, and where each frame heard ends (call_harness.hpp).

#include <cstdint>
#include <optional>
#include <variant>

#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "wire/control_frame.hpp"

namespace ultra::session {

using namespace harness;

ULTRA_TEST(anEqualAddressFailsBeforeTheFirstJob) {
    for (const bool reverse : {false, true}) {
        const auto target = callsignOf(reverse ? "N15TJZU" : "W1AW");
        for (const int attempts : {0, 1}) {
            auto settings = settingsFor(reverse ? "W1AW" : "N15TJZU", 1);
            settings.short_attempts = attempts;
            CallControl control(settings);
            CHECK(wire::hashCallsign(settings.me) == wire::hashCallsign(target));
            CHECK(!control.call(target, 123));
            const auto refused = control.takeEvent();
            CHECK(refused && refused->kind == CallEventKind::CallFailed &&
                  refused->peer == wire::hashCallsign(target));
            CHECK(control.state() == CallState::Idle && !control.nextJobAt());
            control.advance(samplesFromMs(180'000));
            CHECK(!control.takeEvent() && !control.nextJob() && !control.takeSetup());
            CHECK(control.call(callsignOf("VE2ABC")));
            CHECK(control.state() == CallState::Calling && control.nextJobAt().has_value());
        }
    }
}

// A full exchange identifies both ends: the answerer by the caller's Connect, the caller by the
// answer's ConnectAck (each carries its sender's callsign, which wire checks against its hash). A
// finished call forgets it: the next exchange proves its peer again.
ULTRA_TEST(aFullExchangeIdentifiesEachPeerByItsOwnFrame) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    CHECK(!a.control.peerIdentified() && !b.control.peerIdentified());
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    CHECK(b.control.peerIdentified() && !a.control.peerIdentified());
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(ack));
    CHECK(a.control.peerIdentified());
    a.control.hangUp();
    const OnAir bye = a.transmit(ack.end, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(bye));
    CHECK(!a.control.peerIdentified() && !b.control.peerIdentified());
}

// An accepted Ident is the peer heard: it moves the latest peer frame the link-lost timer reads, as
// any of the peer's control frames does. One of another exchange (a stale seq) moves nothing.
ULTRA_TEST(anIdentHeardFromThePeerIsEvidenceOfIt) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(ack));
    CHECK(b.control.lastPeerStart() == connect.start);
    const wire::ControlFrame ident{connect.frame.seq, a.hash, b.hash,
                                   wire::Ident{callsignOf("VE2ABC"), callsignOf("W1AW")}};
    const SampleTime later = ack.end + 48'000;
    wire::ControlFrame stale = ident;
    stale.seq = static_cast<std::uint16_t>(ident.seq + 1);
    b.control.heard(Heard{stale, Band::Wide, later, 1'000});
    CHECK(b.control.lastPeerStart() == connect.start);
    b.control.heard(Heard{ident, Band::Wide, later, 1'000});
    CHECK(b.control.lastPeerStart() == later);
}

// The peer is free after the frame it was actually heard sending, not a frame assumed from its
// kind: a shorter frame frees it as much sooner.
ULTRA_TEST(thePeerIsFreeAfterTheFrameHeardNotAnAssumedOne) {
    const auto free_after = [](SampleTime samples) {
        Station a = stationOf("VE2ABC", 1);
        Station b = stationOf("W1AW", 2);
        b.control.takeCalls(Answering::Automatic);
        a.control.call(callsignOf("W1AW"));
        Heard connect = heardOf(a.transmit(0, b.hash).value_or(OnAir{}));
        connect.samples = samples;
        b.control.heard(connect);
        return b.control.peerFreeAt();
    };
    CHECK(free_after(353'536) - free_after(107'776) == 353'536 - 107'776);
}

namespace {

struct Call {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    OnAir connect, ack;
};

// A calls B, B answers: both connected, each having keyed one frame carrying its callsign.
Call connected() {
    Call c;
    c.b.control.takeCalls(Answering::Automatic);
    c.a.control.call(callsignOf("W1AW"));
    c.connect = c.a.transmit(0, c.b.hash).value_or(OnAir{});
    c.b.control.heard(heardOf(c.connect));
    c.ack = c.b.transmit(c.connect.end, c.a.hash).value_or(OnAir{});
    c.a.control.heard(heardOf(c.ack));
    return c;
}

bool isIdent(const wire::ControlFrame& frame, const char* station,
             const std::optional<wire::Callsign>& peer) {
    const auto* ident = std::get_if<wire::Ident>(&frame.body);
    return ident != nullptr && ident->station == callsignOf(station) && ident->peer == peer;
}

}  // namespace

// The closer names itself behind its Disconnect on the same key-down, "VE2ABC TO W1AW", readable
// by any station (the public key): it leaves the frequency identified.
ULTRA_TEST(aDisconnectCarriesItsSendersIdent) {
    Call c = connected();
    c.a.control.hangUp();
    const OnAir bye = c.a.transmit(c.ack.end, c.b.hash).value_or(OnAir{});
    CHECK(std::holds_alternative<wire::Disconnect>(bye.frame.body));
    CHECK(bye.idents_behind.size() == 1);
    CHECK(!bye.idents_behind.empty() &&
          isIdent(bye.idents_behind[0], "VE2ABC", callsignOf("W1AW")));
    CHECK(bye.end - bye.start > CallControl::longFrameSamples(Band::Wide));
}

// The station that hears the Disconnect identifies once the closer hears again after its Ident -
// if it keyed since its callsign was last on the air (its DATA ACKs); not if its ConnectAck was
// its last word.
ULTRA_TEST(theStationHearingADisconnectIdentifiesIfItKeyedSince) {
    for (const bool keyed : {false, true}) {
        Call c = connected();
        if (keyed) c.b.control.keyedWithoutCallsign(c.ack.end);
        c.a.control.hangUp();
        const OnAir bye = c.a.transmit(c.ack.end, c.b.hash).value_or(OnAir{});
        c.b.control.heard(heardOf(bye));
        CHECK(c.b.control.state() == CallState::Idle);
        const std::optional<OnAir> ident = c.b.transmit(bye.end, c.a.hash);
        CHECK(ident.has_value() == keyed);
        if (!ident) continue;
        CHECK(isIdent(ident->frame, "W1AW", callsignOf("VE2ABC")));
        // The closer's Ident follows its Disconnect: B waits until A hears again after both.
        CHECK(c.b.control.disconnectKeyDownEnd(Band::Wide, bye.first_end) == bye.end);
        CHECK(ident->start >= bye.end + kDeafAfter);
    }
}

// A caller whose Connects all went unanswered named itself in each: it owes no Ident.
ULTRA_TEST(aFailedFullCallOwesNoIdent) {
    Station a = stationOf("VE2ABC", 1);
    a.control.call(callsignOf("W1AW"));
    std::optional<OnAir> air = nextFrame(a, 0, wire::hashCallsign(callsignOf("W1AW")));
    SampleTime t = 0;
    while (air) {
        CHECK(std::holds_alternative<wire::Connect>(air->frame.body));
        t = air->end;
        air = nextFrame(a, t, wire::hashCallsign(callsignOf("W1AW")));
    }
    CHECK(a.control.state() == CallState::Idle);
    CHECK(!a.control.nextJob().has_value());
}

// Only a whole frame identifies: a Disconnect whose key-down faulted (inside its Ident, say) leaves
// the Ident owed, and it goes once more alone; a closing Ident cut short too is not retried (a
// fault that persists would loop), the station still owing it.
ULTRA_TEST(aDisconnectCutShortKeysItsIdentAgainOnce) {
    Call c = connected();
    c.a.control.hangUp();
    CHECK(c.a.control.takeJob().has_value());  // the Disconnect and its Ident
    const SampleTime cut = c.ack.end + 300'000;
    // The Disconnect was heard. Its peer still waits out the promised Ident before returning
    // its own. The retry must leave room for that entire turn.
    const SampleTime planned = c.b.control.disconnectKeyDownEnd(Band::Wide, cut - 12'000);
    c.a.control.sent(Sent{
        .frame_end = cut, .hears_again = cut + kDeafAfter, .whole = false, .planned_end = planned});
    const auto next = c.a.control.nextJob();
    CHECK(next && next->kind == ControlJob::Ident);
    const auto window = link::replyWindow(planned, kDeafAfter, kReplySlack);
    const SampleTime free =
        link::afterLatestAnswer(window, CallControl::longFrameSamples(Band::Wide), kMaxDeafAfter);
    CHECK(c.a.control.nextJobAt() == free);
    const auto retry = c.a.control.takeJob();
    CHECK(retry && retry->not_before == free);
    c.a.control.sent(Sent{.frame_end = free + 1, .hears_again = free + kDeafAfter, .whole = false});
    CHECK(!c.a.control.nextJob().has_value());
}

// A Connect still on the air can draw an answer after the call ends. The redial may have a
// different peer and may already be queued when the report arrives.
ULTRA_TEST(aRedialLeavesThePreviousConnectItsAnswerTurn) {
    for (const bool early : {false, true}) {
        Station a = stationOf("VE2ABC", 1);
        a.control.call(callsignOf("W1AW"));
        CHECK(a.control.takeJob().has_value());
        const SampleTime end = CallControl::longFrameSamples(Band::Wide);
        const Sent sent{end, end + kDeafAfter};
        if (!early) a.control.sent(sent);
        a.control.hangUp();
        a.control.call(callsignOf("K1ABC"));
        if (early) a.control.sent(sent);
        const auto window = link::replyWindow(end, kDeafAfter, kReplySlack);
        const SampleTime free = link::afterLatestAnswer(window, end, kMaxDeafAfter);
        CHECK(a.control.nextJobAt() == free);
        const auto next = a.control.takeJob();
        CHECK(next && next->not_before == free);
    }
}

// The public Ident must agree with each callsign already known, even at a colliding hash.
ULTRA_TEST(anIdentFromAHashTwinDoesNotRenewTheCall) {
    Call c = connected();
    const auto twin = callsignOf("N15TJZU");
    CHECK(wire::hashCallsign(twin) == c.b.hash);
    wire::ControlFrame frame{c.ack.frame.seq, c.b.hash, c.a.hash,
                             wire::Ident{twin, callsignOf("VE2ABC")}};
    const SampleTime start = c.ack.end + kDeafAfter;
    c.a.control.heard(Heard{frame, Band::Wide, start, CallControl::longFrameSamples(Band::Wide)});
    CHECK(c.a.control.lastPeerStart() == c.ack.start);
    frame.body = wire::Ident{callsignOf("W1AW"), callsignOf("K1ABC")};
    c.a.control.heard(Heard{frame, Band::Wide, start, CallControl::longFrameSamples(Band::Wide)});
    CHECK(c.a.control.lastPeerStart() == c.ack.start);
    frame.body = wire::Ident{callsignOf("W1AW"), callsignOf("VE2ABC")};
    c.a.control.heard(Heard{frame, Band::Wide, start, CallControl::longFrameSamples(Band::Wide)});
    CHECK(c.a.control.lastPeerStart() == start);
}

// A ConnectAck carries the station's callsign: queued while a closing Ident still waits, it
// replaces it (the Ident would push the answer past the caller's reply window).
ULTRA_TEST(aClosingIdentGivesWayToAFrameCarryingTheCallsign) {
    Call c = connected();
    c.b.control.keyedWithoutCallsign(c.ack.end);
    c.a.control.hangUp();
    const OnAir bye = c.a.transmit(c.ack.end, c.b.hash).value_or(OnAir{});
    c.b.control.heard(heardOf(bye));
    CHECK(c.b.control.nextJob().has_value());  // its closing Ident
    // A calls B anew before B's Ident went: B's answer names it.
    c.a.control.call(callsignOf("W1AW"));
    const OnAir again = c.a.transmit(bye.end, c.b.hash).value_or(OnAir{});
    c.b.control.heard(heardOf(again));
    const auto next = c.b.control.nextJob();
    CHECK(next && next->kind == ControlJob::ConnectAck);
}

// A station that hung up and redialled at once has its Connect queued behind its Disconnect: when
// the peer's own Disconnect takes the place of its Disconnect, the Connect still names it, so no
// closing Ident is queued at all.
ULTRA_TEST(aRedialQueuedOwesNoClosingIdent) {
    Call c = connected();
    c.b.control.keyedWithoutCallsign(c.ack.end);
    c.b.control.hangUp();
    c.b.control.call(callsignOf("VE2ABC"));
    c.b.control.dropDisconnect(true);
    const auto next = c.b.control.nextJob();
    CHECK(next && next->kind == ControlJob::Connect);
    CHECK(c.b.control.takeJob().has_value());
    CHECK(!c.b.control.nextJob().has_value());
}

}  // namespace ultra::session
