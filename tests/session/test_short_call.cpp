// The short call between CallControls (session.md, A short call): the two signatures, then frames
// 3 and 4 at the codes they named, and every failed step going to the full Connect.

#include <optional>
#include <variant>
#include <vector>

#include "call_harness.hpp"
#include "check.hpp"
#include "link/callsign_item.hpp"
#include "session/call_control.hpp"
#include "session/control_check.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"
#include "wire/ident_vector.hpp"

namespace ultra::session {

using namespace harness;

namespace {

// A calls B and every frame is heard.
ShortExchange runShortCall(Station& a, Station& b) {
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    ShortExchange x = sendShortRequest(a, b);
    b.control.heard(heardOf(x.request));
    x.accept = b.transmit(x.request.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(x.accept));
    return x;
}

// The station's Connected event, if it emitted one.
std::optional<CallEvent> connectedOf(CallControl& control) {
    std::optional<CallEvent> connected;
    while (const std::optional<CallEvent> event = control.takeEvent())
        if (event->kind == CallEventKind::Connected) connected = event;
    return connected;
}

}  // namespace

ULTRA_TEST(aShortCallConnectsInFourFrames) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    const ShortExchange x = runShortCall(a, b);
    // Each signature is one 196-bit spread frame; each reply waits for the other to hear again.
    CHECK(x.call.end - x.call.start == tx::signatureSamples(Band::Wide, wire::SignatureKind::Call));
    CHECK(x.answer.start >= x.call.end + kDeafAfter);
    CHECK(x.request.start >= x.answer.end + kDeafAfter);
    CHECK(x.accept.decoded && std::holds_alternative<wire::ShortConnectAck>(x.accept.frame.body));
    CHECK(x.accept.frame.seq == x.request.frame.seq);
    CHECK(a.control.state() == CallState::Connected && b.control.state() == CallState::Connected);
    CHECK((eventsOf(a.control) == std::vector{CallEventKind::Calling, CallEventKind::Connected}));
    CHECK((eventsOf(b.control) == std::vector{CallEventKind::Connected}));
    CHECK(a.control.peer() == b.hash && b.control.peer() == a.hash);
    // Both start their data at the rung frame 4 named.
    const auto at_a = a.control.takeSetup();
    const auto at_b = b.control.takeSetup();
    CHECK(at_a && at_b && at_a->first_rung == at_b->first_rung);
    CHECK(at_a && at_b && !at_a->callsign_item && !at_b->callsign_item);
    CHECK(at_a && at_b && at_a->payload_bytes == 0 && at_b->payload_bytes == 0);
    CHECK(at_b && !b.control.identifyCaller(at_b->generation, callsignOf("VE2ABC")));
    CHECK(at_a && at_a->first_rung == std::get<wire::ShortConnectAck>(x.accept.frame.body).rung);
}

// The same public CRC opens both blocks. Only the one to this station can name the caller.
ULTRA_TEST(aPublicIdentNamesTheCallerOnlyForItsOwnAddressee) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    const auto x = runShortCall(a, b);
    CHECK(b.control.state() == CallState::Connected && !b.control.peerIdentified());
    const ControlCheck accepts(b.control.acceptance(), b.hash, a.hash, b.control.acceptanceCode(),
                               b.control.keys());
    const auto code = tx::controlCode(tx::kControlModulation, wire::kLongContentBytes);
    const auto other = wire::openControl(wire::ident_vector::kToK1abc);
    const auto right = wire::openControl(wire::ident_vector::kToW1aw);
    CHECK(other && right && other->seq == x.request.frame.seq && right->seq == x.request.frame.seq);
    if (!other || !right) return;
    CHECK(!accepts(wire::ident_vector::kToK1abc, code));
    const SampleTime at = x.accept.end + kDeafAfter;
    b.control.heard(Heard{*other, Band::Wide, at, CallControl::longFrameSamples(Band::Wide)});
    CHECK(!b.control.peerIdentified());
    CHECK(accepts(wire::ident_vector::kToW1aw, code));
    b.control.heard(Heard{*right, Band::Wide, at, CallControl::longFrameSamples(Band::Wide)});
    CHECK(b.control.peerIdentified());
}

// A caller without content keys its Ident first, and only that proves it.
ULTRA_TEST(aShortCallerIdentifiesBeforeItsData) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    const ShortExchange x = runShortCall(a, b);
    CHECK(!b.control.peerIdentified());
    const OnAir ident = a.transmit(x.accept.end, b.hash).value_or(OnAir{});
    CHECK(ident.decoded && std::holds_alternative<wire::Ident>(ident.frame.body));
    CHECK(ident.start >= x.accept.end + kDeafAfter);
    b.control.heard(heardOf(ident));
    CHECK(b.control.peerIdentified());
}

// The callee waits for frame 3 from any caller, at the code it named, and still takes a full
// Connect (the caller's fallback).
ULTRA_TEST(aCalleeWaitsForFrame3AtItsCode) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    CHECK(b.control.takesSignatureCalls());
    a.control.call(callsignOf("W1AW"));
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignature(b.control, call, wire::SignatureKind::Call, b.hash, kFrame3));
    CHECK(b.control.acceptance() == Acceptance::FirstContact);
    CHECK(b.control.acceptanceCode() == kFrame3);
    CHECK(!b.control.takesSignatureCalls());
}

// A call to another station is not answered.
ULTRA_TEST(aCallToAnotherStationIsNotAnswered) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("K1JT"));
    const OnAir call = a.transmit(0, wire::kNoStation).value_or(OnAir{});
    CHECK(!hearSignature(b.control, call, wire::SignatureKind::Call, b.hash, kFrame3));
    CHECK(b.control.state() == CallState::Idle && !b.control.takeJob());
}

ULTRA_TEST(aMissingOrTruncatedSignatureIsNotHeard) {
    Station a = shortStation("VE2ABC", 1);
    const auto station = wire::hashCallsign(callsignOf("W1AW"));
    constexpr auto kCall = wire::SignatureKind::Call;
    CHECK(!signatureOf({}, kCall, station, kFrame3));
    a.control.call(callsignOf("W1AW"));
    OnAir call = a.transmit(0, station).value_or(OnAir{});
    CHECK(signatureOf(call, kCall, station, kFrame3).has_value());
    if (call.air.empty()) return;
    call.air.pop_back();
    CHECK(!signatureOf(call, kCall, station, kFrame3));
}

// An unanswered call goes to the full Connect, once a missed answer could have ended.
ULTRA_TEST(anUnansweredShortCallFallsBackToTheFullConnect) {
    Station a = shortStation("VE2ABC", 1);
    const Station b = shortStation("W1AW", 2);
    a.control.call(callsignOf("W1AW"));
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    const auto window = a.control.answerWindow();
    CHECK(window && window->callee == b.hash && window->from >= call.end);
    const std::optional<OnAir> next = nextFrame(a, call.end, b.hash);
    CHECK(next && next->decoded && std::holds_alternative<wire::Connect>(next->frame.body));
    CHECK(next && window && next->start > window->to);
}

// The callee's sound path is quicker than its settings say: its answer comes before the deaf-after
// this station announced has passed, and counts.
ULTRA_TEST(anAnswerBeforeItsPlaceIsTaken) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignatureAt(b.control, signatureOf(call, wire::SignatureKind::Call, b.hash, kFrame3),
                          kNoReading));
    const OnAir answer = b.transmit(call.end, wire::kNoStation).value_or(OnAir{});
    std::optional<HeardSignature> early =
        signatureOf(answer, wire::SignatureKind::Answer, b.hash, kFrame4);
    CHECK(early && early->start > call.end + 1);
    if (!early) return;
    early->start = call.end + 1;
    CHECK(hearSignatureAt(a.control, early, kNoReading));
    CHECK(!a.control.answerWindow());
    const std::optional<OnAir> next = nextFrame(a, call.end, b.hash);
    CHECK(next && next->decoded && std::holds_alternative<wire::ShortConnect>(next->frame.body));
}

ULTRA_TEST(aRepeatedSignatureKeepsTheDialledSizeForFrameThree) {
    CallSettings settings = settingsFor("VE2ABC", 1);
    settings.short_attempts = 2;
    Station a{CallControl(settings), wire::hashCallsign(settings.me)};
    Station b = shortStation("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    CHECK(a.control.call(callsignOf("W1AW"), 257));
    const OnAir lost = a.transmit(0, b.hash).value_or(OnAir{});
    const auto window = a.control.answerWindow();
    CHECK(window.has_value());
    if (!window) return;
    a.control.advance(window->to + 1);
    CHECK(!a.control.call(callsignOf("W1AW"), 42));
    const ShortExchange retry = sendShortRequest(a, b);
    CHECK(retry.call.air == lost.air);
    const auto* request = std::get_if<wire::ShortConnect>(&retry.request.frame.body);
    CHECK(request && request->payload_bytes == 257 + link::kCallsignItemBytes);
    b.control.heard(heardOf(retry.request));
    const auto answer = b.transmit(retry.request.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(answer));
    const auto caller = a.control.takeSetup();
    const auto answerer = b.control.takeSetup();
    CHECK(caller && request && caller->payload_bytes == request->payload_bytes);
    CHECK(answerer && request && answerer->payload_bytes == request->payload_bytes);
}

// A lost frame 4 sends the caller to the full Connect; the callee takes it as a renewed call.
ULTRA_TEST(aLostFrame4FallsBackToTheFullConnect) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    // Only the prefixed count saturates. The full count must come from the original dial.
    CHECK(a.control.call(callsignOf("W1AW"), 65534));
    const OnAir request = sendShortRequest(a, b).request;
    const auto* brief = std::get_if<wire::ShortConnect>(&request.frame.body);
    CHECK(brief && brief->payload_bytes == 65535);
    CHECK(!a.control.call(callsignOf("K1JT"), 0));
    b.control.heard(heardOf(request));
    const OnAir lost = b.transmit(request.end, a.hash).value_or(OnAir{});  // never heard by A
    const auto old = b.control.takeSetup();
    CHECK(old && old->callsign_item && old->payload_bytes == 65535);
    const std::optional<OnAir> next = nextFrame(a, lost.end, b.hash);
    CHECK(next && std::holds_alternative<wire::Connect>(next->frame.body));
    if (!next) return;
    b.control.heard(heardOf(*next));
    const OnAir ack = b.transmit(next->end, a.hash).value_or(OnAir{});
    CHECK(ack.decoded && std::holds_alternative<wire::ConnectAck>(ack.frame.body));
    a.control.heard(heardOf(ack));
    CHECK(a.control.state() == CallState::Connected && b.control.state() == CallState::Connected);
    // B renewed the call: the caller is identified and both hold the full call's setup.
    CHECK(next->frame.seq != request.frame.seq);
    const auto* full = std::get_if<wire::Connect>(&next->frame.body);
    CHECK(full && full->payload_bytes == 65534);
    CHECK(b.control.peerIdentified());
    std::optional<DataSetup> at_a;
    std::optional<DataSetup> at_b;
    while (const auto s = a.control.takeSetup())
        at_a = s;
    while (const auto s = b.control.takeSetup())
        at_b = s;
    CHECK(at_a && at_b && at_a->first_rung == at_b->first_rung && at_a->seq == at_b->seq);
    CHECK(at_a && at_b && !at_a->callsign_item && !at_b->callsign_item);
    CHECK(at_a && at_b && at_a->payload_bytes == 65534 && at_b->payload_bytes == 65534);
    CHECK(old && !b.control.identifyCaller(old->generation, callsignOf("VE2ABC")));
    CHECK(at_b && !b.control.identifyCaller(at_b->generation, callsignOf("VE2ABC")));
    // A late frame 4 of the short exchange opens nothing, and the full caller keys no Ident.
    a.control.heard(heardOf(lost));
    CHECK(!a.control.takeSetup());
    a.control.dataUnanswered(0);
    CHECK(!a.control.takeJob());
}

// A callee whose frame 3 never comes gives up and takes calls again. Its answer carried no
// callsign: it names itself, to every station, with no peer (it never learned the caller's).
ULTRA_TEST(aCalleeWithoutFrame3GoesBackToIdle) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignature(b.control, call, wire::SignatureKind::Call, b.hash, kFrame3));
    const OnAir answer = b.transmit(call.end, wire::kNoStation).value_or(OnAir{});
    b.control.advance(answer.end + 400 * kReplySlack);
    CHECK(b.control.state() == CallState::Idle && b.control.takesSignatureCalls());
    CHECK(eventsOf(b.control).empty());
    const auto pending = b.control.nextJob();
    CHECK(pending && pending->kind == ControlJob::Ident && pending->to == wire::kEveryStation);
    const OnAir ident =
        b.transmit(answer.end + 400 * kReplySlack, wire::kEveryStation).value_or(OnAir{});
    const auto* body = std::get_if<wire::Ident>(&ident.frame.body);
    CHECK(ident.decoded && body != nullptr && body->station == callsignOf("W1AW") && !body->peer);
    CHECK(ident.frame.to == wire::kEveryStation);
}

// Frame 3 gives the callee the caller's address. Only the caller's Ident gives it the name.
ULTRA_TEST(aClosingIdentKeepsTheAddressEvenWhenTheCallersNameIsLost) {
    for (const bool received : {false, true}) {
        Station a = shortStation("VE2ABC", 1);
        Station b = shortStation("W1AW", 2);
        const ShortExchange x = runShortCall(a, b);
        CHECK(b.control.state() == CallState::Connected && x.accept.decoded);
        const auto caller = a.transmit(x.accept.end, b.hash).value_or(OnAir{});
        CHECK(caller.decoded && std::holds_alternative<wire::Ident>(caller.frame.body));
        if (received) b.control.heard(heardOf(caller));
        CHECK(b.control.peerIdentified() == received);
        b.control.hangUp();
        const auto close = b.transmit(caller.end + kDeafAfter, a.hash).value_or(OnAir{});
        CHECK(close.decoded && std::holds_alternative<wire::Disconnect>(close.frame.body));
        // The harness opens trailing frames with only the public key.
        CHECK(close.idents_behind.size() == 1);
        if (close.idents_behind.size() != 1) continue;
        const auto& frame = close.idents_behind.front();
        CHECK(frame.from == b.hash && frame.to == a.hash && frame.seq == x.request.frame.seq);
        const auto* ident = std::get_if<wire::Ident>(&frame.body);
        CHECK(ident && ident->station == callsignOf("W1AW"));
        if (ident) CHECK(received ? ident->peer == callsignOf("VE2ABC") : !ident->peer);
    }
}

// A lost Ident is keyed again on the first unanswered data turn, once; a heard DATA ACK confirms
// it, and no turn after keys another.
ULTRA_TEST(aLostIdentIsKeyedAgainUntilADataAckConfirmsIt) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    const ShortExchange x = runShortCall(a, b);
    const OnAir lost = a.transmit(x.accept.end, b.hash).value_or(OnAir{});
    CHECK(std::holds_alternative<wire::Ident>(lost.frame.body));
    a.control.dataUnanswered(0);
    a.control.dataUnanswered(0);  // one Ident queued, however many turns go unanswered
    const OnAir again = a.transmit(lost.end, b.hash).value_or(OnAir{});
    CHECK(again.decoded && std::holds_alternative<wire::Ident>(again.frame.body));
    CHECK(!a.control.takeJob());
    b.control.heard(heardOf(again));
    CHECK(b.control.peerIdentified());
    a.control.dataAnswered();
    a.control.dataUnanswered(0);
    CHECK(!a.control.takeJob());
}

// Both ends report one setup at Connected (seq, first rung, frame 4's code), and each job says
// what it keys and at which code before it is taken.
ULTRA_TEST(bothEndsOfAShortCallReportOneSetup) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const std::optional<ControlJobInfo> first = a.control.nextJob();
    CHECK(first && first->kind == ControlJob::CallSignature && !first->code);
    a.control.takeEvent();  // Calling
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignature(b.control, call, wire::SignatureKind::Call, b.hash, kFrame3));
    const OnAir answer = b.transmit(call.end, wire::kNoStation).value_or(OnAir{});
    a.control.advance(answer.start);
    CHECK(hearSignature(a.control, answer, wire::SignatureKind::Answer, b.hash, kFrame4));
    const std::optional<ControlJobInfo> request_job = a.control.nextJob();
    CHECK(request_job && request_job->kind == ControlJob::ShortConnect);
    CHECK(request_job && request_job->code == kFrame3);
    const OnAir request = a.transmit(answer.end, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(request));
    const OnAir accept = b.transmit(request.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(accept));
    const std::optional<CallEvent> at_a = connectedOf(a.control);
    const std::optional<CallEvent> at_b = connectedOf(b.control);
    CHECK(at_a && at_b);
    if (!at_a || !at_b) return;
    CHECK(at_a->seq == request.frame.seq && at_b->seq == at_a->seq);
    CHECK(at_a->first_rung == at_b->first_rung);
    CHECK(at_a->short_code == kFrame4 && at_b->short_code == kFrame4);
    // The callee counts its caller identified once, at the first Ident; a second adds nothing.
    const OnAir ident = a.transmit(accept.end, b.hash).value_or(OnAir{});
    CHECK(b.control.identifications() == 0);
    b.control.heard(heardOf(ident));
    b.control.heard(heardOf(ident));
    CHECK(b.control.identifications() == 1);
}

// A full Connect's setup names no short code.
ULTRA_TEST(aFullConnectReportsNoShortCode) {
    Station a{CallControl(settingsFor("VE2ABC", 1)), wire::hashCallsign(callsignOf("VE2ABC"))};
    Station b = shortStation("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(ack));
    const std::optional<CallEvent> at_a = connectedOf(a.control);
    const std::optional<CallEvent> at_b = connectedOf(b.control);
    CHECK(at_a && at_b && !at_a->short_code && !at_b->short_code);
    CHECK(at_a && at_b && at_a->seq == connect.frame.seq && at_b->seq == at_a->seq);
    CHECK(b.control.identifications() == 1 && a.control.identifications() == 1);
}

// A full Connect carries the callsign: an unanswered data turn keys no Ident.
ULTRA_TEST(aFullConnectCallerKeysNoIdent) {
    Station b = shortStation("W1AW", 2);
    const CallSettings settings = settingsFor("VE2ABC", 1);
    Station full{CallControl(settings), wire::hashCallsign(settings.me)};
    b.control.takeCalls(Answering::Automatic);
    full.control.call(callsignOf("W1AW"));
    const OnAir connect = full.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, full.hash).value_or(OnAir{});
    full.control.heard(heardOf(ack));
    CHECK(full.control.state() == CallState::Connected);
    full.control.dataUnanswered(0);
    CHECK(!full.control.takeJob());
}

}  // namespace ultra::session
