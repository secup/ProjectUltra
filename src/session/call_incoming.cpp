// Calls to an idle station: answered at once, not at all, or once the operator accepts
// (docs/design/session.md, The operator accepts).

#include <algorithm>
#include <limits>
#include <optional>
#include <variant>

#include "session/call_control.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::session {

void CallControl::takeCalls(Answering answering) {
    if (answering == answering_) return;
    answering_ = answering;
    endWaiting();
}

void CallControl::acceptCall(const wire::Callsign& caller, std::uint16_t seq, Band band) {
    WaitingCall* waiting = waitingFor(caller);
    if (waiting && waiting->isCall(seq, band) && waiting->verdict == WaitingCall::Verdict::None)
        waiting->verdict = WaitingCall::Verdict::Accepted;
}

void CallControl::refuseCall(const wire::Callsign& caller, std::uint16_t seq, Band band) {
    WaitingCall* waiting = waitingFor(caller);
    if (!waiting || !waiting->isCall(seq, band) ||
        waiting->verdict == WaitingCall::Verdict::Refused)
        return;
    waiting->verdict = WaitingCall::Verdict::Refused;
    emitWaiting(CallEventKind::IncomingGone, *waiting);
}

WaitingCall* CallControl::waitingFor(const wire::Callsign& caller) {
    const auto found = std::ranges::find_if(
        waiting_, [&](const WaitingCall& waiting) { return waiting.call.caller == caller; });
    return found == waiting_.end() ? nullptr : &*found;
}

void CallControl::emitWaiting(CallEventKind kind, const WaitingCall& waiting) {
    CallEvent event{};
    event.kind = kind;
    event.peer = wire::hashCallsign(waiting.call.caller);
    event.seq = waiting.seq;
    event.incoming = waiting.call;
    events_.push_back(event);
}

void CallControl::tellGone(const WaitingCall& waiting) {
    if (waiting.verdict != WaitingCall::Verdict::Refused)  // a refusal was its end, told then
        emitWaiting(CallEventKind::IncomingGone, waiting);
}

bool CallControl::answersCall(const Heard& heard, SampleTime due) {
    // A callee still waiting for a short call's frame 3 takes the full Connect that replaces it.
    if (state_ != CallState::Idle && short_ != ShortStep::Answering) return false;
    // An answer the air's reservations hold would come late: the caller's retry gets it.
    if (answering_ == Answering::Automatic) return airFreeBy(due, true);
    if (answering_ == Answering::Off) return false;
    const auto& request = std::get<wire::Connect>(heard.frame.body);
    WaitingCall* waiting = waitingFor(request.caller);
    if (waiting && heard.start <= waiting->heard_at) return false;  // one chirp, read twice
    if (waiting && !waiting->isCall(heard.frame.seq, heard.band)) {
        // Not that call's retry: the caller dialled anew, and the operator's word was on the last.
        tellGone(*waiting);
        *waiting = WaitingCall{};
    }
    if (waiting && waiting->verdict == WaitingCall::Verdict::Accepted && airFreeBy(due, true)) {
        std::erase_if(waiting_,
                      [&](const WaitingCall& w) { return w.call.caller == request.caller; });
        return true;
    }
    const SampleTime deaf_after = samplesFromMs(request.deaf_after_ms);
    // Behind a short attempt its first retry also waits out the Ident of a callee that answered
    // the signature. That answer was over before this Connect began.
    const SampleTime held = calleeIdentOver(heard.band, heard.start, kMaxDeafAfter, std::nullopt);
    const NextConnect next = nextConnect(heard.band, heard.start + heard.samples, deaf_after, held);
    // One more Connect may be lost on the way before this station takes the caller for gone.
    const NextConnect after =
        nextConnect(heard.band, next.last + longFrameSamples(heard.band), deaf_after, held);
    if (!waiting) waiting = &waiting_.emplace_back();
    waiting->call = {request.caller, heard.band, heard.channel_snr_db, next.first};
    waiting->seq = heard.frame.seq;
    waiting->heard_at = heard.start;
    waiting->until = after.last;
    if (waiting->verdict == WaitingCall::Verdict::None)
        emitWaiting(CallEventKind::IncomingCall, *waiting);
    return false;
}

void CallControl::endWaiting() {
    expireWaiting(std::numeric_limits<SampleTime>::max());
}

void CallControl::expireWaiting(SampleTime through) {
    std::erase_if(waiting_, [&](const WaitingCall& waiting) {
        if (through <= waiting.until) return false;
        tellGone(waiting);
        return true;
    });
}

}  // namespace ultra::session
