// The callsigns inside a call (docs/design/session.md, Identification): the peer's Ident, and
// this station's own in a long one.

#include <algorithm>
#include <variant>

#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::session {

// The peer's Ident within its exchange: its callsign hashes to its address (wire's parse). An
// accepted Ident is the peer heard, like any of its control frames: the latest frame start the
// engine's link-lost timer reads (engine.md, Activity is not progress).
void CallControl::onIdent(const Heard& heard) {
    const auto& proof = std::get<wire::Ident>(heard.frame.body);
    // The one an ended call still waited for: the air is free from there on.
    holds_.identHeard(proof.station, heard.start, heard.start + heard.samples);
    const bool in_call = state_ == CallState::Answered || state_ == CallState::Connected;
    if (!in_call || heard.frame.from != peer_ || heard.frame.seq != seq_) return;
    if (peer_callsign_ && proof.station != *peer_callsign_) return;
    if (proof.peer && *proof.peer != settings_.me) return;
    // A public name constrains a required callsign item. Only the item releases provisional DATA.
    if (short_ == ShortStep::Accepting && callsign_item_)
        peer_callsign_ = proof.station;
    else
        identify(proof.station);
    last_peer_start_ = std::max(last_peer_start_, heard.start);
    const SampleTime free_at = peerFreeAfter(heard.start + heard.samples);
    if (turns_.holds()) {
        naming_.answered(free_at);  // this station asked, and holds the turn
    } else if (state_ == CallState::Connected && naming_.answers(heard.start)) {
        peer_free_at_ = free_at;
        // The peer waits this long for it; later it would meet what the peer sends next.
        if (queue(ControlJob::Ident, {ident()}, free_at))
            jobs_.back().job.start_by = free_at + settings_.reply_slack;
    }
}

bool CallControl::nameDue(SampleTime next, SampleTime room, bool answered) const {
    return state_ == CallState::Connected && naming_.due(next, room, answered);
}

void CallControl::nameInCall(SampleTime next) {
    // Its start may still slip by the answer envelope: the bound a hang-up before its report keeps.
    const SampleTime end = next + settings_.reply_slack + longFrameSamples(band_);
    const SampleTime over =
        namingAnswerOver(link::replyWindow(end, announced_, settings_.reply_slack).latest);
    if (!queue(ControlJob::Ident, {ident()}, next)) return;
    naming_.ask(over);
    peerBusyUntil(over);
}

// When the callee's Ident, started by `latest`, has ended and it hears again.
SampleTime CallControl::namingAnswerOver(SampleTime latest) const {
    return link::replyNotBefore(latest + longFrameSamples(band_), peer_deaf_after_);
}

}  // namespace ultra::session
