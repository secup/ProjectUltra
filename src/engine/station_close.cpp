// A receiver's hang-up (docs/design/link.md, Close): heard only in its ACK turn, the receiver
// answers the call's bursts with Close instead of keying a Disconnect into the sender's retry; its
// Disconnect waits in session, held, and a redial waits behind it.

#include <algorithm>
#include <variant>

#include "engine/data_geometry.hpp"
#include "engine/station_impl.hpp"
#include "link/turn_timing.hpp"
#include "tx/control_tx.hpp"

namespace ultra::engine {

namespace {

// No silence proves the sender stopped: a fade can hide any number of retries (Codex on 144d6ee4),
// and a lost first burst looks like a caller with nothing to send (Codex on d533d010). So a closing
// call never keys its held Disconnect on silence: it ends locally once the peer surely gave up,
// its own link-lost timer (run from our last transmission, at most a burst and its ACK turn after
// the last burst heard) out. A caller with nothing to send ends on that timer too.
constexpr SampleTime kSenderGaveUp = kLinkLostSamples + 2 * kMaxBurstSamples;

}  // namespace

// The operator sees the call end now. The data receiver stays under the call's generation, seq and
// key, and every answer it plans (already planned ones too) is a Close. Silence is judged on
// decided progress only (closingHolds): the input cursor is no proof of it while rx still holds a
// burst open (Codex on f81feaf5: a retry after a fade).
void StationCore::Impl::enterClosing() {
    closing = true;
    closing_seq = calls->callSeq();
    closing_heard = std::max(closing_heard, last_evidence);
    data_rx->closeCall();
    for (AckJob& ack : acks_due)
        ack.word.type = wire::AckType::Close;
    calls->hangUp();
    calls->retimeDisconnect(kHeldJob);
}

// Any DATA event of the call, decoded or not: the sender is keying bursts, each of which gets its
// answer (a marked burst with nothing decoded is answered too).
void StationCore::Impl::noteClosingHeard(SampleTime air) {
    closing_heard = std::max(closing_heard, air);
}

// The closing call is over: its data goes, and the receiver returns to session's acceptance.
void StationCore::Impl::endClosing() {
    closing = false;
    data_rx.reset();
    acks_due.clear();
    data_generation.reset();
    open_turn.reset();
    reapply_acceptance = true;
}

// A control frame from the closing call's peer. Its Disconnect of this very call (its seq, to this
// station) confirms the Close: the held one goes, the closing call ends, and what session queued
// (a redial) waits until the peer hears again after that Disconnect. A Connect to this station
// under a new seq is a new call: the closing one ends, the held Disconnect goes, and session takes
// the Connect as any (Codex on 144d6ee4). Anything else from the peer, of an earlier call or this
// one, is swallowed while it closes.
bool StationCore::Impl::closingHeard(const wire::ControlFrame& frame, SampleTime air_start,
                                     Modulation modulation) {
    if (!closing || frame.from != data_peer || frame.to != me) return false;
    const bool connect = std::holds_alternative<wire::Connect>(frame.body);
    if (connect && frame.seq != closing_seq) {
        calls->dropDisconnect();
        endClosing();
        return false;
    }
    if (!std::holds_alternative<wire::Disconnect>(frame.body) || frame.seq != closing_seq)
        return true;
    // Its air bits as sent: a short frame, coded for the modulation it came on.
    const std::size_t air_bits =
        tx::controlCode(modulation, wire::controlContentBytes(frame.body)).air_bits;
    const SampleTime heard_end = air_start + tx::robustFrameSamples(modulation, air_bits);
    calls->dropDisconnect();
    calls->holdJobsUntil(data_peer,
                         link::replyNotBefore(heard_end, data_rx->timing().peer_deaf_after));
    endClosing();
    return true;
}

// Whether a closing call holds the link-lost check through `decided_through`: true while one is
// closing. Once the peer surely gave up the closing call ends locally: the held Disconnect goes.
bool StationCore::Impl::closingHolds(SampleTime decided_through) {
    if (!closing) return false;
    if (decided_through > std::max(last_evidence, closing_heard) + kSenderGaveUp) {
        calls->dropDisconnect();
        endClosing();
    }
    return true;
}

// Whether work can still go on the air: an answer planned (an ACK or a Close), or a session job. A
// closing call's held Disconnect never keys (closingHolds and closingHeard drop it), but a job
// queued behind it (a redial) does (Codex on 0794985f).
bool StationCore::Impl::jobsLeft() const {
    if (!acks_due.empty()) return true;
    return closing ? calls->jobsBesidesDisconnect() : calls->nextJobAt().has_value();
}

}  // namespace ultra::engine
