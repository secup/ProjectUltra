// A receiver's hang-up (docs/design/link.md, Close): heard only in its ACK turn, the receiver
// answers the call's bursts with Close instead of keying a Disconnect into the sender's retry; its
// Disconnect waits in session, held, and a redial waits behind it.

#include <algorithm>
#include <variant>

#include "engine/data_geometry.hpp"
#include "engine/station_impl.hpp"

namespace ultra::engine {

namespace {

// Silence that ends a closing call. With no DATA of the call ever heard (a caller with nothing to
// send), two of the longest bursts: a sender would have keyed by then. Once DATA was heard, a fade
// can hide any number of retries (Codex on f81feaf5), so the held Disconnect waits until the
// sender surely gave up: its link-lost timer runs from our last answer, at most a burst and its
// ACK turn after the last burst heard.
constexpr SampleTime kNoDataSilence = 2 * kMaxBurstSamples;
constexpr SampleTime kSenderGaveUp = kLinkLostSamples + 2 * kMaxBurstSamples;

}  // namespace

// The operator sees the call end now. The data receiver stays under the call's generation, seq and
// key, and every answer it plans (already planned ones too) is a Close. Silence is judged on
// decided progress only (closingHolds): the input cursor is no proof of it while rx still holds a
// burst open (Codex on f81feaf5: a retry after a fade). A call already that silent (a caller with
// nothing to send) gets its Disconnect at the step's first progress.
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
    data_seen = true;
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

// The sender's Disconnect of this very call (its seq, to this station) confirms the Close: the
// held one goes and the closing call ends; one of an earlier call with the peer is ignored (Codex
// on f81feaf5). Any other control frame from the peer is no session's while it closes.
bool StationCore::Impl::closingHeard(const wire::ControlFrame& frame) {
    if (!closing || frame.from != data_peer) return false;
    if (std::holds_alternative<wire::Disconnect>(frame.body) && frame.seq == closing_seq &&
        frame.to == me) {
        calls->dropDisconnect();
        endClosing();
    }
    return true;
}

// Whether a closing call holds the link-lost check through `decided_through`: true while one is
// closing. Once its silence is out the sender is not keying bursts: the held Disconnect keys, once
// the peer hears again, and the closing call ends.
bool StationCore::Impl::closingHolds(SampleTime decided_through) {
    if (!closing) return false;
    const SampleTime silence = data_seen ? kSenderGaveUp : kNoDataSilence;
    if (decided_through > std::max(last_evidence, closing_heard) + silence) {
        calls->retimeDisconnect(std::max(decided_through, peer_ready));
        endClosing();
    }
    return true;
}

}  // namespace ultra::engine
