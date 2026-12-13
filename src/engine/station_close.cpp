// A receiver's hang-up (docs/design/link.md, Close): heard only in its ACK turn, the receiver
// answers the call's bursts with Close instead of keying a Disconnect into the sender's retry; its
// Disconnect waits in session, held, and a redial waits behind it.

#include <algorithm>
#include <variant>

#include "engine/data_geometry.hpp"
#include "engine/station_impl.hpp"

namespace ultra::engine {

namespace {

// Silence that ends a closing call: two of the longest bursts with no burst of the call heard. A
// sender still retrying keys a burst well within it.
constexpr SampleTime kClosingSilence = 2 * kMaxBurstSamples;

}  // namespace

// The operator sees the call end now. The data receiver stays under the call's generation and
// key, and every answer it plans (already planned ones too) is a Close. A call already silent that
// long (a caller with nothing to send) gets its Disconnect at once: a sender would have keyed.
void StationCore::Impl::enterClosing() {
    closing = true;
    data_rx->closeCall();
    for (AckJob& ack : acks_due)
        ack.word.type = wire::AckType::Close;
    calls->hangUp();
    calls->retimeDisconnect(kHeldJob);
    (void)closingHolds(airOf(step_from));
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

// The sender's Disconnect confirms the Close: the held one goes and the closing call ends. Any
// other control frame of the closing call is no session's (its call is over).
bool StationCore::Impl::closingHeard(const wire::ControlFrame& frame) {
    if (!closing || frame.from != data_peer) return false;
    if (std::holds_alternative<wire::Disconnect>(frame.body)) {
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
    if (decided_through > last_evidence + kClosingSilence) {
        calls->retimeDisconnect(std::max(decided_through, peer_ready));
        endClosing();
    }
    return true;
}

}  // namespace ultra::engine
