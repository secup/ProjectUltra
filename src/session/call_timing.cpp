// The call's air timing: how long its frames last and when a heard or missed peer hears again
// (link/turn_timing.hpp's rules at the session's frames).

#include <algorithm>

#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "tx/control_tx.hpp"

namespace ultra::session {

SampleTime CallControl::longFrameSamples() const {
    constexpr Modulation kModulation = tx::kControlModulation;
    return tx::robustFrameSamples(settings_.band, kModulation,
                                  tx::controlCode(kModulation, wire::kLongContentBytes).air_bits);
}

SampleTime CallControl::peerFreeAfter(SampleTime heard_end) const {
    return link::replyNotBefore(heard_end, peer_deaf_after_);
}

SampleTime CallControl::missedAnswerOver(SampleTime deadline) const {
    return link::replyNotBefore(deadline + longFrameSamples(), kMaxDeafAfter);
}

SampleTime CallControl::replyLatest(const Sent& sent, SampleTime announced) const {
    const SampleTime deaf_after = std::max(sent.hears_again - sent.frame_end, announced);
    return link::replyWindow(sent.frame_end, deaf_after, settings_.reply_slack).latest;
}

SampleTime CallControl::exchangeSamples() const {
    return 2 * longFrameSamples() + 2 * announced_ + 2 * kReplyGuard + settings_.reply_slack +
           link::kRoundTrip;
}

}  // namespace ultra::session
