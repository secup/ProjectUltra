// A call's first data rung (docs/design/session.md, The connect pick): what the answerer names in
// its ConnectAck, or in its ShortConnectAck on frame 3's reading. Long and short calls pick alike.

#include <cstdint>
#include <optional>

#include "base/rung.hpp"
#include "rate/connect_pick.hpp"
#include "rate/ladder_rate.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

// The call's data rung (session.md, The connect pick), always one the caller receives (its
// request's `offered` mask): the caller's `forced` rung, else this station's, else rate's pick on
// the request's reading (its chirp's channel SNR), the first of them offered; else the most
// robust rung offered.
RungCode CallControl::connectRung(const Heard& heard, std::uint8_t offered, RungCode forced) const {
    const auto held = [offered](RungCode rung) { return maskHolds(offered, rung); };
    if (held(forced)) return forced;
    if (settings_.data_rung != kNoRung && held(settings_.data_rung)) return settings_.data_rung;
    if (settings_.data_rung == kNoRung && settings_.full_rate) {
        const std::optional<RungCode> pick = rate::connectPick(
            heard.channel_snr_db, rate::ladderOf([&](RungCode rung) {
                return held(rung) ? settings_.full_rate(rung, peer_deaf_after_) : 0.0;
            }));
        if (pick && held(*pick)) return *pick;
    }
    return mostRobustHeld(offered).value_or(kFirstDataRung);  // onConnect checked one is held
}

}  // namespace ultra::session
