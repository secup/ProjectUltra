// The long call's first data rung (docs/design/session.md, The connect pick): what the answerer
// names in its ConnectAck.

#include <cstdint>
#include <optional>
#include <variant>

#include "base/rung.hpp"
#include "rate/connect_pick.hpp"
#include "rate/ladder_rate.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

// The long call's data rung (session.md, The connect pick), always one the caller receives (its
// Connect's `offered` mask): the caller's forced rung, else this station's, else rate's pick on
// the Connect's reading, the first of them offered; else the most robust rung offered.
RungCode CallControl::connectRung(const Heard& heard, std::uint8_t offered) const {
    const auto held = [offered](RungCode rung) { return maskHolds(offered, rung); };
    if (const RungCode forced = std::get<wire::Connect>(heard.frame.body).forced_rung; held(forced))
        return forced;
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
