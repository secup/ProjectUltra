// A call's first data rung (docs/design/session.md, The connect pick): what the answerer names in
// its ConnectAck, or in its ShortConnectAck on frame 3's reading. Long and short calls pick alike.

#include <cstdint>
#include <limits>
#include <optional>

#include "base/rung.hpp"
#include "link/turns.hpp"
#include "rate/connect_pick.hpp"
#include "rate/ladder_rate.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

namespace {

struct Request {
    double snr_db;
    std::uint8_t offered;
    std::uint16_t bytes;
    link::PeerTiming sender;
};

// Charge the reference for all its turns. A challenger must fit one burst and beat that
// price outright, and only at a rung where a member is as likely read as lost: the reading that
// names it can be several dB high.
RungCode sizedPick(const CallSettings& settings, RungCode reference, const Request& request) {
    if (!settings.delivery_cost || request.bytes == 0 ||
        request.bytes == std::numeric_limits<std::uint16_t>::max())
        return reference;
    const auto odds = rate::connectOdds(request.snr_db, reference);
    if (!odds) return reference;
    const auto cost = [&](RungCode rung, double success) {
        const auto sends = rate::connectSends(request.snr_db, rung);
        return settings.delivery_cost(
            rung, request.bytes, request.sender,
            {.loss = 1.0 - success, .resends = sends ? sends->after_failure : 1.0});
    };
    RungCode best = reference;
    double shortest = cost(reference, *odds).samples;
    for (const Rung& rung : kRungs) {
        if (rung.code == reference || !maskHolds(request.offered, rung.code)) continue;
        const auto success = rate::connectOdds(request.snr_db, rung.code);
        if (!success || *success < 1.0 - *success) continue;
        const link::DeliveryCost candidate = cost(rung.code, *success);
        if (candidate.rounds == 1 && candidate.samples < shortest) {
            best = rung.code;
            shortest = candidate.samples;
        }
    }
    return best;
}

}  // namespace

// The call's data rung (session.md, The connect pick), always one the caller receives (its
// request's `offered` mask): the caller's `forced` rung, else this station's, else rate's pick on
// the request's reading (its chirp's channel SNR), the first of them offered; else the most
// robust rung offered.
RungCode CallControl::connectRung(const Heard& heard, std::uint8_t offered, RungCode forced,
                                  std::uint16_t payload_bytes) const {
    const auto held = [offered](RungCode rung) { return maskHolds(offered, rung); };
    if (held(forced)) return forced;
    if (settings_.data_rung != kNoRung && held(settings_.data_rung)) return settings_.data_rung;
    if (settings_.data_rung == kNoRung && settings_.full_rate) {
        const std::optional<RungCode> pick = rate::connectPick(
            heard.channel_snr_db, rate::ladderOf([&](RungCode rung) {
                return held(rung) ? settings_.full_rate(rung, peer_deaf_after_) : 0.0;
            }));
        if (pick && held(*pick))
            return sizedPick(
                settings_, *pick,
                {.snr_db = heard.channel_snr_db,
                 .offered = offered,
                 .bytes = payload_bytes,
                 .sender = {.my_deaf_after = peer_deaf_after_, .peer_deaf_after = announced_}});
    }
    return mostRobustHeld(offered).value_or(kFirstDataRung);  // onConnect checked one is held
}

}  // namespace ultra::session
