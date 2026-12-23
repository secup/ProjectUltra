// A call's first data rung (docs/design/session.md, The connect pick): what the answerer names in
// its ConnectAck, or in its ShortConnectAck on frame 3's reading. Long and short calls pick alike.

#include <cstdint>
#include <limits>
#include <optional>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "link/turns.hpp"
#include "rate/connect_pick.hpp"
#include "rate/ladder_rate.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

namespace {

struct Request {
    Band band;
    double snr_db;
    std::uint8_t offered;
    std::uint16_t bytes;
    link::PeerTiming sender;
};

// Charge the reference for all its turns. A challenger must fit one burst and beat that
// price outright. The one-retry model cannot justify switching to a rung where a member
// expects more retries than originals (loss / success > 1).
RungCode sizedPick(const CallSettings& settings, RungCode reference, const Request& request) {
    if (!settings.delivery_cost || request.bytes == 0 ||
        request.bytes == std::numeric_limits<std::uint16_t>::max())
        return reference;
    const auto odds = rate::connectOdds(request.band, request.snr_db, reference);
    if (!odds) return reference;
    const auto cost = [&](RungCode rung, double success) {
        return settings.delivery_cost(request.band, rung, request.bytes, request.sender,
                                      1.0 - success);
    };
    RungCode best = reference;
    double shortest = cost(reference, *odds).samples;
    for (const Rung& rung : kRungs) {
        if (rung.code == reference || !maskHolds(request.offered, rung.code)) continue;
        const auto success = rate::connectOdds(request.band, request.snr_db, rung.code);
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
            band_, heard.channel_snr_db, rate::ladderOf([&](RungCode rung) {
                return held(rung) ? settings_.full_rate(band_, rung, peer_deaf_after_) : 0.0;
            }));
        if (pick && held(*pick))
            return sizedPick(
                settings_, *pick,
                {.band = band_,
                 .snr_db = heard.channel_snr_db,
                 .offered = offered,
                 .bytes = payload_bytes,
                 .sender = {.my_deaf_after = peer_deaf_after_, .peer_deaf_after = announced_}});
    }
    return mostRobustHeld(offered).value_or(kFirstDataRung);  // onConnect checked one is held
}

}  // namespace ultra::session
