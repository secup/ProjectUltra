#include "rate/connect_pick.hpp"

#include <cmath>

#include "rate/decode_odds.hpp"

namespace ultra::rate {

std::optional<double> connectOdds(double connect_chirp_snr_db, RungCode rung) {
    if (!std::isfinite(connect_chirp_snr_db)) return std::nullopt;
    const std::optional<CarrierScale> scale = carrierScale(rung);
    const std::optional<DecodeCurve> curve = carrierCurve(rung);
    if (!scale || !curve) return std::nullopt;
    const std::optional<double> shift = chirpShiftDb(*scale);
    if (!shift) return std::nullopt;
    return curve->at(connect_chirp_snr_db + *shift);
}

std::optional<RungCode> connectPick(double connect_chirp_snr_db, const LadderRate& full_rate) {
    if (!std::isfinite(connect_chirp_snr_db)) return std::nullopt;
    RungCode best = kRungs.front().code;
    double best_goodput = 0.0;
    for (const Rung& rung : kRungs) {
        const std::optional<double> odds = connectOdds(connect_chirp_snr_db, rung.code);
        if (!odds) continue;
        const double goodput = full_rate[ladderIndex(rung.code)] * *odds;
        if (goodput > best_goodput) {
            best = rung.code;
            best_goodput = goodput;
        }
    }
    return best;
}

}  // namespace ultra::rate
