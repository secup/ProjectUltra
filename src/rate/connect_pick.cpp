#include "rate/connect_pick.hpp"

#include <cmath>

#include "rate/decode_odds.hpp"

namespace ultra::rate {

std::optional<RungCode> connectPick(double connect_chirp_snr_db, const LadderRate& full_rate) {
    if (!std::isfinite(connect_chirp_snr_db)) return std::nullopt;
    RungCode best = kRungs.front().code;
    double best_goodput = 0.0;
    for (const Rung& rung : kRungs) {
        const std::optional<CarrierScale> scale = carrierScale(rung.code);
        const std::optional<DecodeCurve> curve = carrierCurve(rung.code);
        if (!scale || !curve) continue;
        const std::optional<double> shift = chirpShiftDb(*scale);
        if (!shift) continue;
        const double goodput =
            full_rate[ladderIndex(rung.code)] * curve->at(connect_chirp_snr_db + *shift);
        if (goodput > best_goodput) {
            best = rung.code;
            best_goodput = goodput;
        }
    }
    return best;
}

}  // namespace ultra::rate
