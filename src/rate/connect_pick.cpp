#include "rate/connect_pick.hpp"

#include <cmath>

#include "rate/decode_odds.hpp"
#include "rate/frame_sends.hpp"

namespace ultra::rate {

namespace {

constexpr double kTwoCopiesDb = 3.010299956639812;  // 10 lg 2: two copies joined

}  // namespace

std::optional<double> connectOdds(Band band, double connect_chirp_snr_db, RungCode rung) {
    if (!std::isfinite(connect_chirp_snr_db)) return std::nullopt;
    const std::optional<CarrierScale> scale = carrierScale(rung);
    const std::optional<DecodeCurve> curve = carrierCurve(band, rung);
    if (!scale || !curve) return std::nullopt;
    const std::optional<double> shift = chirpShiftDb(band, *scale);
    if (!shift) return std::nullopt;
    return curve->at(connect_chirp_snr_db + *shift);
}

std::optional<RungCode> connectPick(Band band, double connect_chirp_snr_db,
                                    const LadderRate& full_rate) {
    if (!std::isfinite(connect_chirp_snr_db)) return std::nullopt;
    RungCode best = kRungs.front().code;
    double best_goodput = 0.0;
    for (const Rung& rung : kRungs) {
        const std::optional<double> odds = connectOdds(band, connect_chirp_snr_db, rung.code);
        if (!odds) continue;
        // Two copies joined read twice the power.
        const std::optional<double> joined =
            connectOdds(band, connect_chirp_snr_db + kTwoCopiesDb, rung.code);
        const double goodput = full_rate[ladderIndex(rung.code)] /
                               frameSends(1.0 - *odds, 1.0 - joined.value_or(*odds)).mean;
        if (goodput > best_goodput) {
            best = rung.code;
            best_goodput = goodput;
        }
    }
    return best;
}

}  // namespace ultra::rate
