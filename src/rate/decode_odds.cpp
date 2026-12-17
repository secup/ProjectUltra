#include "rate/decode_odds.hpp"

#include <cassert>
#include <cmath>

#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"

namespace ultra::rate {

std::optional<FrameReading> readingOf(const rx::RxEvent& event, RungCode rung) {
    const Rung* marked = rungOfCode(rung);
    assert(marked != nullptr);
    if (marked == nullptr || !rx::sameShape({.modulation = event.modulation, .code = event.code},
                                            rx::robustDataShape(*marked)))
        return std::nullopt;
    return FrameReading{.rung = rung,
                        .bit_information = event.evidence.bit_information,
                        .carrier_snr_db = event.evidence.carrier_snr_db,
                        .decoded = event.kind == rx::RxEventKind::FrameDecoded};
}

double DecodeCurve::at(double x) const {
    return 1.0 / (1.0 + std::exp(-(x - x50) / width));
}

std::optional<RobustCurves> robustCurves(RungCode rung) {
    for (const RobustCurves& curves : kRobustCurves) {
        if (curves.rung == rung) return curves;
    }
    return std::nullopt;
}

std::optional<DecodeCurve> carrierCurve(RungCode rung) {
    if (const std::optional<RobustCurves> robust = robustCurves(rung))
        return robust->carrier_snr_db;
    for (const OfdmCarrierCurve& curve : kOfdmCarrierCurves) {
        if (curve.rung == rung) return curve.carrier_snr_db;
    }
    return std::nullopt;
}

std::optional<CarrierScale> carrierScale(RungCode rung) {
    const Rung* found = rungOfCode(rung);
    if (found == nullptr) return std::nullopt;
    if (found->waveform != Waveform::Ofdm) return CarrierScale{found->modulation};
    return CarrierScale{found->modulation, rung};
}

std::optional<double> carrierShiftDb(CarrierScale source, CarrierScale target) {
    for (const CarrierShift& shift : kCarrierShiftDb) {
        if (shift.source == source && shift.target == target) return shift.db;
    }
    return std::nullopt;
}

std::optional<double> chirpShiftDb(CarrierScale target) {
    for (const ChirpShift& shift : kChirpShiftDb) {
        if (shift.target == target) return shift.db;
    }
    return std::nullopt;
}

double decodeOdds(const FrameReading& frame, RungCode target) {
    const std::optional<CarrierScale> source = carrierScale(frame.rung);
    const std::optional<CarrierScale> aim = carrierScale(target);
    if (!source || !aim) return 0.0;
    // One robust modulation: its bit information reads every rung of it.
    const std::optional<RobustCurves> robust = robustCurves(target);
    if (robust && source == aim) return robust->information.at(frame.bit_information);
    const std::optional<double> shift = carrierShiftDb(*source, *aim);
    const std::optional<DecodeCurve> curve = carrierCurve(target);
    // A pair with no shift, or no carrier SNR (no payload symbol heard): no odds.
    if (!shift || !curve || !std::isfinite(frame.carrier_snr_db)) return 0.0;
    return curve->at(frame.carrier_snr_db + *shift);
}

}  // namespace ultra::rate
