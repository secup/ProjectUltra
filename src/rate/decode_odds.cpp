#include "rate/decode_odds.hpp"

#include <cassert>
#include <cmath>
#include <cstddef>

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

std::optional<double> carrierShiftDb(Modulation source, Modulation target) {
    const std::optional<std::size_t> from = phy::robustModemRow(source);
    const std::optional<std::size_t> to = phy::robustModemRow(target);
    if (!from || !to) return std::nullopt;
    return kCarrierShiftDb[*from][*to];
}

double decodeOdds(const FrameReading& frame, RungCode target) {
    // Both rungs robust, in every build: an OFDM reading carried to a robust rung would read its
    // carrier SNR through no shift (Codex on 8563f647), and the other way has no curve.
    if (!robustCurves(frame.rung)) return 0.0;
    const std::optional<RobustCurves> curves = robustCurves(target);
    if (!curves) return 0.0;
    const Rung* source = rungOfCode(frame.rung);
    const Rung* aim = rungOfCode(target);
    assert(source != nullptr && aim != nullptr);  // every robust rung is in the catalog
    if (source == nullptr || aim == nullptr) return 0.0;
    if (source->modulation == aim->modulation) return curves->information.at(frame.bit_information);
    const std::optional<double> shift = carrierShiftDb(source->modulation, aim->modulation);
    // A pair with no shift, or no carrier SNR (no payload symbol heard): no odds.
    if (!shift || !std::isfinite(frame.carrier_snr_db)) return 0.0;
    return curves->carrier_snr_db.at(frame.carrier_snr_db + *shift);
}

}  // namespace ultra::rate
