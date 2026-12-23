#include "rate/decode_odds.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

#include "rate/narrow_curves.hpp"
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
                        .decoded = event.kind == rx::RxEventKind::FrameDecoded,
                        .chirp_snr_db = event.evidence.channel_snr_db,
                        .silent = event.outcome.stop == fec::DecodeStop::NoEnergy,
                        .band = event.evidence.band};
}

double DecodeCurve::at(double x) const {
    return 1.0 / (1.0 + std::exp(-(x - x50) / width));
}

const RateCurves& rateCurves(Band band) {
    static constexpr RateCurves kWide{.robust = kRobustCurves,
                                      .ofdm = kOfdmCarrierCurves,
                                      .carrier_shifts = kCarrierShiftDb,
                                      .chirp_shifts = kChirpShiftDb};
    static constexpr RateCurves kNarrow{.robust = kNarrowRobustCurves,
                                        .ofdm = kNarrowOfdmCarrierCurves,
                                        .carrier_shifts = kNarrowCarrierShiftDb,
                                        .chirp_shifts = kNarrowChirpShiftDb};
    return band == Band::Narrow ? kNarrow : kWide;
}

std::optional<RobustCurves> robustCurves(Band band, RungCode rung) {
    for (const RobustCurves& curves : rateCurves(band).robust) {
        if (curves.rung == rung) return curves;
    }
    return std::nullopt;
}

std::optional<DecodeCurve> carrierCurve(Band band, RungCode rung) {
    if (const std::optional<RobustCurves> robust = robustCurves(band, rung))
        return robust->carrier_snr_db;
    for (const OfdmCarrierCurve& curve : rateCurves(band).ofdm) {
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

std::optional<double> carrierShiftDb(Band band, CarrierScale source, CarrierScale target) {
    for (const CarrierShift& shift : rateCurves(band).carrier_shifts) {
        if (shift.source == source && shift.target == target) return shift.db;
    }
    return std::nullopt;
}

std::optional<double> chirpShiftDb(Band band, CarrierScale target) {
    for (const ChirpShift& shift : rateCurves(band).chirp_shifts) {
        if (shift.target == target) return shift.db;
    }
    return std::nullopt;
}

namespace {

// Where the frame lies on the target's carrier curve, dB; none: it says nothing there. A rung of
// its own robust modulation reads its bit information, as its odds do, at the point of the carrier
// curve with the same odds. A pair of scales with a carrier shift reads the carrier SNR (-inf, no
// payload symbol heard: nothing). Any other reads the frame's chirp, the one every robust frame is
// found by and the connect pick reads (spread's carrier SNR saturates with the channel's; S6
// checked spread's chirps against every rung held out). Any robust frame's chirp is that one
// measurement (DQPSK's and spread's agree to 0.0001 dB on paired frames); only spread's is asked
// for, the robust controller climbing no higher than rung 4. An OFDM member has no chirp.
std::optional<double> onTargetDb(const FrameReading& frame, RungCode target) {
    if (frame.silent) return std::nullopt;  // its burst's chirp says nothing of it
    const std::optional<CarrierScale> source = carrierScale(frame.rung);
    const std::optional<CarrierScale> aim = carrierScale(target);
    if (!source || !aim) return std::nullopt;
    const std::optional<RobustCurves> robust = robustCurves(frame.band, target);
    if (robust && source == aim) {
        const double widths =
            (frame.bit_information - robust->information.x50) / robust->information.width;
        return robust->carrier_snr_db.x50 + widths * robust->carrier_snr_db.width;
    }
    if (const std::optional<double> shift = carrierShiftDb(frame.band, *source, *aim))
        return std::isfinite(frame.carrier_snr_db) ? std::optional(frame.carrier_snr_db + *shift)
                                                   : std::nullopt;
    const std::optional<double> chirp = chirpShiftDb(frame.band, *aim);
    if (source->ofdm != kNoRung || !chirp || !std::isfinite(frame.chirp_snr_db))
        return std::nullopt;
    return frame.chirp_snr_db + *chirp;
}

double powerSumDb(double a_db, double b_db) {
    return 10.0 * std::log10(std::pow(10.0, a_db / 10.0) + std::pow(10.0, b_db / 10.0));
}

}  // namespace

double decodeOdds(const FrameReading& frame, RungCode target) {
    const std::optional<DecodeCurve> curve = carrierCurve(frame.band, target);
    const std::optional<double> at = onTargetDb(frame, target);
    return curve && at ? curve->at(*at) : 0.0;
}

double joinedOdds(const FrameReading& a, const FrameReading& b, RungCode target) {
    const double either = 1.0 - (1.0 - decodeOdds(a, target)) * (1.0 - decodeOdds(b, target));
    const std::optional<DecodeCurve> curve = carrierCurve(a.band, target);
    const std::optional<double> at_a = onTargetDb(a, target);
    const std::optional<double> at_b = onTargetDb(b, target);
    if (!curve || !at_a || !at_b) return either;
    return std::max(either, curve->at(powerSumDb(*at_a, *at_b)));
}

}  // namespace ultra::rate
