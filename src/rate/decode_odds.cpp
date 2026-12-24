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
                                      .information = kInformationCurves,
                                      .carrier = kCarrierCurves,
                                      .chirp = kChirpCurves};
    static constexpr RateCurves kNarrow{.robust = kNarrowRobustCurves,
                                        .ofdm = kNarrowOfdmCarrierCurves,
                                        .information = kNarrowInformationCurves,
                                        .carrier = kNarrowCarrierCurves,
                                        .chirp = kNarrowChirpCurves};
    return band == Band::Narrow ? kNarrow : kWide;
}

namespace {

std::optional<DecodeCurve> curveOf(std::span<const RungCurve> curves, RungCode rung) {
    for (const RungCurve& entry : curves) {
        if (entry.rung == rung) return entry.curve;
    }
    return std::nullopt;
}

std::optional<DecodeCurve> curveOf(std::span<const CarriedCurve> curves, RungCode source,
                                   RungCode target) {
    for (const CarriedCurve& entry : curves) {
        if (entry.source == source && entry.target == target) return entry.curve;
    }
    return std::nullopt;
}

}  // namespace

std::optional<RobustCurves> robustCurves(Band band, RungCode rung) {
    for (const RobustCurves& curves : rateCurves(band).robust) {
        if (curves.rung == rung) return curves;
    }
    return std::nullopt;
}

std::optional<DecodeCurve> carrierCurve(Band band, RungCode rung) {
    if (const std::optional<RobustCurves> robust = robustCurves(band, rung))
        return robust->carrier_snr_db;
    return curveOf(rateCurves(band).ofdm, rung);
}

std::optional<DecodeCurve> carriedCurve(Band band, RungCode source, RungCode target) {
    return curveOf(rateCurves(band).carrier, source, target);
}

std::optional<DecodeCurve> chirpCurve(Band band, RungCode target) {
    return curveOf(rateCurves(band).chirp, target);
}

double Margin::odds() const {
    return std::isfinite(db) ? 1.0 / (1.0 + std::exp(-db / width_db)) : 0.0;
}

Margin marginOn(const DecodeCurve& curve, double reading_db) {
    return {.db = reading_db - curve.x50, .width_db = curve.width};
}

Margin joined(const Margin& a, const Margin& b) {
    const double power = std::pow(10.0, a.db / 10.0) + std::pow(10.0, b.db / 10.0);
    return {.db = 10.0 * std::log10(power), .width_db = std::max(a.width_db, b.width_db)};
}

namespace {

// The bit information that decides at a robust rung, in dB: the slope between the rung's own two
// curves, which fall from decoded to lost over the same frames.
Margin informationMargin(const RobustCurves& target, const DecodeCurve& curve, double information) {
    const double db_per_bit = target.carrier_snr_db.width / target.information.width;
    return {.db = (information - curve.x50) * db_per_bit, .width_db = curve.width * db_per_bit};
}

// The frame's margin at the target; none: it says nothing there. Its bit information on a rung of
// its own robust modulation, its carrier SNR where the pair has a curve (-inf, no payload symbol
// heard: nothing), else the chirp a robust frame was found by. An OFDM member has no chirp.
std::optional<Margin> marginAt(const FrameReading& frame, RungCode target) {
    if (frame.silent) return std::nullopt;  // its burst's chirp says nothing of it
    if (const std::optional<RobustCurves> robust = robustCurves(frame.band, target)) {
        const std::optional<DecodeCurve> information =
            frame.rung == target ? robust->information
                                 : curveOf(rateCurves(frame.band).information, frame.rung, target);
        if (information) return informationMargin(*robust, *information, frame.bit_information);
    }
    if (const std::optional<DecodeCurve> carrier = carriedCurve(frame.band, frame.rung, target))
        return std::isfinite(frame.carrier_snr_db)
                   ? std::optional(marginOn(*carrier, frame.carrier_snr_db))
                   : std::nullopt;
    const std::optional<DecodeCurve> chirp = chirpCurve(frame.band, target);
    if (!isRobust(frame.rung) || !chirp || !std::isfinite(frame.chirp_snr_db)) return std::nullopt;
    return marginOn(*chirp, frame.chirp_snr_db);
}

}  // namespace

double decodeOdds(const FrameReading& frame, RungCode target) {
    return marginAt(frame, target).value_or(Margin{}).odds();
}

double joinedOdds(const FrameReading& a, const FrameReading& b, RungCode target) {
    const std::optional<Margin> at_a = marginAt(a, target);
    const std::optional<Margin> at_b = marginAt(b, target);
    const double either =
        1.0 - (1.0 - at_a.value_or(Margin{}).odds()) * (1.0 - at_b.value_or(Margin{}).odds());
    if (!at_a || !at_b) return either;
    return std::max(either, joined(*at_a, *at_b).odds());
}

}  // namespace ultra::rate
