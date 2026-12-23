#pragma once

// The chance a frame read at one rung would have decoded at another (docs/design/rate.md,
// Prediction). A frame's soft bits carry its channel's information per coded bit, and a code
// decodes where that clears its threshold, the same on every channel; so a frame tells, for each
// rung of its own robust modulation, whether it would have decoded there. Across modulations, and
// across the robust/OFDM boundary (rate.md, The crossing and the connect pick), its carrier SNR
// does, through the two scales' carrier SNRs at one channel SNR, or, for a pair without a carrier
// shift, the chirp it was found by. Between OFDM rungs the OFDM controller reads its members'
// per-carrier information instead (OfdmReducer).

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

#include "base/rung.hpp"
#include "rx/rx_event.hpp"

namespace ultra::rate {

// One frame as rate needs it, from rx's FrameEvidence: the rung it was read at, its soft bits'
// information per coded bit, its carrier SNR (-inf: none), whether it decoded, and its chirp's
// channel SNR (a robust frame's; NaN: none, as an OFDM member has). `silent`: nothing of it was
// heard (rx's NoEnergy), so it counts as a frame and adds no power to a copy joined with it.
struct FrameReading {
    RungCode rung;
    double bit_information;
    double carrier_snr_db;
    bool decoded;
    double chirp_snr_db = std::numeric_limits<double>::quiet_NaN();
    bool silent = false;
    Band band = Band::Wide;  // the band it was heard on: its readings are on that band's scales
};

// The reading of one of rx's frame events under a chirp whose mark names `rung`: only an event read
// as that rung's data shape (a data frame decoded at it, or one every shape refused, which rx
// reports as the named burst's shape). Another shape's event (a control frame, or a frame read at
// another modulation, whose carrier SNR is on another scale) gives nullopt: its measurements are
// not the rung's, and its decode carried nothing at the rung.
std::optional<FrameReading> readingOf(const rx::RxEvent& event, RungCode rung);

// A decode probability that rises through x50 over `width`: 1 / (1 + e^(-(x - x50) / width)).
struct DecodeCurve {
    double x50;
    double width;
    double at(double x) const;
};

// A robust rung's decode curves, measured on the data frame (480 information bits) through a
// station's rx::RobustReceiver and read budget, 90 frames per point on AWGN and ITU Good, Moderate
// and Poor (docs/design/rate.md, The curves; tools/robust_fer/rate_curves.py fits them): in the
// frame's bit information and in its carrier SNR, the four channels pooled under a uniform prior
// (each channel's frames weighted alike), so the odds are calibrated over the channels rather
// than safe on the worst (an overrated rung costs a failed try, then the controller's wait; an
// underrated one is never tried). The carrier curves are S6 amendment 3's fit
// (docs/study/s6_curves, the sets at ec3d84c5), the ones its held-out checks read; spread's
// information curves are separable on those sets' grids and keep the curves study's.
struct RobustCurves {
    RungCode rung;
    DecodeCurve information;
    DecodeCurve carrier_snr_db;
};

inline constexpr std::array<RobustCurves, 3> kRobustCurves = {{
    {{1}, {0.264, 0.024}, {1.71, 0.96}},  // spread R3/14
    {{2}, {0.464, 0.033}, {4.39, 0.93}},  // spread R3/7
    {{3}, {0.334, 0.015}, {2.34, 0.46}},  // DQPSK R1/4
}};

// An OFDM rung's decode curve in its members' carrier SNR (rx's LTS reading), measured as the
// robust curves are on ofdm_fer's frames at the station's held clip and limit (rate.md, The
// crossing and the connect pick): what a robust frame's or the Connect's carrier SNR, carried over,
// reads at the rung.
struct OfdmCarrierCurve {
    RungCode rung;
    DecodeCurve carrier_snr_db;
};

// docs/study/s6_curves: the fit set, 90 frames per point, -10..30 dB by 2, four channels pooled.
inline constexpr std::array<OfdmCarrierCurve, 10> kOfdmCarrierCurves = {{
    {RungCode{4}, {-1.16, 1.34}},
    {RungCode{5}, {3.09, 1.34}},
    {RungCode{6}, {6.19, 1.38}},
    {RungCode{7}, {6.61, 1.56}},
    {RungCode{8}, {9.45, 1.36}},
    {RungCode{9}, {10.95, 1.39}},
    {RungCode{10}, {12.99, 1.47}},
    {RungCode{11}, {14.21, 1.39}},
    {RungCode{12}, {15.93, 1.41}},
    {RungCode{13}, {18.24, 1.48}},
}};

// The scale a rung's carrier SNR is on: a robust modulation's, every rung of it alike; or one
// OFDM rung's own, whose held clip and limit set where its LTS reads against the PEP.
struct CarrierScale {
    Modulation modulation;
    RungCode ofdm = kNoRung;  // the OFDM rung whose scale it is; kNoRung for a robust modulation
    bool operator==(const CarrierScale&) const = default;
};

// The scale of `rung`'s carrier SNR; nullopt for a code the catalog does not hold.
std::optional<CarrierScale> carrierScale(RungCode rung);

// The dB added to the carrier SNR of a frame on one scale to read it on another's: one entry per
// ordered pair of scales a controller carries a reading between and the held-out check passed
// (docs/study/s6_curves/RESULTS.md): the two robust modulations either way; DQPSK to rung 4, the
// robust controller's neighbour across; every OFDM rung to spread, the OFDM controller's drop.
// Never two OFDM rungs (the per-carrier reduction reads those). Out: OFDM to DQPSK (DQPSK's decodes
// begin near -7.6 dB on the OFDM scale, inside one LTS pair's resolution, 1/sqrt(59) or -8.9 dB:
// refused on the floorless meter too, amendments 3 and 4) and spread to rung 4 (spread's carrier
// SNR saturates with the channel's). A pair without an entry reads the frame's chirp instead
// (kChirpShiftDb, decodeOdds): a spread frame reads every OFDM rung through it, as the connect pick
// does; an OFDM member has no chirp, so odds 0 at DQPSK: a drop lands on spread and the robust
// controller climbs. Measured by
// rate_curves.py's shift on paired frames, every frame of a scale pooled (docs/design/rate.md,
// Carrying a reading over): on AWGN the target's carrier SNR over the channel SNR less the
// source's; on each fading channel the target's own reading less the source's on frames of one
// seed, where the target's decodes are uncertain. Each is the mean of the four channels', the
// curves' uniform prior.
struct CarrierShift {
    CarrierScale source;
    CarrierScale target;
    double db;
};

inline constexpr CarrierScale kSpreadScale{Modulation::Spread};
inline constexpr CarrierScale kDqpskScale{Modulation::Dqpsk};
// Only catalogued OFDM codes supply a scale to the shift tables. Check membership
// by value so the constant expression needs no comparison of a pointer with null.
constexpr CarrierScale ofdmScale(std::uint8_t code) {
    const RungCode rung{code};
    if (!ofdmRungIndex(rung)) return {Modulation::Spread, kNoRung};
    return {rungOfCode(rung)->modulation, rung};
}

inline constexpr std::array<CarrierShift, 13> kCarrierShiftDb = {{
    {kSpreadScale, kDqpskScale, -11.64},
    {kDqpskScale, kSpreadScale, 10.40},
    {kDqpskScale, ofdmScale(4), -9.96},
    {ofdmScale(4), kSpreadScale, 16.85},
    {ofdmScale(5), kSpreadScale, 16.86},
    {ofdmScale(6), kSpreadScale, 16.93},
    {ofdmScale(7), kSpreadScale, 16.93},
    {ofdmScale(8), kSpreadScale, 16.89},
    {ofdmScale(9), kSpreadScale, 17.27},
    {ofdmScale(10), kSpreadScale, 17.26},
    {ofdmScale(11), kSpreadScale, 17.40},
    {ofdmScale(12), kSpreadScale, 17.53},
    {ofdmScale(13), kSpreadScale, 17.40},
}};

// The dB added to the Connect's chirp channel SNR (rx's channel_snr_db at the spread control frame:
// the chirp's power over the floor measured before it) to read it on a carrier scale: one entry
// per scale a rung reads, spread's own too. Measured as kCarrierShiftDb is, by rate_curves.py's
// shift with spread's frames read by their chirp (docs/study/s6_curves, the amendment): spread's
// own carrier SNR saturates with the channel's (despread self-noise), the chirp's follows it.
struct ChirpShift {
    CarrierScale target;
    double db;
};

inline constexpr std::array<ChirpShift, 12> kChirpShiftDb = {{
    {kSpreadScale, 15.43},
    {kDqpskScale, 5.80},
    {ofdmScale(4), -4.41},
    {ofdmScale(5), -4.30},
    {ofdmScale(6), -4.30},
    {ofdmScale(7), -5.21},
    {ofdmScale(8), -5.24},
    {ofdmScale(9), -6.12},
    {ofdmScale(10), -6.18},
    {ofdmScale(11), -7.00},
    {ofdmScale(12), -7.06},
    {ofdmScale(13), -7.19},
}};

// A band's tables: a frame's symbols, its chirp and its noise per bin differ between the bands, and
// with them every curve and shift. Wideband's are the ones above; 500 Hz's are narrow_curves.hpp's.
struct RateCurves {
    std::span<const RobustCurves> robust;  // the rungs the band carries (base's carries)
    std::span<const OfdmCarrierCurve> ofdm;
    std::span<const CarrierShift> carrier_shifts;
    std::span<const ChirpShift> chirp_shifts;
};
const RateCurves& rateCurves(Band band);

// The curves of a robust rung; nullopt for one the band has none of.
std::optional<RobustCurves> robustCurves(Band band, RungCode rung);

// A rung's decode curve in carrier SNR, robust or OFDM; nullopt for one the band has none of.
std::optional<DecodeCurve> carrierCurve(Band band, RungCode rung);

// The band's carrier shift from `source` to `target`; none for a pair it does not hold.
std::optional<double> carrierShiftDb(Band band, CarrierScale source, CarrierScale target);

// The band's chirp shift to `target`; none for a scale it does not hold.
std::optional<double> chirpShiftDb(Band band, CarrierScale target);

// The chance `frame` would have decoded at `target`: from its bit information on a robust rung of
// its own modulation, from its carrier SNR through the scales' shift on the target's carrier curve
// otherwise (0 when it has none, never read as 0 dB). A pair with no shift (two OFDM rungs, a code
// outside the catalog) has odds 0.
double decodeOdds(const FrameReading& frame, RungCode target);

// The chance that two copies of one codeword, heard like `a` and `b`, decode at `target` when the
// second is joined with the first: their carrier SNRs' power sum on the target's carrier curve, and
// never less than two tries apart, which is all a pair without such a reading has.
double joinedOdds(const FrameReading& a, const FrameReading& b, RungCode target);

}  // namespace ultra::rate
