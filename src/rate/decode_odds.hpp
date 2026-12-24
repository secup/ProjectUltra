#pragma once

// The chance a frame read at one rung would have decoded at another (docs/design/rate.md,
// Prediction). Each pair of rungs reads it on a curve of its own, in one of the frame's readings:
// its bit information within a robust modulation, its carrier SNR across modulations, or the chirp
// it was found by. Between OFDM rungs the OFDM controller reads its members' per-carrier
// information instead (OfdmReducer).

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

// A robust rung's decode curves on its own frames, the four channels pooled under a uniform prior
// (each channel's frames weighted alike), so the odds are calibrated over the channels rather than
// safe on the worst (an overrated rung costs a failed try, then the controller's wait; an
// underrated one is never tried).
struct RobustCurves {
    RungCode rung;
    DecodeCurve information;     // in the frame's bit information
    DecodeCurve carrier_snr_db;  // in its carrier SNR
};

// A rung's decode curve in one reading.
struct RungCurve {
    RungCode rung;
    DecodeCurve curve;
};

// The decodes at `target` against a reading of the same transmission at `source`: the reading's own
// error is in the width, so it is wider than the target's own curve.
struct CarriedCurve {
    RungCode source;
    RungCode target;
    DecodeCurve curve;
};

// Wideband's, 60 frames a point on AWGN and ITU Good, Moderate and Poor through a station's
// receiver (docs/design/rate.md, The curves; tools/robust_fer/rate_curves.py fits them).
inline constexpr std::array<RobustCurves, 3> kRobustCurves = {{
    {{1}, {0.243, 0.024}, {1.58, 0.67}},  // spread R3/14
    {{2}, {0.435, 0.029}, {4.88, 0.69}},  // spread R3/7
    {{3}, {0.340, 0.016}, {2.45, 0.39}},  // DQPSK R1/4
}};
inline constexpr std::array<RungCurve, 10> kOfdmCarrierCurves = {{
    {RungCode{4}, {-1.61, 1.45}},
    {RungCode{5}, {2.15, 1.43}},
    {RungCode{6}, {4.95, 1.52}},
    {RungCode{7}, {6.41, 1.58}},
    {RungCode{8}, {9.07, 1.49}},
    {RungCode{9}, {11.56, 1.50}},
    {RungCode{10}, {12.99, 1.60}},
    {RungCode{11}, {14.80, 1.55}},
    {RungCode{12}, {16.05, 1.60}},
    {RungCode{13}, {17.91, 1.72}},
}};

// In the source's bit information: the spread modem's two rungs.
inline constexpr std::array<CarriedCurve, 2> kInformationCurves = {{
    {RungCode{1}, RungCode{2}, {0.458, 0.056}},
    {RungCode{2}, RungCode{1}, {0.193, 0.064}},
}};

// In the source's carrier SNR: the pairs a controller carries a reading between and the held-out
// check passed. The two robust modulations either way; DQPSK to rung 4, the robust controller's
// neighbour across; every OFDM rung to spread, the OFDM controller's drop. Not OFDM to DQPSK
// (DQPSK's decodes begin inside one LTS pair's resolution) nor spread to OFDM (spread's carrier SNR
// saturates: its frames' chirp is read instead).
inline constexpr std::array<CarriedCurve, 25> kCarrierCurves = {{
    {RungCode{1}, RungCode{3}, {14.41, 1.10}},   {RungCode{2}, RungCode{3}, {14.01, 0.82}},
    {RungCode{3}, RungCode{1}, {-9.98, 1.57}},   {RungCode{3}, RungCode{2}, {-6.36, 0.93}},
    {RungCode{3}, RungCode{4}, {8.14, 1.72}},    {RungCode{4}, RungCode{1}, {-14.15, 3.44}},
    {RungCode{4}, RungCode{2}, {-11.54, 3.05}},  {RungCode{5}, RungCode{1}, {-14.07, 3.40}},
    {RungCode{5}, RungCode{2}, {-11.53, 3.04}},  {RungCode{6}, RungCode{1}, {-14.14, 3.44}},
    {RungCode{6}, RungCode{2}, {-11.57, 3.07}},  {RungCode{7}, RungCode{1}, {-14.31, 3.52}},
    {RungCode{7}, RungCode{2}, {-11.66, 3.13}},  {RungCode{8}, RungCode{1}, {-14.48, 3.61}},
    {RungCode{8}, RungCode{2}, {-11.70, 3.16}},  {RungCode{9}, RungCode{1}, {-14.23, 3.48}},
    {RungCode{9}, RungCode{2}, {-11.66, 3.14}},  {RungCode{10}, RungCode{1}, {-14.30, 3.46}},
    {RungCode{10}, RungCode{2}, {-11.76, 3.12}}, {RungCode{11}, RungCode{1}, {-14.18, 3.39}},
    {RungCode{11}, RungCode{2}, {-11.70, 3.06}}, {RungCode{12}, RungCode{1}, {-14.33, 3.41}},
    {RungCode{12}, RungCode{2}, {-11.89, 3.12}}, {RungCode{13}, RungCode{1}, {-14.62, 3.53}},
    {RungCode{13}, RungCode{2}, {-12.06, 3.19}},
}};

// In the chirp's channel SNR, every robust frame's (rx's channel_snr_db: the chirp's power over the
// floor measured before it): the Connect's at every rung for the connect pick, a spread frame's at
// OFDM's.
inline constexpr std::array<RungCurve, 13> kChirpCurves = {{
    {RungCode{1}, {-15.57, 1.55}},
    {RungCode{2}, {-12.15, 1.39}},
    {RungCode{3}, {-3.25, 1.39}},
    {RungCode{4}, {2.67, 1.91}},
    {RungCode{5}, {6.67, 1.97}},
    {RungCode{6}, {9.55, 2.02}},
    {RungCode{7}, {11.05, 2.16}},
    {RungCode{8}, {13.76, 2.04}},
    {RungCode{9}, {16.20, 2.10}},
    {RungCode{10}, {18.27, 2.25}},
    {RungCode{11}, {20.68, 2.28}},
    {RungCode{12}, {22.50, 2.28}},
    {RungCode{13}, {25.00, 2.40}},
}};

// A band's tables: a frame's symbols, its chirp and its noise per bin differ between the bands, and
// with them every curve. Wideband's are the ones above; 500 Hz's are narrow_curves.hpp's.
struct RateCurves {
    std::span<const RobustCurves> robust;  // the rungs the band carries (base's carries)
    std::span<const RungCurve> ofdm;       // in the member's own carrier SNR
    std::span<const CarriedCurve> information;
    std::span<const CarriedCurve> carrier;
    std::span<const RungCurve> chirp;
};
const RateCurves& rateCurves(Band band);

// The curves of a robust rung; nullopt for one the band has none of.
std::optional<RobustCurves> robustCurves(Band band, RungCode rung);

// A rung's decode curve in its own carrier SNR, robust or OFDM; nullopt for one the band has none
// of.
std::optional<DecodeCurve> carrierCurve(Band band, RungCode rung);

// The curve of `target` in the carrier SNR of a frame at `source`; none for a pair without one.
std::optional<DecodeCurve> carriedCurve(Band band, RungCode source, RungCode target);

// The curve of `target` in a chirp's channel SNR; none for a rung without one.
std::optional<DecodeCurve> chirpCurve(Band band, RungCode target);

// Where a reading puts a transmission at a rung: dB of signal over the rung's 50 % point, and the
// width of the curve it was read on. Nothing heard: no signal, odds 0.
struct Margin {
    double db = -std::numeric_limits<double>::infinity();
    double width_db = 0.0;
    double odds() const;
};

// The margin of a carrier SNR on one of the curves above.
Margin marginOn(const DecodeCurve& curve, double reading_db);

// The chance that two copies joined decode: the sum of their powers, read as surely as the less
// sure of the two, and never less than two tries apart.
double jointOdds(const Margin& a, const Margin& b);

// The chance `frame` would have decoded at `target`; 0 where the pair has no curve or the frame
// lacks the reading.
double decodeOdds(const FrameReading& frame, RungCode target);

// The chance that two copies of one codeword, heard like `a` and `b`, decode at `target` when the
// second is joined with the first (jointOdds); a copy without a reading there adds nothing.
double joinedOdds(const FrameReading& a, const FrameReading& b, RungCode target);

}  // namespace ultra::rate
