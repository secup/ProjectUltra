#pragma once

// The truth half of the M2 gate (docs/SPEC.md, M2): every frame either station heard, decoded or
// not, its channel SNR and CFO readings against what the air did on its path (sim::Air::truth),
// judged against the estimators' own error laws (docs/design/tools.md, connect_sweep).

#include <optional>
#include <span>

#include "sim/path.hpp"

namespace ultra::sweep {

// One heard frame's readings less the truth of its path.
struct TruthReading {
    double snr_error_db;  // channel_snr_db less the pair's SNR (PEP over noise in 3 kHz)
    double snr_sigma;     // the reading's relative standard deviation at the true SNR (sync's law)
    double cfo_error_hz;  // cfo_hz less the path's carrier offset (the dials')
};

inline constexpr double kTruthSigmas = 4.0;

struct TruthBounds {
    bool fading;    // judge the SNR on the cell's mean, not frame by frame
    double cfo_hz;  // each frame's |CFO error|
};

// AWGN: each frame's SNR reading within 4 standard deviations of its law
// (sync::chirpSnrReadingSigma, 0.14 at -12 dB) and its CFO within 0.3 Hz (sync's bound at -12 dB;
// the Cramer-Rao 0.07 Hz at -14 dB). Fading: each frame's CFO within the multipath phantom
// tau k / 2 plus the Doppler spread plus the noise's 0.3 Hz (docs/design/sync.md); a frame's SNR
// follows its own fade, so the cell's mean linear power ratio must lie within 4 standard errors of
// the truth.
TruthBounds truthBounds(const std::optional<sim::FadingProfile>& fading);

// One AWGN frame's SNR reading inside its bound.
bool snrWithin(const TruthReading& reading);

struct TruthSummary {
    int frames = 0;
    int invalid = 0;  // readings with a non-finite error, or a sigma not finite and positive
    double snr_worst_sigmas = 0.0;  // the largest |reading / truth - 1| in its law's sigmas
    double snr_mean_db = 0.0;       // the mean linear power ratio, in dB
    double snr_mean_se_db = 0.0;    // its standard error, in dB (fading's test)
    double cfo_worst_hz = 0.0;      // the largest |CFO error|
    // Whether the SNR was judged: always on AWGN; on fading only from kMinFadingFrames, since a
    // mean tested against its own estimated spread needs that many (with 3 frames a "4 standard
    // errors" miss is a t with 2 degrees of freedom: 6 %).
    bool snr_judged = false;
    // Every reading valid, at least one, and every judged reading inside its bound. An invalid
    // reading is outside: a NaN must not pass a bound by failing every comparison.
    bool within = false;
};

inline constexpr int kMinFadingFrames = 20;

// A reading that can be judged at all: finite errors, a finite positive sigma.
bool validReading(const TruthReading& reading);

TruthSummary judgeTruth(std::span<const TruthReading> readings, const TruthBounds& bounds);

}  // namespace ultra::sweep
