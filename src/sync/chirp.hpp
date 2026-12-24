#pragma once

// The dual chirp every robust frame and every burst anchor starts with: an up sweep, a gap, a down
// sweep, a gap, or the two sweeps the other way round. The pair separates the CFO from the timing,
// and its order is one bit the receiver reads wherever it finds the chirp (docs/design/sync.md).

#include <cstdint>
#include <stdexcept>
#include <vector>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "dsp/fir.hpp"
#include "phy/ofdm.hpp"

namespace ultra::sync {

struct ChirpGeometry {
    double low_hz;
    double high_hz;
    double sweep_s;  // each way
    double gap_s;    // after each sweep
    double ramp_s;   // raised-cosine ramp at each end of a sweep
    // The lock's spread about its mean, one standard deviation: the largest measured on any
    // channel, rounded up (docs/design/sync.md, Chirp lock error: ITU Poor, 25.7 samples
    // wideband, 46.6 at 500 Hz).
    double lock_spread_samples;

    constexpr double sweepRateHzPerS() const { return (high_hz - low_hz) / sweep_s; }
};

// Inside every SSB passband the modem is specified for: 1.2 s in all.
inline constexpr ChirpGeometry kWideChirp{.low_hz = 300.0,
                                          .high_hz = 2700.0,
                                          .sweep_s = 0.5,
                                          .gap_s = 0.1,
                                          .ramp_s = 0.01,
                                          .lock_spread_samples = 27.0};
// The centre of a 500 Hz IF filter.
inline constexpr ChirpGeometry kNarrowChirp{.low_hz = 1250.0,
                                            .high_hz = 1750.0,
                                            .sweep_s = 1.0,
                                            .gap_s = 0.1,
                                            .ramp_s = 0.01,
                                            .lock_spread_samples = 47.0};

// A band's chirp: every chirp a call on it sends, control frames and anchors alike. Throws
// std::invalid_argument for a value outside the enum.
constexpr const ChirpGeometry& chirpOf(Band band) {
    switch (band) {
        case Band::Wide:
            return kWideChirp;
        case Band::Narrow:
            return kNarrowChirp;
    }
    throw std::invalid_argument("not a band");
}

// A chirp's length. Full: the band's chirp above, for every frame a receiver may meet cold. Short:
// a quarter of the band's sweep, for a frame whose sender has just heard its peer inside a call
// (sync.md, Short chirps): a quarter of the energy (6 dB) for 0.82 s less per frame, 1.57 s at
// 500 Hz.
enum class ChirpLength : std::uint8_t { Full, Short };

// The wideband band and sweep rate's quarter: found 97-98.5 % from 0 dB on every fading channel
// (sync.md, Short chirps, measured). Its lock spreads 36.6 samples on ITU Poor at -3 dB, the
// largest from -3 dB up, rounded up. Each gap holds the channel SNR's noise reading, one block
// between its two guards (chirp_level.hpp: 3072 samples, 64 ms), so 0.378 s in all.
inline constexpr ChirpGeometry kWideShortChirp{.low_hz = 300.0,
                                               .high_hz = 2700.0,
                                               .sweep_s = 0.125,
                                               .gap_s = 0.064,
                                               .ramp_s = 0.01,
                                               .lock_spread_samples = 37.0};

// The 500 Hz band and sweep's quarter, 0.628 s in all: found 98-100 % from 0 dB on every fading
// channel, its lock's spread largest on ITU Poor, 36.4 samples from -3 dB up.
inline constexpr ChirpGeometry kNarrowShortChirp{.low_hz = 1250.0,
                                                 .high_hz = 1750.0,
                                                 .sweep_s = 0.25,
                                                 .gap_s = 0.064,
                                                 .ramp_s = 0.01,
                                                 .lock_spread_samples = 37.0};

// A band's chirp of `length`. Throws std::invalid_argument for a value that is no band.
constexpr const ChirpGeometry& chirpOf(Band band, ChirpLength length) {
    if (length == ChirpLength::Full) return chirpOf(band);
    switch (band) {
        case Band::Wide:
            return kWideShortChirp;
        case Band::Narrow:
            return kNarrowShortChirp;
    }
    throw std::invalid_argument("not a band");
}

// The dual chirp's sweep order: UpDown on every frame, DownUp a burst's mark (link: the sender's
// rung epoch).
enum class ChirpOrder : std::uint8_t { UpDown, DownUp };

// The CFO range a dual chirp is searched over.
inline constexpr double kMaxChirpCfoHz = 100.0;

// The CFO a dominant-path switch between a chirp's two sweeps fakes (the phantom). A sweep timed
// on a path tau later reads k tau more frequency (up) or k tau less (down), k the sweep rate, and
// the pair's CFO is the mean of its sweeps' readings: k tau / 2. At the design delay, 4.8 Hz
// wideband (2400 Hz in 0.5 s) and 0.5 Hz at 500 Hz (500 Hz in 1 s). It bounds the chirp CFO's
// error from timing alone; on fading the paths' Doppler comes on top (docs/design/sync.md).
constexpr double phantomBoundHz(const ChirpGeometry& geometry) {
    return phy::kDesignDelayS * geometry.sweepRateHzPerS() / 2.0;
}

// A sweep's length, and the distance from the up sweep's start to the down sweep's.
SampleTime sweepSamples(const ChirpGeometry& geometry);
SampleTime sweepSpacingSamples(const ChirpGeometry& geometry);

// One sweep's analytic signal at unit envelope between its ramps: up from low_hz to high_hz, or
// down from high_hz to low_hz.
std::vector<dsp::Complex> chirpSweep(const ChirpGeometry& geometry, bool up);

// [up][gap][down][gap], or [down][gap][up][gap] for DownUp, real, at a constant envelope of
// `amplitude` between the ramps.
std::vector<float> dualChirp(const ChirpGeometry& geometry, double amplitude,
                             ChirpOrder order = ChirpOrder::UpDown);

}  // namespace ultra::sync
