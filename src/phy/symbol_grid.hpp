#pragma once

// Where a frame's symbols sit in the received analytic signal, and what a demodulator reports
// about the frame.

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

#include "base/units.hpp"
#include "dsp/fft.hpp"

namespace ultra::phy {

// The robust waveforms' symbol (16-FSK and DPSK): 46.875 baud, so their tones and carriers sit on
// the bins of one 1024-point FFT.
inline constexpr std::size_t kRobustSymbolSamples = 1024;

// Symbol k starts at first + k * stride samples into the analytic span: the stride carries the
// sound-card drift (sync's ClockTracker), the first sample the chirp's timing.
struct SymbolGrid {
    double first = 0.0;
    double stride = 1024.0;
    std::size_t count = 0;
};

// A symbol is heard unless every sample of it is exactly zero. Digital silence (a receiver fed
// zeros while its own station is keyed, a recording's padding) is no evidence of anything: an
// unheard symbol gives no soft bits and enters none of the frame's statistics, so a frame cut by
// silence reads as its heard part alone. The one absolute test a receiver makes.
inline bool heardSymbol(std::span<const dsp::Complex> samples) {
    return std::ranges::any_of(samples, [](dsp::Complex x) { return x != dsp::Complex{}; });
}

// How a demodulator treats the residual CFO a frame's own symbols show beyond the CFO it is given
// (DPSK; 16-FSK shows none): removed when it stands out of its noise (Significant), whenever it can
// be read (Remove), or never (Keep).
enum class ResidualCfo : std::uint8_t { Significant, Remove, Keep };

// Two-sided 0.27 %: the significance a residual CFO must reach before it moves the frame off the
// chirp's reading (the convention sync::ClockTracker uses for its drift).
inline constexpr double kResidualSignificance = 3.0;
// The same 0.27 % for the phasor itself, -ln(0.0027): the normal law of its angle holds only for
// a phasor well above its noise.
inline constexpr double kResidualRayleigh = 5.91;

// A rotation read from weighted phasors, each term turned by the rotation whatever was sent and
// weighted by its strength (DPSK's carrier steps raised to their order, OFDM's LTS pair): the one
// residual-CFO reading of both demodulators.
class RotationFit {
   public:
    struct Reading {
        double angle;      // the resultant's, in radians
        double sigma;      // its standard error, in radians
        bool significant;  // out of noise's reach
    };

    void add(std::complex<double> term) {
        sum_ += term;
        weight2_ += std::norm(term);
        double2_ += term * term;
    }

    // No angle when the resultant is 0 (no terms, or a cancelling sum) or not finite.
    // The standard error is the delta method's: the terms' spread across the mean direction,
    // sum |t|^2 sin^2(arg t - angle) = (sum |t|^2 - Re(e^(-2j angle) sum t^2)) / 2, over |sum|
    // (roundoff below 0 clamped: a coherent fit's error is 0). Significant when the phasor stands
    // out of noise's (|sum|^2 / sum |t|^2 is Exp(1) when the angles are random, the Rayleigh test:
    // below it the normal law of the angle does not hold) and the angle stands strictly beyond
    // kResidualSignificance standard errors: a measured 0 is no evidence of a residual, even at an
    // error of 0.
    std::optional<Reading> read() const {
        const double magnitude = std::abs(sum_);
        if (!(magnitude > 0.0) || !std::isfinite(magnitude)) return std::nullopt;
        const double angle = std::arg(sum_);
        const double across =
            0.5 * (weight2_ - std::real(std::polar(1.0, -2.0 * angle) * double2_));
        const double sigma = std::sqrt(std::max(0.0, across)) / magnitude;
        return Reading{.angle = angle,
                       .sigma = sigma,
                       .significant = std::norm(sum_) > kResidualRayleigh * weight2_ &&
                                      std::abs(angle) > kResidualSignificance * sigma};
    }

   private:
    std::complex<double> sum_ = 0.0;
    double weight2_ = 0.0;
    std::complex<double> double2_ = 0.0;
};

// A frame's own measurement, before decoding.
struct FrameQuality {
    double noise_per_bin;         // sigma^2, from the noise bins
    double signal_per_bin;        // mean signal energy on a used bin (W or E_c)
    double residual_cfo_hz;       // what the demodulator removed beyond the CFO it was given
    double residual_estimate_hz;  // what the symbols show, removed or not (0: none, 16-FSK)
    // How far the sender's CFO may lie from the one this read ended at (the given CFO plus
    // residual_cfo_hz), once the frame's CRC has passed: +inf where the symbols measured none.
    double residual_bound_hz;
};

// A frame's signal over its noise per bin, in dB: -inf when it shows no signal (nothing heard, or
// a signal estimate at or below 0: no reading, never 0/0), +inf over exactly zero noise (digital
// silence beneath a heard signal: a noiseless test). The one convention of every receiver's
// carrier_snr_db.
inline double carrierSnrDb(double signal_per_bin, double noise_per_bin) {
    if (!(signal_per_bin > 0.0)) return -std::numeric_limits<double>::infinity();
    if (!(noise_per_bin > 0.0)) return std::numeric_limits<double>::infinity();
    return dbFromPowerRatio(signal_per_bin / noise_per_bin);
}

}  // namespace ultra::phy
