#pragma once

// Where a frame's symbols sit in the received analytic signal, and what a demodulator reports
// about the frame.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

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

// A frame's own measurement, before decoding.
struct FrameQuality {
    double noise_per_bin;         // sigma^2, from the noise bins
    double signal_per_bin;        // mean signal energy on a used bin (W or E_c)
    double residual_cfo_hz;       // what the demodulator removed beyond the CFO it was given
    double residual_estimate_hz;  // what the symbols show, removed or not (0: none, 16-FSK)
};

}  // namespace ultra::phy
