#pragma once

// Where a frame's symbols sit in the received analytic signal, and what a demodulator reports
// about the frame.

#include <cstddef>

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

// A frame's own measurement, before decoding.
struct FrameQuality {
    double noise_per_bin;    // sigma^2, from the noise bins
    double signal_per_bin;   // mean signal energy on a used bin (W or E_c)
    double residual_cfo_hz;  // what the demodulator removed beyond the CFO it was given
};

}  // namespace ultra::phy
