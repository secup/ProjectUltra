#pragma once

// The fast waveform's receiver (docs/design/phy.md, OFDM: Demodulation, Channel estimate, Soft
// bits): a frame's cells read from the analytic signal, what its LTS pair says, the channel
// estimate and the soft symbols.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"

namespace ultra::phy {

// Where a frame's symbols sit in the analytic span: symbol s (the LTS pair first) starts, CP
// included, at first + s * stride, the stride being symbolSamples at the session's clock ratio;
// the CFO to mix them down by; and how many samples before each symbol's body its FFT window
// opens. The window belongs in the CP the channel leaves free, at its centre:
// backoff = (CP - tau_ext) / 2, and 0 before any delay reading (docs/design/phy.md, the
// window's place).
struct OfdmGridRead {
    double first;
    double stride;
    double cfo_hz;
    double backoff = 0.0;
};

// A frame's received cells, symbol-major (the LTS pair, then the data symbols), one per carrier:
// each symbol's FFT with its window's start removed as a phase ramp, so a cell is the sent one
// times the channel at a common phase for the whole frame. A symbol the span does not hold, or
// whose samples are all zero (heardSymbol), is unheard and its cells are 0.
struct OfdmCells {
    std::size_t carriers = 0;
    std::vector<dsp::Complex> y;
    std::vector<std::uint8_t> heard;  // per symbol

    std::size_t symbols() const { return heard.size(); }
    dsp::Complex at(std::size_t symbol, std::size_t carrier) const {
        return y[symbol * carriers + carrier];
    }
};

// One geometry's FFT and window, built once and reused frame after frame.
class OfdmFrontEnd {
   public:
    explicit OfdmFrontEnd(const OfdmGeometry& geometry);

    // The cells of `symbols` symbols. The CFO's phase is counted from the frame's first sample.
    void read(const OfdmGridRead& grid, std::span<const dsp::Complex> analytic, std::size_t symbols,
              OfdmCells& cells);

   private:
    OfdmGeometry geometry_;
    dsp::Fft fft_;
    std::vector<dsp::Complex> work_;
};

// What the LTS pair says. Its two symbols, a stride apart, carry the same cells: their rotation
// is the residual CFO, their mean the channel at the pair's centre, their difference the noise
// plus the channel's own change over one stride.
struct LtsReading {
    bool heard = false;  // both symbols heard; nothing else is read otherwise
    double residual_hz = 0.0;
    double residual_sigma_hz = 0.0;  // its standard error (delta method)
    bool significant = false;        // Rayleigh, then kResidualSignificance standard errors
    // Per carrier, with the pair de-rotated by the reading: the mean over the LTS cell (the channel
    // at the pair's centre, noise sigma^2 / 2) and |y1 - y0|^2 / 2, whose mean is
    // sigma^2 + (1 - R_t(stride)) |H|^2 (the fit's lost degree of freedom restored).
    std::vector<dsp::Complex> channel;
    std::vector<double> difference;
};

LtsReading readLts(const OfdmCells& cells, std::span<const dsp::Complex> lts, double stride);

}  // namespace ultra::phy
