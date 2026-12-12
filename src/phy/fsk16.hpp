#pragma once

// 16-FSK, the robust waveform's bottom rung: one of 16 orthogonal tones per 1024-sample symbol,
// continuous phase, a constant envelope at the transmitter's peak (docs/design/phy.md).

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

inline constexpr std::size_t kRobustSymbolSamples = 1024;
inline constexpr int kFsk16Tones = 16;
inline constexpr int kFsk16FirstBin = 10;
inline constexpr int kFsk16SpacingBins = 3;

// Tone i's frequency: bin 10 + 3i of the symbol's FFT.
double fsk16ToneHz(int tone);

class Fsk16Modulator {
   public:
    explicit Fsk16Modulator(double amplitude);

    // Appends one symbol per 4 coded bits (one bit per element, MSB first, Gray onto the tone).
    void modulate(std::span<const std::uint8_t> bits, std::vector<float>& audio);

   private:
    double amplitude_;
    double phase_ = 0.0;  // continuous across symbols
};

class Fsk16Demodulator {
   public:
    Fsk16Demodulator();

    // Soft bits (4 per symbol, positive = 0) for the symbols on `grid`, read from the frame's
    // analytic signal after mixing by -cfo_hz.
    FrameQuality demodulate(std::span<const dsp::Complex> analytic, const SymbolGrid& grid,
                            double cfo_hz, std::span<float> llrs);

   private:
    dsp::Fft fft_;
    std::vector<dsp::Complex> work_;
    std::vector<double> energies_;  // tone energies, symbol by symbol
};

}  // namespace ultra::phy
