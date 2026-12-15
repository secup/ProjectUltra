#pragma once

// 16-FSK, the robust waveform's bottom rung: one of 16 orthogonal tones per 1024-sample symbol,
// a constant envelope at the transmitter's peak (docs/design/phy.md).

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "phy/robust.hpp"
#include "phy/soft_bits.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

inline constexpr int kFsk16Tones = 16;
inline constexpr int kFsk16BitsPerSymbol = 4;
inline constexpr int kFsk16FirstBin = 10;
inline constexpr int kFsk16SpacingBins = 3;

// Tone i sits on bin 10 + 3i of the symbol's FFT: 468.75 + 140.625 i Hz.
double fsk16ToneHz(int tone);

// Appends one symbol of tone `tone` (0..15). Every tone completes whole cycles in a symbol, so the
// phase is continuous from any symbol to the next.
void fsk16AppendTone(int tone, double amplitude, std::vector<float>& audio);

// Appends one symbol per 4 coded bits (one bit per element, MSB first, Gray-mapped onto the tone
// index).
void fsk16Modulate(std::span<const std::uint8_t> bits, double amplitude, std::vector<float>& audio);

class Fsk16Demodulator {
   public:
    Fsk16Demodulator();

    // Soft bits, 4 per symbol on `grid` (positive: 0), read from the frame's analytic signal
    // after mixing by -cfo_hz. llrs.size() must be 4 * grid.count.
    FrameQuality demodulate(std::span<const dsp::Complex> analytic, const SymbolGrid& grid,
                            double cfo_hz, std::span<float> llrs);

    // The last frame's tone metrics, one group of 16 per symbol: what its soft bits came from.
    const SoftSymbols& symbols() const { return symbols_; }

   private:
    // Every tone's energy and the frame's noise per bin, from the FFT of each symbol.
    double measure(std::span<const dsp::Complex> analytic, const SymbolGrid& grid, double cfo_hz);

    dsp::Fft fft_;
    std::vector<dsp::Complex> work_;
    std::vector<double> energies_;  // kFsk16Tones per symbol
    SoftSymbols symbols_;
};

// 16-FSK's entry in the robust-modem table (fsk16_modem.cpp).
RobustModem fsk16Modem();

}  // namespace ultra::phy
