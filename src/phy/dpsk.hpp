#pragma once

// Eight-carrier differential PSK, DBPSK or DQPSK: the robust waveform above 16-FSK and the
// Connect's modulation. 1024-sample symbols, carriers on every sixth FFT bin
// (docs/design/phy.md).

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "dsp/fft.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

inline constexpr int kDpskCarriers = 8;
inline constexpr int kDpskFirstBin = 11;
inline constexpr int kDpskSpacingBins = 6;

// Carrier c's frequency: bin 11 + 6c of the symbol's FFT.
double dpskCarrierHz(int carrier);

class DpskModulator {
   public:
    // modulation: Dbpsk or Dqpsk. amplitude: each carrier's.
    DpskModulator(Modulation modulation, double amplitude);

    // Appends the reference symbol, then one symbol per carriers * bitsPerSymbol coded bits.
    void modulate(std::span<const std::uint8_t> bits, std::vector<float>& audio);

   private:
    Modulation modulation_;
    double amplitude_;
};

class DpskDemodulator {
   public:
    explicit DpskDemodulator(Modulation modulation);

    // Soft bits for the data symbols on `grid` (its first symbol is the reference), mixed by
    // -cfo_hz and then by the residual CFO the frame itself shows.
    FrameQuality demodulate(std::span<const dsp::Complex> analytic, const SymbolGrid& grid,
                            double cfo_hz, std::span<float> llrs);

   private:
    Modulation modulation_;
    dsp::Fft fft_;
    std::vector<dsp::Complex> work_;
};

}  // namespace ultra::phy
