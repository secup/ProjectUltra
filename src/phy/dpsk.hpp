#pragma once

// Eight-carrier differential PSK, DBPSK or DQPSK: the robust waveform above 16-FSK and the
// Connect's modulation. 1024-sample symbols, carriers on every sixth FFT bin; a frame's first
// symbol is the phase reference (docs/design/phy.md).

#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "dsp/fft.hpp"
#include "phy/robust.hpp"
#include "phy/soft_bits.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

inline constexpr std::size_t kDpskCarriers = 8;
inline constexpr std::size_t kDpskFirstBin = 11;
inline constexpr std::size_t kDpskSpacingBins = 6;

// Carrier c sits on bin 11 + 6c of the symbol's FFT: 515.625 + 281.25 c Hz.
double dpskCarrierHz(std::size_t carrier);

// Coded bits one data symbol carries: every carrier's.
std::size_t dpskBitsPerSymbol(Modulation modulation);

// Appends the reference symbol, then one symbol per dpskBitsPerSymbol coded bits (one bit per
// element; each carrier's bits MSB first, carriers in frequency order). modulation: Dbpsk or
// Dqpsk; amplitude: each carrier's.
void dpskModulate(Modulation modulation, std::span<const std::uint8_t> bits, double amplitude,
                  std::vector<float>& audio);

// The matched read of `symbols` symbols of a real frame (its reference first): each carrier's bin
// of each symbol's FFT, symbol by symbol, carriers in frequency order (cells.size() symbols x
// kDpskCarriers). Linear in the audio: a carrier of amplitude A reads A N / 2 (N = 1024).
void dpskMatchedRead(std::span<const float> audio, std::size_t symbols,
                     std::span<dsp::Complex> cells);

class DpskDemodulator {
   public:
    explicit DpskDemodulator(Modulation modulation);

    // Soft bits (positive: 0) for the data symbols on `grid`, whose first symbol is the
    // reference: llrs.size() must be dpskBitsPerSymbol * (grid.count - 1). The frame is read
    // after mixing by -cfo_hz, then by the residual CFO its own symbols show as `residual` says.
    FrameQuality demodulate(std::span<const dsp::Complex> analytic, const SymbolGrid& grid,
                            double cfo_hz, std::span<float> llrs,
                            ResidualCfo residual = ResidualCfo::Significant);

    // The last frame's step metrics, one group per carrier step: what its soft bits came from.
    const SoftSymbols& symbols() const { return symbols_; }

   private:
    // Every carrier's bin in every symbol, and the frame's noise per bin.
    void measure(std::span<const dsp::Complex> analytic, const SymbolGrid& grid, double cfo_hz);
    struct ResidualReading {
        double hz = 0.0;           // the phasor's angle as a CFO (0: no symbols to read)
        bool significant = false;  // out of noise's reach (Rayleigh, then 3 standard errors)
    };
    ResidualReading residualCfo(const SymbolGrid& grid) const;

    Modulation modulation_;
    dsp::Fft fft_;
    std::vector<dsp::Complex> work_;
    std::vector<std::complex<double>> bins_;  // kDpskCarriers per symbol; 0 where unmeasured
    double noise_ = 0.0;
    SoftSymbols symbols_;
};

// DBPSK's or DQPSK's entry in the robust-modem table (dpsk_modem.cpp).
RobustModem dpskModem(Modulation modulation);

}  // namespace ultra::phy
