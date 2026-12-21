#pragma once

// Eight-carrier DQPSK on rung three. The first symbol provides the phase reference.
// Carriers sit on every sixth FFT bin of a 1024-sample symbol (docs/design/phy.md).

#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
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
inline constexpr std::size_t kDpskBitsPerCarrier = bitsPerSymbol(Modulation::Dqpsk);
inline constexpr std::size_t kDpskBitsPerSymbol = kDpskCarriers * kDpskBitsPerCarrier;

// Append the reference and one symbol per kDpskBitsPerSymbol bits, one bit per element.
// Carriers are in frequency order with MSB first on each. The amplitude is per carrier.
void dpskModulate(std::span<const std::uint8_t> bits, double amplitude, std::vector<float>& audio);

// The matched read of `symbols` symbols of a real frame (its reference first): each carrier's bin
// of each symbol's FFT, symbol by symbol, carriers in frequency order (cells.size() symbols x
// kDpskCarriers). Linear in the audio: a carrier of amplitude A reads A N / 2 (N = 1024).
void dpskMatchedRead(std::span<const float> audio, std::size_t symbols,
                     std::span<dsp::Complex> cells);

class DpskDemodulator {
   public:
    DpskDemodulator();

    // Soft bits (positive: 0) for the data symbols on `grid`, whose first symbol is the
    // reference: llrs.size() must be kDpskBitsPerSymbol * (grid.count - 1). The frame is read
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
        double sigma_hz = std::numeric_limits<double>::infinity();  // hz's standard error
    };
    ResidualReading residualCfo(const SymbolGrid& grid) const;

    dsp::Fft fft_;
    std::vector<dsp::Complex> work_;
    std::vector<std::complex<double>> bins_;  // kDpskCarriers per symbol; 0 where unmeasured
    double noise_ = 0.0;
    SoftSymbols symbols_;
};

// DQPSK's entry in the robust-modem table (dpsk_modem.cpp).
RobustModem dpskModem();

}  // namespace ultra::phy
