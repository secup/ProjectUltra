#pragma once

// The robust waveform's two modems behind one interface: a frame's size in whole symbols, and the
// demodulator of any robust modulation (docs/design/phy.md).

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "dsp/fft.hpp"
#include "phy/dpsk.hpp"
#include "phy/fsk16.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

// Air bits one data symbol carries: 4 (16-FSK), 8 (DBPSK), 16 (DQPSK).
std::size_t robustBitsPerSymbol(Modulation modulation);

// The air bits of a frame sized in whole symbols: the fewest symbols that hold `min_air_bits`,
// times the bits per symbol. A frame is never padded; the code is rate-matched to this length.
std::size_t robustAirBits(Modulation modulation, std::size_t min_air_bits);

// The symbols a frame of `air_bits` puts on the air: its data, and DPSK's reference before it.
std::size_t robustSymbols(Modulation modulation, std::size_t air_bits);

// Appends a frame's symbols at `amplitude`: the first `air_bits` of `air` (fec's codeword,
// MSB-first bytes) in `modulation`. The transmitter's frame before its peak control, and the
// receiver's copy of a decoded frame (its timing).
void robustModulate(Modulation modulation, std::span<const std::uint8_t> air, std::size_t air_bits,
                    double amplitude, std::vector<float>& audio);

// A robust frame to read: its modulation, its first symbol in the analytic span, the CFO to mix
// it down by, whether DPSK also removes the residual its own symbols show (16-FSK has none), and
// the symbol stride in the receiver's samples: the sender's 1024 at the session's clock ratio.
struct RobustRead {
    Modulation modulation;
    double first;
    double cfo_hz;
    ResidualCfo residual = ResidualCfo::Remove;
    double stride = static_cast<double>(kRobustSymbolSamples);
};

// One demodulator per robust modulation, built once and reused frame after frame.
class RobustDemodulator {
   public:
    // The frame's soft bits; llrs.size() is its air bits, so the grid holds its robustSymbols.
    FrameQuality demodulate(const RobustRead& read, std::span<const dsp::Complex> analytic,
                            std::span<float> llrs);

    // The last frame's hypothesis metrics, what its soft bits came from.
    const SoftSymbols& symbols() const { return *symbols_; }

   private:
    const SoftSymbols* symbols_ = nullptr;
    Fsk16Demodulator fsk16_;
    DpskDemodulator dbpsk_{Modulation::Dbpsk};
    DpskDemodulator dqpsk_{Modulation::Dqpsk};
};

}  // namespace ultra::phy
