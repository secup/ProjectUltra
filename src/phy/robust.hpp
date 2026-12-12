#pragma once

// The robust waveform's two modems behind one interface: a frame's size in whole symbols, and the
// demodulator of any robust modulation (docs/design/phy.md).

#include <cstddef>
#include <span>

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

// One demodulator per robust modulation, built once and reused frame after frame.
class RobustDemodulator {
   public:
    // The frame's soft bits (llrs.size() = its air bits) at the grid whose first symbol is
    // `first`; the grid's count is the frame's robustSymbols.
    FrameQuality demodulate(Modulation modulation, std::span<const dsp::Complex> analytic,
                            double first, double cfo_hz, std::span<float> llrs);

   private:
    Fsk16Demodulator fsk16_;
    DpskDemodulator dbpsk_{Modulation::Dbpsk};
    DpskDemodulator dqpsk_{Modulation::Dqpsk};
};

}  // namespace ultra::phy
