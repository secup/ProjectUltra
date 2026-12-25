#pragma once

// This modem's OFDM by its cyclic prefix (docs/design/rx.md, Is the frequency in use): every
// symbol's first samples are its last ones again. Flat OFDM looks like noise to a spectrum; this
// shows it from the middle of a burst too, whatever the level did.

#include <cstddef>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "dsp/fft.hpp"

namespace ultra::rx {

class PrefixSense {
   public:
    // Decides on the last `blocks` blocks, wrong on noise with probability `chance` a decision.
    PrefixSense(Band band, std::size_t blocks, double chance);

    // Baseband samples of unit magnitude (SenseSpectrum::phases).
    void add(std::span<const dsp::Complex> phases);
    void close();  // ends the block
    void reset();

    bool full() const { return closed_ >= blocks_; }
    // The strongest prefix's energy at the last close over what noise reaches with `chance`:
    // above 1 is OFDM.
    double strength() const { return strength_; }

   private:
    double measure();

    std::size_t lag_;     // the transform, in baseband samples
    std::size_t prefix_;  // the cyclic prefix
    std::size_t period_;  // the symbol
    std::size_t blocks_;
    double limit_;
    std::vector<dsp::Complex> past_;  // the last lag_ samples, a ring
    std::size_t at_ = 0;              // samples since the reset
    std::size_t closed_ = 0;
    double strength_ = 0.0;
    // A row a block: the products a transform apart by their place in a symbol, and the
    // correlation at lags 0 to prefix_ - 1.
    std::vector<dsp::Complex> products_;
    std::vector<dsp::Complex> nearby_;
    std::vector<dsp::Complex> products_sum_;  // the rows' sums
    std::vector<dsp::Complex> nearby_sum_;
};

}  // namespace ultra::rx
