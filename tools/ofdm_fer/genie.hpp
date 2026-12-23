#pragma once

// ofdm_fer --estimate truth: the decoder is handed the channel itself, the ceiling every channel
// estimate is measured against (docs/design/tools.md, ofdm_fer). Two parts make it, neither from
// the frame being decoded:
// - Chain: what every frame meets, the transmitter's linear gain, the filters and the dial's and
//   the grid's phase, a carrier at a time, over noiseless frames of other payloads on a path of
//   gain 1. What those frames hold beside it is the transmitter's distortion, which is noise to
//   the decoder and no part of the channel.
// - PathRecord: the fading path's response while the frame passed, from its taps.

#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/path.hpp"

namespace ultra::ofdmfer {

class Chain {
   public:
    // One noiseless frame's cells (the LTS pair first, as read) against the cells sent, their
    // `roles` (phy::OfdmTables): the data cells alone count, since peak control gives the pilots
    // back.
    void add(const phy::OfdmCells& heard, std::span<const dsp::Complex> sent,
             std::span<const std::int32_t> roles);

    std::complex<double> gain(std::size_t carrier) const;
    double distortion(std::size_t carrier) const;  // its mean power on a data cell

   private:
    struct Sums {
        std::complex<double> cross;  // heard times the sent cell's conjugate
        double sent = 0.0;
        double heard = 0.0;
        std::size_t cells = 0;
    };
    std::vector<Sums> carriers_;
};

class PathRecord {
   public:
    explicit PathRecord(const phy::OfdmGeometry& geometry);

    // After the path's every step, in order from its first.
    void step(const sim::Path& path);
    // The mean response at `carrier` over the `samples` steps from `first`: what an FFT window
    // there reads of the carrier's own cell.
    std::complex<double> mean(std::size_t carrier, double first, std::size_t samples) const;

   private:
    std::vector<double> carrier_hz_;
    std::size_t steps_ = 0;
    std::vector<std::complex<double>> response_;  // a row of carriers every kEverySamples
};

// The channel at every data cell of a frame whose symbol m's window opened at window_starts[m]
// steps of the path: its error 0, the power their mean |h|^2.
phy::ChannelEstimate trueEstimate(const phy::OfdmGeometry& geometry, const Chain& chain,
                                  const PathRecord& path, std::span<const double> window_starts);

}  // namespace ultra::ofdmfer
