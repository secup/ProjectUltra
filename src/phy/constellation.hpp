#pragma once

// The fast waveform's constellations (docs/design/phy.md, OFDM): QPSK, 8PSK, 16QAM, 32QAM and
// 64QAM at unit mean power, Gray-labelled. A constellation is a table, point `label` carrying the
// bits of its label MSB first; mapping, soft bits and mutual information work from the table
// alone, so no code downstream depends on which constellation it handles.

#include <cstddef>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "dsp/fft.hpp"

namespace ultra::phy {

struct Constellation {
    std::size_t bits = 0;              // per point
    std::vector<dsp::Complex> points;  // indexed by label
    std::vector<std::size_t> labels;   // 0 .. points.size() - 1: marginalise's hypothesis labels
};

// A coherent modulation's constellation (Qpsk, Psk8, Qam16, Qam32, Qam64); built once per session
// configuration.
//   PSK: the point at position p of M around the circle (angle (2p + 1) pi / M) carries Gray(p).
//   QAM: two Gray-labelled axes of 2^bi and 2^bq levels at odd multiples of a unit, I's bits
//   first (bi = ceil(bits / 2)); 32QAM is the 8 x 4 rectangle, exactly Gray.
Constellation constellationOf(Modulation modulation);

// One received cell, matched-filtered: z = conj(h) y / v and g = |h|^2 / v, for the channel
// estimate h and the cell's noise v (docs/design/phy.md, Soft bits). Receptions of one cell add
// (maximum-ratio combining): exact for a known channel.
struct CellStatistic {
    dsp::Complex z;
    float g = 0.0F;
};

// The cell's bit LLRs (llrs.size() == bits, MSB first): each point's log-likelihood
// 2 Re(conj(s) z) - g |s|^2, marginalised exactly over the points. `metric` is the caller's
// workspace, points.size() long, so the call allocates nothing.
void cellLlrs(const Constellation& constellation, const CellStatistic& cell,
              std::span<double> metric, std::span<float> llrs);

// The bit-interleaved coded-modulation mutual information per point, in bits, on AWGN at `snr`
// (mean point power over complex noise power, linear): what a binary code on these labels can
// carry at that SNR. Gauss-Hermite quadrature over the noise, so it is deterministic.
double bicmInformation(const Constellation& constellation, double snr);

}  // namespace ultra::phy
