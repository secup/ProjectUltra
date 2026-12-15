#pragma once

// ofdm_fer --estimate truth: the decoder is handed the channel itself, the ceiling every channel
// estimate is measured against (docs/design/tools.md, ofdm_fer). The frame is heard twice through
// the one path, by the receiver and by a noiseless copy of it (the same IF filter and card clock);
// each cell of the copy over the cell sent is the channel at that cell, everything between the
// modulator and the FFT included: the path, the filters, the dial's and the clock's phase, and
// the Doppler's ICI (which the estimate does not model; under -27 dB on ITU Poor, so the ceiling
// holds to about 25 dB of SNR). The transmitter's own distortion is the twin's too: run the
// ceiling without --tx-clip, where there is none.

#include <cstdint>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::ofdmfer {

// The cells the transmitter sent in the frame's data symbols, symbol-major, as phy::ofdmModulate
// maps `air`: each data cell its constellation point (a last partial cell's spare bits 0), each
// pilot and spare cell its known value (phy::knownCell).
std::vector<dsp::Complex> sentCells(const phy::OfdmTables& tables,
                                    std::span<const std::uint8_t> air);

// The true estimate from the noiseless copy's cells (LTS pair first, as read): each data symbol's
// cell over the cell sent, its error 0, the power their mean |h|^2. False, the estimate emptied,
// when the copy does not hold the frame's symbols or a sent cell is 0.
bool trueEstimate(const phy::OfdmTables& tables, const phy::OfdmCells& clean,
                  std::span<const dsp::Complex> sent, phy::ChannelEstimate& estimate);

}  // namespace ultra::ofdmfer
