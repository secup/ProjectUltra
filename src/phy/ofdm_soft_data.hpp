#pragma once

// A failed decode's extrinsic information as soft data symbols (docs/design/phy.md, Data-aided
// estimate): what the decoder believes of each data cell without that cell's own reading, for a
// re-read of the frame (rx.md, Soft re-read; ofdm_fer --estimate resoft).

#include <span>
#include <vector>

#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

// Each data cell's symbol, in the tables' data cell order (as ChannelInputs::data takes them),
// from its bits' extrinsic LLRs, scale x (posterior - input), positive for a 0: the
// constellation's mean and the variance about it under the bits' independent probabilities.
// `input` holds the soft bits the decoder was given and `posterior` its posterior of every air bit
// (fec's soft output), both the frame's air bits in air order; a label's bits past the air bits
// are 0, as the modulator sends them. A NaN extrinsic counts as unknown (1/2), an infinite one
// (a known bit) as certain. Empty when either span is shorter than the air bits.
std::vector<DataSymbol> extrinsicSymbols(const OfdmTables& tables, std::span<const float> input,
                                         std::span<const float> posterior, double scale);

}  // namespace ultra::phy
