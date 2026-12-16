#pragma once

// ofdm_fer's receiver after the front end: the noise the residuals read, the channel estimate
// (the receiver's own, the true channel's, or aided by the frame's data cells), the soft cells and
// the turbo decode, judged against the information sent.

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "fec/codec.hpp"
#include "ofdm_fer/frame.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::ofdmfer {

// What the front end heard of a frame: its cells, its LTS reading, the noise per carrier the
// decoder will use and the grid's stride.
struct Heard {
    const phy::OfdmCells* cells;
    const phy::LtsReading* lts;
    std::vector<double> noise;
    double stride;
    phy::ChannelPrior prior;
    std::optional<phy::ChannelPrior> fit;  // the best-fitting prior, the estimate regressed on it
    const phy::ChannelEstimate* given = nullptr;  // --estimate truth's, in place of the estimate
    std::span<const phy::DataSymbol> data = {};   // data cells the estimate observes (oracle)
    std::size_t observations = phy::kEstimateObservations;  // each cell's budget
    double extrinsic_scale = 1.0;                           // resoft: the extrinsic LLRs' scale
};

// The residuals' noise where the data is, in place of the LTS's; a frame they cover nowhere is
// read as with the LTS alone.
void readResiduals(const phy::OfdmTables& tables, Heard& heard, FrameResult& result);

// The data cells' symbols of `info`'s codeword, known exactly (variance 0), in the tables' data
// cell order.
std::vector<phy::DataSymbol> knownData(const phy::OfdmTables& tables, const fec::Codec& codec,
                                       std::span<const std::uint8_t> info);

// The receiver's own estimate of the heard frame (its pilots alone) against `truth`, by data
// symbol: sum |h^ - h|^2 / sum |h|^2 over the symbol's carriers. Empty when it refuses the frame.
std::vector<double> errorProfile(const phy::OfdmTables& tables, const Heard& heard,
                                 const phy::ChannelEstimate& truth);

// A frame that fails read once more with its own decode as the data cells: not at all, its hard
// decisions re-encoded as known cells (--estimate redecode), or its bits' extrinsic information
// as soft symbols (--estimate resoft).
enum class Redecode : std::uint8_t { None, Hard, Soft };

// A frame's demapper and decoder share one air-bit count across both reads.
struct FrameDecoder {
    const phy::OfdmTables& tables;
    fec::Codec& codec;
};

// The estimate, the soft cells and the decode, judged against `sent`; with a redecode, a frame
// that fails is read once more and counts as decoded when either read passes.
void decodeHeard(const FrameDecoder& decoder, const Heard& heard,
                 std::span<const std::uint8_t> sent, Redecode redecode, FrameResult& result);

// resoft's reliability export: a bit's extrinsic LLR, scale x (posterior - input), each operand
// widened before the difference as phy::extrinsicSymbols takes it, and the kReliabilityEdges bin
// its magnitude falls in.
double scaledExtrinsic(float posterior, float input, double scale);
std::size_t reliabilityBin(double magnitude);

}  // namespace ultra::ofdmfer
