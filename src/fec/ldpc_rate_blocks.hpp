#pragma once
// The dimensions of the IEEE 802.11n n = 24 Z LDPC base matrices per code rate: information and parity
// block columns (info + parity = 24). THE one table of the code's dimensions - the encoder and decoder
// (ldpc_802_11n::codeParams), the codec (LDPCCodec::getInfoBitsForRate) and the protocol's frame sizing
// (v2::infoBlocksForRateBaseMatrix -> getInfoBitsForRate, which also sizes the turbo data frame) all
// read it; at Z = 27: R1/4 162, R1/2 324, R2/3 432, R3/4 486, R5/6 540 information bits of 648.
// R1/3, R7/8 and AUTO have no base matrix and get the R1/2 geometry, the codec's long-standing fallback:
// frame sizing can then never disagree with what the codec builds (BUG-R13-FRAME-SIZE-VS-CODEC).
#include "ultra/types.hpp"

namespace ultra {
namespace ldpc_rate_blocks {

// The lifting size of every frame's codewords (n = 24 x 27 = 648).
inline constexpr int kLiftingZ = 27;

struct RateBlocks {
    int info;
    int parity;
};

inline constexpr RateBlocks rateBlocks(CodeRate rate) {
    switch (rate) {
        case CodeRate::R1_4: return {6, 18};
        case CodeRate::R1_2: return {12, 12};
        case CodeRate::R2_3: return {16, 8};
        case CodeRate::R3_4: return {18, 6};
        case CodeRate::R5_6: return {20, 4};
        default:             return {12, 12};
    }
}

}  // namespace ldpc_rate_blocks
}  // namespace ultra
