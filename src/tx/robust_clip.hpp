#pragma once

// The clip ratio a robust modem's frames go on the air at (docs/design/tx.md, The robust clip
// ratio): the clip rule on the modem's own descriptor (phy::ShapedEnvelope), the same need model
// as an OFDM rung's (clip_need.hpp) over the modem's carriers and its demapper's information curve.
// A constant envelope (no descriptor) clips at 1: nothing it carries is above its RMS. Per clip
// ratio C, seeded frames are peak-controlled at C (robustPeakControl's band and passes) to a unit
// PEP, and both the clean and the controlled frame are read through the modem's matched read: per
// carrier, the controlled cells' coherent power P_k (the Bussgang gain on the clean cells) and
// distortion D_k. Per carrier k of a fade g_k the demapper sees SINR_k = 1 / (1 / (g_k P_k x) +
// D_k / P_k), x the PEP over the noise per cell; the rule takes the C that needs the least x on the
// worse of AWGN and the three design channels, among the C whose frames keep their neighbours
// kMaskMarginDb under the mask. Production reads a held table (robustClip), re-derived by a test.

#include <array>
#include <cstddef>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "tx/band_filter.hpp"

namespace ultra::tx {

// The clip ratios the rule chooses among (phy.md's descriptor: 1.0 to 1.3), and the seeded frames
// each frame shape is measured on.
inline constexpr std::array<double, 4> kRobustClipRatios{1.0, 1.1, 1.2, 1.3};
inline constexpr std::size_t kRobustClipFrames = 64;

// One clip ratio's effect, per carrier of the modem in ascending frequency: a cell's coherent and
// distortion powers at a unit PEP, pooled over the measuring frames, and the frames' worse
// neighbour power-averaged as they go on the air.
struct RobustClipEffect {
    double clip_ratio;
    std::vector<double> carrier_hz;
    std::vector<double> coherent;
    std::vector<double> distortion;
    AdjacentPowers mask_powers;
    double mask_dbc;
};

// A shaped modem's effect at `clip_ratio` (a kRobustClipRatios entry) on frames of `air_bits`
// (whole symbols). `modulation` must have a descriptor. Measured on first use and kept;
// thread-safe, and different keys measure in parallel.
const RobustClipEffect& robustClipEffect(Modulation modulation, std::size_t air_bits,
                                         double clip_ratio);

// A frame shape the modem keys, and the information per coded bit where one pass decodes half its
// frames (0 < it < 1): the demapper's curve at the frame's measured 50 % cell SINR.
struct RobustFrameThreshold {
    std::size_t air_bits;
    double information;
};

struct RobustClipChoice {
    double clip_ratio;
    // Per kRobustClipRatios entry, the PEP over the noise per cell needed on the worse channel and
    // the worse frame shape, dB (only differences mean anything; infinite where the mask or the
    // distortion rules it out on some frame shape).
    std::vector<double> required_db;
    double least_db;
};

// The rule's pick for a shaped modem over every frame shape it keys (one clip ratio for all of
// them): the least need on the worse shape among the ratios whose frames keep the mask; between
// equal needs, the gentler (the larger C).
RobustClipChoice robustClipChoice(Modulation modulation,
                                  std::span<const RobustFrameThreshold> frames);

// The held pick: the clip ratio a robust modulation's frames are controlled at (Fsk16, Dbpsk or
// Dqpsk); 1 for a modem without a descriptor.
double robustClip(Modulation modulation);

}  // namespace ultra::tx
