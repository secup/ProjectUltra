#pragma once

// The DPSK frames' AWGN decode thresholds the tests read, beside OFDM's (ofdm_awgn_thresholds.hpp):
// the cell SINR (dB) where one pass's frame error rate crosses 50 %, on the shaped envelope's own
// scale (phy/robust.hpp, ShapedEnvelope: the matched read's, a carrier's symbol bin over the
// noise's, the scale bit_information is on), for each frame tx keys on a shaped modulation:
// DBPSK's control frames, short and long (tx::controlCode: 160 information bits in 648 air bits,
// 320 in 1296), and DQPSK's DATA frame (rx::robustDataShape, rung 3: 480 in 1920). Unclipped
// frames (no peak control, the clip rule's reference), the demodulator at the exact CFO and
// timing, one decode against the block sent (tests/phy/dpsk_trial.hpp). One copy for every
// module's tests that price a setting against these thresholds; it holds only what they read.
//
// Measured on the build a36c1cfb with tests/phy/dpsk_trial.hpp: seeds 62601-63000 at every level
// (frame f's information and noise from its seed), 0.05 dB steps over +-0.5 dB around each point,
// linear interpolation between the two levels that straddle 50 % (the first from the low side;
// logit interpolation agrees within 0.0001 dB), the interval the central 95 % of 20,000 whole-seed
// bootstrap draws. phy.md records the measurement (DPSK's decode thresholds); the measuring build
// re-measures it (test_dpsk_thresholds.cpp).

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "base/rung.hpp"

namespace ultra::test {

// The seeds every level was measured on.
inline constexpr std::uint64_t kRobustThresholdFirstSeed = 62601;
inline constexpr std::uint64_t kRobustThresholdSeeds = 400;

struct RobustAwgnThreshold {
    Modulation modulation;
    std::size_t info_bits;
    std::size_t air_bits;
    double cell_sinr_50_db;
    double low_db;  // its 95 % interval
    double high_db;
};

inline constexpr std::array<RobustAwgnThreshold, 3> kRobustAwgnThresholds = {{
    {Modulation::Dbpsk, 160, 648, -1.1800, -1.2412, -1.1208},
    {Modulation::Dbpsk, 320, 1296, -1.2063, -1.2475, -1.1667},
    {Modulation::Dqpsk, 480, 1920, 1.1244, 1.0980, 1.1488},
}};

// The 50 % point of the frame of `air_bits` on `modulation`; nullopt for a frame the table does not
// hold.
inline std::optional<double> robustAwgnThresholdDb(Modulation modulation, std::size_t air_bits) {
    for (const RobustAwgnThreshold& row : kRobustAwgnThresholds)
        if (row.modulation == modulation && row.air_bits == air_bits) return row.cell_sinr_50_db;
    return std::nullopt;
}

}  // namespace ultra::test
