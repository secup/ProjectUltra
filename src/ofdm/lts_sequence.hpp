#pragma once

// The OFDM LTS training symbol's cells, one per LOGICAL carrier - pilot positions included
// (INV-OFDM-LTS-CREST-001).
//
// The LTS is every frame's channel reference: the receiver divides its two symbols by these cells
// for the channel estimate, the LTS meter reads the pair's difference as noise, the frame-structure
// detector pairs them with the data pilots. The transmitter therefore leaves it exactly as the
// modulator made it - peak control does not clip it (peak_control::apply, `unclipped`) - and that is
// only free if the LTS never sets the burst's peak: its envelope crest must sit below the clipped
// data's at every rung. The clipped data's crest is lowest at the most aggressive headroom (h = 0):
// 3.58 dB wideband, 2.96 dB at 500 Hz (measured on the modulator's QPSK output, envelope PEP over
// mean, 2026-12-12).
//
// Until 2026-12-12 the LTS was a Zadoff-Chu sequence on the data carriers with the BPSK pilots on
// the pilot carriers: the pilots broke the chirp-like phase, the crest was 7.7 dB wideband / 5.1 dB
// at 500 Hz, every rung clipped it - each at its own headroom, so the channel reference changed shape
// with the rung (LTS SDR 11.7 dB at h = 0, 25.5 dB at h = 6; BUG-OFDM-LTS-RUNG-HEADROOM).
//
// The cells are unit-modulus (the per-carrier power is the data's, and a cyclic symbol's
// autocorrelation depends on the per-carrier power alone: every sync correlator keeps its shape),
// with phases chosen for the lowest envelope crest. For the production geometries the phases are a
// designed table (tools/design_lts_phases.py: unit-modulus projection with an envelope clip on a 16x
// oversampled grid, best of 64 seeded starts, quantized to 1/65536 turn): crest 1.30 dB for the 59
// wideband carriers, 1.29 dB for the 21 carriers at 500 Hz. A table, not a computation at start-up:
// both stations must hold the SAME cells bit for bit, and an iterative optimization run on two
// platforms' floating point can settle on different optima. Any other carrier count gets the
// Zadoff-Chu sequence of its length over every carrier (constant-amplitude, chirp-like phase: crest
// ~3.1-3.7 dB for 21-59 carriers).

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "ultra/types.hpp"

namespace ultra {
namespace ofdm_pilots {

// Phase of logical carrier l, in 1/65536 turn (tools/design_lts_phases.py).
inline constexpr uint16_t kLtsPhase59[59] = {
    10079, 44819, 24453, 12397, 45342, 33214, 2396,  7763,  31591, 17010, 39988, 19404,
    59596, 30462, 8674,  39091, 58984, 716,   11474, 9608,  32250, 2847,  44543, 61595,
    10302, 59620, 14617, 29339, 10465, 34836, 38687, 57399, 29562, 36302, 38675, 60035,
    53877, 61123, 39662, 53457, 10385, 25545, 46033, 5961,  44940, 57283, 40055, 40049,
    34680, 16105, 6961,  462,   53013, 7005,  14186, 60690, 58003, 43236, 44003};
inline constexpr uint16_t kLtsPhase21[21] = {
    44462, 1070,  34052, 61023, 25147, 44112, 53222, 5389,  18376, 18351, 21780,
    28792, 22300, 6746,  6196,  61885, 43885, 22337, 2925,  35804, 21765};

// The LTS cell of every logical carrier (index = logical carrier, num_carriers entries).
inline std::vector<Complex> ltsCells(size_t num_carriers) {
    std::vector<Complex> cells(num_carriers);
    const uint16_t* table = num_carriers == 59 ? kLtsPhase59 : num_carriers == 21 ? kLtsPhase21 : nullptr;
    for (size_t l = 0; l < num_carriers; ++l) {
        const double phase =
            table ? 2.0 * M_PI * static_cast<double>(table[l]) / 65536.0
                  // Zadoff-Chu, root 1 (coprime with every length)
                  : -M_PI * static_cast<double>(l) * static_cast<double>(l + 1) /
                        static_cast<double>(num_carriers);
        cells[l] = Complex(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
    }
    return cells;
}

}  // namespace ofdm_pilots
}  // namespace ultra
