// The transmitter's per-carrier powers at each OFDM rung's held setting (docs/design/tx.md, The
// powers rate reads): coherent and distortion power per cell, on the data cells and on the
// pilots, at unit PEP, in phy's carrier order. Measured by clipEffects at the held (C, L) and the
// held band transition, kept here as a table (a measurement takes minutes) that a test re-derives.
// rate builds its reducer from them once a station is built.

#pragma once

#include <optional>
#include <span>

#include "base/rung.hpp"
#include "phy/ofdm.hpp"

namespace ultra::tx {

struct OfdmRungPowers {
    std::span<const double> data_coherent;
    std::span<const double> data_distortion;
    std::span<const double> pilot_coherent;
    std::span<const double> pilot_distortion;
};

// An OFDM rung's on a geometry (kWideOfdm or kNarrowOfdm), geometry.carriers long each; nullopt
// for any other rung or geometry.
std::optional<OfdmRungPowers> ofdmRungPowers(const phy::OfdmGeometry& geometry, RungCode rung);

}  // namespace ultra::tx
