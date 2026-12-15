#pragma once

// The robust-modem table's order (docs/design/phy.md, The robust-modem table): one row per robust
// modem, so what a station keeps per modem (its read costs, rx/read_budget.hpp) is indexed by the
// table's own row and never branches on the modulation.

#include <array>
#include <cstddef>
#include <optional>

#include "base/rung.hpp"

namespace ultra::phy {

// Every robust modulation, in the table's order (robustModems() is built in it).
inline constexpr std::array<Modulation, 4> kRobustModulations{
    Modulation::Fsk16, Modulation::Dbpsk, Modulation::Dqpsk, Modulation::Spread};

// `modulation`'s row; none for a modulation no robust modem has (every OFDM one).
constexpr std::optional<std::size_t> robustModemRow(Modulation modulation) {
    for (std::size_t row = 0; row < kRobustModulations.size(); ++row)
        if (kRobustModulations[row] == modulation) return row;
    return std::nullopt;
}

}  // namespace ultra::phy
