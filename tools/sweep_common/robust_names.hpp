#pragma once

// The robust modems by name, as the tools' rows show them: one per row of phy's robust-modem
// table, in phy::kRobustModulations' order.

#include <array>
#include <optional>
#include <string_view>

#include "base/rung.hpp"
#include "phy/robust_family.hpp"

namespace ultra::sweep {

inline constexpr std::array<std::string_view, phy::kRobustModulations.size()> kRobustModemNames{
    "16-FSK", "DBPSK", "DQPSK", "spread"};

// `modulation`'s name; none for a modulation with no robust modem.
constexpr std::optional<std::string_view> robustModemName(Modulation modulation) {
    const std::optional<std::size_t> row = phy::robustModemRow(modulation);
    if (!row) return std::nullopt;
    return kRobustModemNames.at(*row);
}

}  // namespace ultra::sweep
