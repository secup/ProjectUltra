#pragma once

// A call's band (docs/design/engine.md, The 500 Hz call): the whole call, Connect to Disconnect,
// runs on one. Each module keeps its own row per band (sync::chirpOf, phy::ofdmOf, ...), so a
// caller names the band and never tests for one.

#include <array>
#include <cstddef>
#include <cstdint>

namespace ultra {

enum class Band : std::uint8_t { Wide, Narrow };

inline constexpr std::array<Band, 2> kBands = {Band::Wide, Band::Narrow};

// A band's place in kBands and in any table with a row per band.
constexpr std::size_t indexOf(Band band) {
    return static_cast<std::size_t>(band);
}

}  // namespace ultra
