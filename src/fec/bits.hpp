#pragma once

// The known bits a decode starts from, the turbo codec's and the signatures' alike, on the
// MSB-first blocks of base/bits.hpp.

#include <cstddef>
#include <cstdint>
#include <span>

#include "base/bits.hpp"
#include "fec/codec.hpp"

namespace ultra::fec {

// info cleared, then every known bit set as given.
inline void startFromKnown(std::span<std::uint8_t> info, KnownBits known) {
    for (std::uint8_t& byte : info)
        byte = 0;
    for (std::size_t i = 0; i < known.mask.size() * 8; ++i) {
        if (bitOf(known.mask, i) != 0) setBit(info, i, bitOf(known.values, i));
    }
}

}  // namespace ultra::fec
