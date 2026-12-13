#pragma once

#include <cassert>
#include <cstddef>

#include "base/rung.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx {

// A data frame's information block on every robust rung: 60 bytes, wire's data frame with its
// header and CRC. One size on all of them, so a frame cut for one rung goes at any other as it is
// (docs/design/link.md).
inline constexpr std::size_t kDataInfoBits = 480;

// The data frame's shape on a robust rung: kDataInfoBits at the rung's code rate
// (docs/design/rx.md, Data shapes).
constexpr RobustShape robustDataShape(const Rung& rung) {
    assert(rung.waveform != Waveform::Ofdm);
    return {.modulation = rung.modulation,
            .code = {.info_bits = kDataInfoBits,
                     .air_bits = kDataInfoBits * rung.rate.denominator / rung.rate.numerator}};
}

}  // namespace ultra::rx
