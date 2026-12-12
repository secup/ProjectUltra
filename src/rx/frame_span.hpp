#pragma once

// A robust frame's length on the air, as the receiver hears it: shared by the receiver's frame and
// burst-member reading (docs/design/rx.md).

#include "base/sample_time.hpp"
#include "phy/robust.hpp"
#include "phy/symbol_grid.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx {

// A frame's symbols on the sender's clock, DPSK's reference included.
inline SampleTime frameSamples(const RobustShape& shape) {
    return static_cast<SampleTime>(phy::robustSymbols(shape.modulation, shape.code.air_bits)) *
           static_cast<SampleTime>(phy::kRobustSymbolSamples);
}

// A span of the sender's samples as the receiver's card heard it.
inline double heard(SampleTime sender_samples, double clock_ratio) {
    return static_cast<double>(sender_samples) * clock_ratio;
}

inline bool sameShape(const RobustShape& a, const RobustShape& b) {
    return a.modulation == b.modulation && a.code.info_bits == b.code.info_bits &&
           a.code.air_bits == b.code.air_bits;
}

}  // namespace ultra::rx
