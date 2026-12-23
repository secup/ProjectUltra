#include <algorithm>

#include "check.hpp"
#include "engine/station_impl.hpp"
#include "phy/robust.hpp"
#include "robust_awgn_thresholds.hpp"

namespace ultra::engine {

// tx's clip rule prices each shaped modulation against the frames it keys (robust_clip.hpp), from
// their measured thresholds. Every robust frame a station keys on a shaped modulation, control and
// data alike (the shapes it hears are the shapes it keys), has its row: a code that moves without
// one fails here instead of leaving the rule on a stale threshold.
ULTRA_TEST(everyShapedFrameAStationKeysHasAThreshold) {
    std::size_t shaped = 0;
    for (const rx::RobustShape& shape : stationShapes(Band::Wide)) {
        if (!phy::robustModem(Band::Wide, shape.modulation).shaped) continue;
        ++shaped;
        const bool held = std::ranges::any_of(
            test::kRobustAwgnThresholds, [&](const test::RobustAwgnThreshold& row) {
                return row.modulation == shape.modulation &&
                       row.info_bits == shape.code.info_bits && row.air_bits == shape.code.air_bits;
            });
        CHECK(held);
    }
    CHECK(shaped == test::kRobustAwgnThresholds.size());  // and no row prices a frame never keyed
}

}  // namespace ultra::engine
