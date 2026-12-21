// A burst's line on an unmeasured clock (docs/design/sync.md, Drift inside a burst).
#include <cmath>
#include <cstddef>

#include "check.hpp"
#include "phy/ofdm.hpp"
#include "sync/burst_line.hpp"

namespace ultra::sync {

namespace {

constexpr double kMember = 53.0 * 1152.0;  // a wideband DATA member, sender samples
constexpr std::size_t kFrames = 14;        // a descriptor and a full window
constexpr double kPlace = static_cast<double>(phy::kWideNominalStrideAdvance);

}  // namespace

// Both signs of a cheap pair's drift: every frame is read inside what Poor's window has to spare
// (8 samples early, 24 late), where the nominal places leave it by the second member.
ULTRA_TEST(theLineFollowsACheapCardsDrift) {
    for (const double ppm : {-100.0, -50.0, 0.0, 50.0, 100.0}) {
        BurstLine line(kPlace);
        for (std::size_t k = 0; k < kFrames; ++k) {
            const double nominal = static_cast<double>(k) * kMember;
            const double drift = ppm * 1e-6 * nominal;
            line.add(nominal, drift);
            CHECK(std::abs(line.at(nominal) - drift) < 8.0);
        }
        CHECK(std::abs(line.slope() - ppm * 1e-6) < 5e-6);
    }
}

// Frames that hear only the path 96 samples later, in a row too, do not move the line.
ULTRA_TEST(aPathSwitchMovesNothing) {
    BurstLine line(kPlace);
    for (std::size_t k = 0; k < kFrames; ++k) {
        const double nominal = static_cast<double>(k) * kMember;
        const double drift = 100e-6 * nominal;
        const bool switched = k == 3 || k == 7 || k == 8;
        line.add(nominal, switched ? drift + 96.0 : drift);
        CHECK(std::abs(line.at(nominal) - drift) < 8.0);
    }
}

// Without an arrival the line is the nominal places.
ULTRA_TEST(aLineWithoutArrivalsIsNominal) {
    const BurstLine line(kPlace);
    CHECK(line.at(kFrames * kMember) == 0.0);
    CHECK(line.slope() == 0.0);
}

}  // namespace ultra::sync
