// A burst's line on an unmeasured clock (docs/design/sync.md, Drift inside a burst).
#include <cmath>
#include <cstddef>

#include "check.hpp"
#include "phy/ofdm.hpp"
#include "sync/burst_line.hpp"

namespace ultra::sync {

namespace {

constexpr double kMember = 53.0 * 1152.0;     // a wideband DATA member, sender samples
constexpr double kDescriptor = 9.0 * 1152.0;  // the descriptor before them
constexpr std::size_t kFrames = 14;           // a descriptor and a full window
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

// One arrival up to the design delay off, at any frame and either way, costs its own frame at most:
// the line is the others' again from the second frame after it, at any plausible cards' drift.
ULTRA_TEST(oneWrongArrivalNeverKeepsTheLine) {
    for (const double ppm : {-200.0, -100.0, 0.0, 100.0, 200.0})
        for (std::size_t wrong = 0; wrong < kFrames; ++wrong)
            for (int step = -8; step <= 8; ++step) {
                const double off = 12.0 * step;
                BurstLine line(kPlace);
                for (std::size_t k = 0; k < kFrames; ++k) {
                    const double nominal = static_cast<double>(k) * kMember;
                    const double drift = ppm * 1e-6 * nominal;
                    line.add(nominal, k == wrong ? drift + off : drift);
                }
                const double last = static_cast<double>(kFrames - 1) * kMember;
                CHECK(std::abs(line.at(last) - ppm * 1e-6 * last) < 24.0);
            }
}

// A burst moved the design delay early by a false first arrival: its descriptor agrees with the
// move and every member lies 96 samples later. The third member outvotes the descriptor.
ULTRA_TEST(theMembersOutvoteAFalseEarlyDescriptor) {
    for (const double ppm : {-100.0, 0.0, 100.0}) {
        BurstLine line(kPlace);
        line.add(0.0, 0.0);
        for (std::size_t k = 1; k < kFrames; ++k) {
            const double nominal = static_cast<double>(k) * kMember;
            const double heard = 96.0 + ppm * 1e-6 * nominal;
            line.add(nominal, heard);
            if (k >= 3) CHECK(std::abs(line.at(nominal) - heard) < 8.0);
        }
    }
}

// As many arrivals can fit a refitted line as before without being the same ones (Codex on
// ff126d8e): a refit that stopped at the count kept a costlier line, the last frame at 39.9.
ULTRA_TEST(aRefitEndsOnlyWhenTheSameArrivalsFit) {
    BurstLine line(kPlace);
    line.add(0.0, 6.0);
    double nominal = kDescriptor;
    for (const double offset : {-26.0, 15.0, -27.0, 46.0, -8.0, 41.0}) {
        line.add(nominal, offset);
        nominal += kMember;
    }
    CHECK(std::abs(line.at(nominal - kMember) - 47.2) < 0.5);
}

// The steepest clock the tracker accepts, five sigmas of the prior, is still followed.
ULTRA_TEST(theSteepestPlausibleClockIsFollowed) {
    BurstLine line(kPlace);
    for (std::size_t k = 0; k < kFrames; ++k) {
        const double nominal = static_cast<double>(k) * kMember;
        line.add(nominal, 500e-6 * nominal);
    }
    const double last = static_cast<double>(kFrames - 1) * kMember;
    CHECK(std::abs(line.at(last) - 500e-6 * last) < 8.0);
}

// Without an arrival the line is the nominal places.
ULTRA_TEST(aLineWithoutArrivalsIsNominal) {
    const BurstLine line(kPlace);
    CHECK(line.at(kFrames * kMember) == 0.0);
    CHECK(line.slope() == 0.0);
}

}  // namespace ultra::sync
