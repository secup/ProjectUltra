#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dpsk_trial.hpp"
#include "fec/codec.hpp"
#include "phy/robust.hpp"
#include "robust_awgn_thresholds.hpp"

namespace ultra::phy {

namespace {

// The frames of `threshold`'s shape, on its seeds, that one pass does not decode at `cell_sinr_db`.
std::size_t failures(const ultra::test::RobustAwgnThreshold& threshold, double cell_sinr_db) {
    fec::Codec codec({.info_bits = threshold.info_bits, .air_bits = threshold.air_bits});
    std::size_t failed = 0;
    for (std::uint64_t seed = ultra::test::kRobustThresholdFirstSeed;
         seed < ultra::test::kRobustThresholdFirstSeed + ultra::test::kRobustThresholdSeeds; ++seed)
        failed += test::dpskFrameDecodes(threshold.modulation, codec,
                                         powerRatioFromDb(cell_sinr_db), seed)
                      ? 0
                      : 1;
    return failed;
}

}  // namespace

// Each held shape once, on a modulation that declares the shaped envelope, its point inside its
// interval; and found by its modulation and air bits, nothing else.
ULTRA_TEST(eachDpskThresholdIsOneShapedFrame) {
    for (std::size_t i = 0; i < ultra::test::kRobustAwgnThresholds.size(); ++i) {
        const ultra::test::RobustAwgnThreshold& t = ultra::test::kRobustAwgnThresholds[i];
        CHECK(robustModem(t.modulation).shaped.has_value());
        CHECK(robustAirBits(t.modulation, t.air_bits) == t.air_bits);
        CHECK(t.low_db < t.cell_sinr_50_db && t.cell_sinr_50_db < t.high_db);
        CHECK(ultra::test::robustAwgnThresholdDb(t.modulation, t.air_bits) == t.cell_sinr_50_db);
        for (std::size_t j = 0; j < i; ++j)
            CHECK(ultra::test::kRobustAwgnThresholds[j].modulation != t.modulation ||
                  ultra::test::kRobustAwgnThresholds[j].air_bits != t.air_bits);
    }
    CHECK(!ultra::test::robustAwgnThresholdDb(Modulation::Dqpsk, 648).has_value());
    CHECK(!ultra::test::robustAwgnThresholdDb(Modulation::Fsk16, 1920).has_value());
}

// An independent bound on every point: no code decodes where the one-pass demapper gives less
// information per coded bit than its rate carries, so at its 50 % point the shaped envelope's
// curve clears the code's rate.
ULTRA_TEST(eachDpskThresholdClearsItsRatesInformation) {
    for (const ultra::test::RobustAwgnThreshold& t : ultra::test::kRobustAwgnThresholds) {
        const std::optional<ShapedEnvelope>& shaped = robustModem(t.modulation).shaped;
        CHECK(shaped.has_value());
        if (!shaped) continue;
        const double rate = static_cast<double>(t.info_bits) / static_cast<double>(t.air_bits);
        CHECK(shaped->bit_information(powerRatioFromDb(t.cell_sinr_50_db)) > rate);
    }
}

// The held points re-measured on their seeds: at least half the frames fail at the low end of a
// point's 95 % interval and at most half at its high end, so the 50 % point has not left it (held:
// 216-218 and 180-186 of 400; a DQPSK point 0.06 dB higher fails, 181 at its low end). In the
// measuring build only: 2,400 frames, 24 s on one core of the Mac's Release build.
ULTRA_TEST(theDpskThresholdsHoldOnTheirSeeds) {
    if (!ultra::test::kMeasuringBuild) {
        std::printf("DPSK thresholds: measured in the optimized gate only\n");
        return;
    }
    for (const ultra::test::RobustAwgnThreshold& t : ultra::test::kRobustAwgnThresholds) {
        const std::size_t low = failures(t, t.low_db);
        const std::size_t high = failures(t, t.high_db);
        std::printf("%s %zu air bits: %zu and %zu of %zu frames fail at %.4f and %.4f dB\n",
                    t.modulation == Modulation::Dqpsk ? "DQPSK" : "DBPSK", t.air_bits, low, high,
                    static_cast<std::size_t>(ultra::test::kRobustThresholdSeeds), t.low_db,
                    t.high_db);
        CHECK(2 * low >= ultra::test::kRobustThresholdSeeds);
        CHECK(2 * high <= ultra::test::kRobustThresholdSeeds);
    }
}

}  // namespace ultra::phy
