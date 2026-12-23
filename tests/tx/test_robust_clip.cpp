#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "phy/robust.hpp"
#include "phy/robust_family.hpp"
#include "robust_awgn_thresholds.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/robust_clip.hpp"
#include "workers.hpp"

namespace ultra::tx {

namespace {

// A shaped modulation's frame shapes, from the measured thresholds (the engine's
// everyShapedFrameAStationKeysHasAThreshold ties the rows to the frames a station keys).
std::vector<RobustFrameThreshold> framesOf(Modulation modulation) {
    std::vector<RobustFrameThreshold> frames;
    const std::optional<phy::ShapedEnvelope>& shaped =
        phy::robustModem(Band::Wide, modulation).shaped;
    if (!shaped) return frames;
    for (const test::RobustAwgnThreshold& row : test::kRobustAwgnThresholds)
        if (row.modulation == modulation)
            frames.push_back({row.air_bits,
                              shaped->bit_information(std::pow(10.0, row.cell_sinr_50_db / 10.0))});
    return frames;
}

// Every shape's effect at every clip ratio, measured on the isolated job's workers (each is
// independent; robustClipEffect keeps them for the tests that read them).
void measureEveryEffect() {
    struct Key {
        Modulation modulation;
        std::size_t air_bits;
        double clip_ratio;
    };
    std::vector<Key> keys;
    for (const Modulation modulation : phy::kRobustModulations)
        for (const RobustFrameThreshold& frame : framesOf(modulation))
            for (const double clip_ratio : kRobustClipRatios)
                keys.push_back({modulation, frame.air_bits, clip_ratio});
    test::parallelFor(keys.size(), [&](std::size_t i) {
        robustClipEffect(keys[i].modulation, keys[i].air_bits, keys[i].clip_ratio);
    });
}

}  // namespace

// The held clip ratio of each shaped modulation is the rule's pick over every frame shape it keys,
// by the OFDM rule's own test: its need within kPickToleranceDb of the least. On a miss the
// re-derived needs are printed.
ULTRA_ISOLATED_TEST(theRobustClipIsTheRulesPick) {
    measureEveryEffect();
    for (const Modulation modulation : phy::kRobustModulations) {
        if (!phy::robustModem(Band::Wide, modulation).shaped) continue;
        const std::vector<RobustFrameThreshold> frames = framesOf(modulation);
        CHECK(!frames.empty());
        const RobustClipChoice choice = robustClipChoice(modulation, frames);
        double held_db = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < kRobustClipRatios.size(); ++i)
            if (kRobustClipRatios[i] == robustClip(Band::Wide, modulation))
                held_db = choice.required_db[i];
        const bool kept = held_db - choice.least_db <= kPickToleranceDb;
        if (!kept) {
            std::printf("modulation %d: held C %.1f needs %.3f dB, the rule's C %.1f %.3f; needs",
                        static_cast<int>(modulation), robustClip(Band::Wide, modulation), held_db,
                        choice.clip_ratio, choice.least_db);
            for (const double need : choice.required_db)
                std::printf(" %.3f", need);
            std::printf("\n");
        }
        CHECK(kept);
    }
}

// Every candidate ratio keeps the neighbours kMaskMarginDb under the mask on every frame shape
// (the mask is far from binding: the shaped symbols' spectrum is the band's).
ULTRA_ISOLATED_TEST(everyRobustClipKeepsTheMask) {
    measureEveryEffect();
    for (const Modulation modulation : phy::kRobustModulations)
        for (const RobustFrameThreshold& frame : framesOf(modulation))
            for (const double clip_ratio : kRobustClipRatios)
                CHECK(robustClipEffect(modulation, frame.air_bits, clip_ratio).mask_dbc <=
                      kMaskDbc - kMaskMarginDb);
}

// A constant envelope has nothing above its RMS to clip.
ULTRA_TEST(aConstantEnvelopeClipsAtOne) {
    CHECK(!phy::robustModem(Band::Wide, Modulation::Spread).shaped);
    for (const Band band : kBands)
        CHECK(robustClip(band, Modulation::Spread) == 1.0);
}

}  // namespace ultra::tx
