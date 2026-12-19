// The join limiter corrects a shared stretch once, including the fixed margins into
// which each correction can spill (tx.md, Streaming a join).

#include <array>
#include <cstddef>
#include <vector>

#include "check.hpp"
#include "joined_burst.hpp"
#include "phy/ofdm.hpp"
#include "tx/envelope_detail.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/release_bound.hpp"

namespace ultra::tx {

// A join of length r widens by r for correction and r for spill on either side.
// The resulting half-open stretches merge down to one shared sample, never across a gap.
ULTRA_TEST(joinStretchesMergeOnlyWhenTheirSupportOverlaps) {
    const auto& taps = ofdmBurstTaps(phy::kWideOfdm);
    const auto r = (detail::analyticTaps(taps).size() - 1) / 2;
    CHECK(r > 1);
    const SampleSpan first{3 * r, r};
    for (const auto next : {5 * r, 8 * r - 1, 8 * r, 8 * r + 1}) {
        const std::array joins{first, SampleSpan{next, r}};
        const auto stretches = detail::joinStretches(12 * r, joins, r);
        const bool overlap = next < 8 * r;
        CHECK(stretches.size() == (overlap ? 1U : 2U));
        if (stretches.empty()) return;
        CHECK(stretches.front().start == r && stretches.front().correctable_start == 2 * r);
        CHECK(stretches.back().correctable_end == next + 2 * r &&
              stretches.back().end == next + 3 * r);
        if (!overlap) {
            CHECK(stretches.front().correctable_end == 5 * r && stretches.front().end == 6 * r);
            CHECK(stretches.back().start == next - 2 * r &&
                  stretches.back().correctable_start == next - r);
        }
    }
}

// The two correctable intervals [2r, 5r) and [4r, 7r) share an over-level reference.
// Counting its cut detects a second pass even if that pass writes identical samples.
ULTRA_TEST(intersectingJoinsChargeTheSharedReferenceOnce) {
    const auto& taps = ofdmBurstTaps(phy::kWideOfdm);
    const auto htaps = detail::analyticTaps(taps);
    const auto r = (htaps.size() - 1) / 2;
    const double level = limitLevel(phy::kWideOfdm, kBurstPeak);
    const std::array joins{SampleSpan{3 * r, r}, SampleSpan{5 * r, r}};
    const std::array refs{SampleSpan{4 * r + r / 2, 1}};
    std::vector<float> input(9 * r);
    input[refs.front().start] = static_cast<float>(1.5 * level);
    const auto mask = detail::referenceMask(input.size(), refs);
    auto expected = input;
    const auto once =
        detail::limitStretch({input, mask, htaps, level}, {r, 2 * r, 7 * r, 8 * r}, expected);
    CHECK(expected != input && once.runs.outcome.reference_samples_cut == 1);
    auto actual = input;
    const auto result = limitJoins(actual, level, taps, refs, joins);
    CHECK(actual == expected);
    CHECK(result.reference_samples_cut == 1);
    CHECK(result.runs == once.runs.outcome.runs);
    CHECK(result.phase_corrections == once.phase.corrections);
    CHECK(result.peak_over_level == once.phase.peak_over_level);
}

}  // namespace ultra::tx
