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
    CHECK(expected != input && once.outcome.reference_samples_cut == 1);
    auto actual = input;
    const auto result = limitJoins(actual, level, taps, refs, joins);
    CHECK(actual == expected);
    CHECK(result.reference_samples_cut == 1);
    CHECK(result.runs == once.outcome.runs);
    CHECK(result.peak_over_level == once.outcome.peak_over_level);
}

// A peak in a fixed margin, past the outermost samples the reading skips, may take no correction:
// no run is applied, the audio stays as it was and the outcome says the level was not reached.
ULTRA_TEST(aPeakInAFixedMarginIsReportedAndLeftAlone) {
    const auto htaps = detail::analyticTaps(ofdmBurstTaps(phy::kWideOfdm));
    const auto r = (htaps.size() - 1) / 2;
    const double level = limitLevel(phy::kWideOfdm, kBurstPeak);
    constexpr std::size_t kPastTheSkipped = 20;
    CHECK(kPastTheSkipped < r);
    const detail::Stretch stretch{r, 2 * r, 4 * r, 5 * r};
    for (const std::size_t at :
         {stretch.start + kPastTheSkipped, stretch.end - 1 - kPastTheSkipped}) {
        std::vector<float> input(6 * r);
        input[at] = static_cast<float>(1.5 * level);
        const std::vector<bool> no_reference(input.size(), false);
        auto audio = input;
        const auto result =
            detail::limitStretch({input, no_reference, htaps, level}, stretch, audio);
        CHECK(audio == input);
        CHECK(result.outcome.runs == 0 && !result.outcome.reached);
        // Read without the spike's DC bin, one of the transform's.
        CHECK_NEAR(result.outcome.peak_over_level, 1.5, 1e-3);
    }
}

// The outermost samples a stretch's reading skips are read on the burst after every join: a peak
// there is reported too, and left alone.
ULTRA_TEST(aPeakInASkippedEdgeIsReadOnTheBurst) {
    const auto& taps = ofdmBurstTaps(phy::kWideOfdm);
    const auto r = (detail::analyticTaps(taps).size() - 1) / 2;
    const double level = limitLevel(phy::kWideOfdm, kBurstPeak);
    const std::array joins{SampleSpan{3 * r, r}};
    const auto stretches = detail::joinStretches(9 * r, joins, r);
    CHECK(stretches.size() == 1);
    if (stretches.size() != 1) return;
    const detail::Stretch& stretch = stretches.front();
    constexpr std::size_t kInside = 8;
    CHECK(kInside < detail::stretchEdge(stretch.end - stretch.start));
    for (const std::size_t at : {stretch.start + kInside, stretch.end - 1 - kInside}) {
        std::vector<float> input(9 * r);
        input[at] = static_cast<float>(1.5 * level);
        auto audio = input;
        const LimitOutcome outcome = limitJoins(audio, level, taps, {}, joins);
        CHECK(audio == input);
        CHECK(outcome.runs == 0 && !outcome.reached);
        CHECK_NEAR(outcome.peak_over_level, 1.5, 1e-2);
    }
}

}  // namespace ultra::tx
