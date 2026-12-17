// The meter's segmentation over several readings a carrier (phy::segmentedReading), as the pilots'
// residuals give them: counts, known parts, the readings' budget.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <vector>

#include "check.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

// Each carrier's m exponential readings of mean truth[k], summed.
std::vector<double> summedReadings(const std::vector<double>& truth, std::size_t m,
                                   sim::Random& random) {
    std::vector<double> sums(truth.size(), 0.0);
    for (std::size_t k = 0; k < truth.size(); ++k)
        for (std::size_t j = 0; j < m; ++j)
            sums[k] += -truth[k] * std::log(1.0 - random.uniform());
    return sums;
}

// A reading of every one of `carriers`, each finite: what any use below needs before it indexes.
bool whole(const std::vector<double>& noise, std::size_t carriers) {
    return noise.size() == carriers &&
           std::all_of(noise.begin(), noise.end(), [](double n) { return std::isfinite(n); });
}

}  // namespace

// Several readings a carrier (the pilots' residuals: 6-8 a carrier wideband) are segmented by
// their counts: flat noise reads the band's mean, false cuts rare; a 5 dB step on a quarter of
// the band, which one reading a carrier cannot resolve, is followed from 3 carriers off it.
ULTRA_TEST(severalReadingsACarrierAreSegmentedByTheirCounts) {
    constexpr std::size_t kReadings = 7;
    constexpr std::size_t kTrials = 1000;
    sim::Random random(11);
    const std::vector<std::size_t> counts(59, kReadings);
    std::size_t cut = 0;
    double flat_mean = 0.0;
    for (std::size_t t = 0; t < kTrials; ++t) {
        const std::vector<double> noise =
            segmentedReading(summedReadings(std::vector<double>(59, 1.0), kReadings, random),
                             counts)
                .noise;
        CHECK(whole(noise, 59));
        if (!whole(noise, 59)) return;
        cut += std::any_of(noise.begin(), noise.end(),
                           [&noise](double n) { return n != noise.front(); })
                   ? 1
                   : 0;
        flat_mean += noise.front() / static_cast<double>(kTrials);
    }
    CHECK(std::abs(flat_mean - 1.0) < 0.01);
    CHECK(cut < kTrials / 100);
    std::vector<double> step(59, 1.0);
    std::fill(step.begin() + 44, step.end(), std::pow(10.0, 0.5));
    std::vector<double> ratio(59, 0.0);
    for (std::size_t t = 0; t < kTrials; ++t) {
        const std::vector<double> noise =
            segmentedReading(summedReadings(step, kReadings, random), counts).noise;
        CHECK(whole(noise, 59));
        if (!whole(noise, 59)) return;
        for (std::size_t k = 0; k < 59; ++k)
            ratio[k] += noise[k] / step[k] / static_cast<double>(kTrials);
    }
    for (std::size_t k = 0; k < 59; ++k)
        if (k + 3 <= 44 || k >= 47) CHECK(std::abs(ratio[k] - 1.0) < 0.05);
}

// A known part (the predictions' error) is taken out of each piece's mean, never below 0: 0.4 of
// each reading's mean known reads 0.6 on all 59 carriers, twice the sum reads 0 on all 59. An
// empty result fails here rather than passing a loop over nothing.
ULTRA_TEST(aKnownPartIsTakenOutOfTheReading) {
    constexpr std::size_t kReadings = 7;
    const std::vector<std::size_t> counts(59, kReadings);
    const std::vector<double> sums(59, 1.0 * kReadings);
    const std::vector<double> part =
        segmentedReading(sums, counts, std::vector<double>(59, 2.8)).noise;
    CHECK(whole(part, 59));
    CHECK(
        std::all_of(part.begin(), part.end(), [](double n) { return std::abs(n - 0.6) < 1e-12; }));
    const std::vector<double> none =
        segmentedReading(sums, counts, std::vector<double>(59, 2.0 * kReadings)).noise;
    CHECK(whole(none, 59));
    CHECK(std::all_of(none.begin(), none.end(), [](double n) { return n == 0.0; }));
}

// What gives no reading: a count of 0, spans of different sizes, a negative known part; counts
// past kMaxNoiseReadings in total (one carrier's SIZE_MAX with zero sums would wrap the total to
// 0 and divide 0 by 0; the budget itself is read, one more is not); sums or known parts whose
// total overflows (two of the largest double).
ULTRA_TEST(readingsPastTheBudgetGiveNoReading) {
    const std::vector<double> sums(59, 7.0);
    const std::vector<std::size_t> counts(59, 7);
    CHECK(segmentedReading(sums, std::vector<std::size_t>(59, 0)).noise.empty());
    CHECK(segmentedReading(sums, std::vector<std::size_t>(58, 7)).noise.empty());
    CHECK(segmentedReading(sums, counts, std::vector<double>(59, -1.0)).noise.empty());
    const std::vector<double> zeros(2, 0.0);
    CHECK(segmentedReading(zeros, std::vector<std::size_t>{SIZE_MAX, 1}).noise.empty());
    CHECK(segmentedReading(zeros, std::vector<std::size_t>{1, SIZE_MAX}).noise.empty());
    const std::vector<double> two(2, 1.0);
    const std::vector<double> at =
        segmentedReading(two, std::vector<std::size_t>{kMaxNoiseReadings - 1, 1}).noise;
    CHECK(whole(at, 2));
    CHECK(segmentedReading(two, std::vector<std::size_t>{kMaxNoiseReadings, 1}).noise.empty());
    const double big = std::numeric_limits<double>::max();
    CHECK(segmentedReading(std::vector<double>(2, big), std::vector<std::size_t>(2, 1))
              .noise.empty());
    CHECK(segmentedReading(two, std::vector<std::size_t>(2, 1), std::vector<double>(2, big))
              .noise.empty());
}

// Unequal counts (5-9 readings a carrier, as the pilots fall) and a known part that differs by
// carrier (the predictions' error, 0-1 times the noise) on flat noise: each reading exponential
// with mean noise + its carrier's part, so the readings are not of one scale and the Beta law is
// a cutting rule here, not a calibrated test. The band still reads its noise within 3 % on
// average, false cuts in under 3 % of 1000 bands (measured: printed).
ULTRA_TEST(unequalCountsAndPartsOnFlatNoiseReadFlat) {
    constexpr std::size_t kTrials = 1000;
    sim::Random random(17);
    std::vector<std::size_t> counts(59);
    std::vector<double> part(59);
    for (std::size_t k = 0; k < 59; ++k) {
        counts[k] = 5 + k % 5;
        part[k] = static_cast<double>((k * 7) % 11) / 10.0;
    }
    std::size_t cut = 0;
    double mean = 0.0;
    for (std::size_t t = 0; t < kTrials; ++t) {
        std::vector<double> sums(59, 0.0);
        std::vector<double> known(59, 0.0);
        for (std::size_t k = 0; k < 59; ++k) {
            for (std::size_t j = 0; j < counts[k]; ++j)
                sums[k] += -(1.0 + part[k]) * std::log(1.0 - random.uniform());
            known[k] = part[k] * static_cast<double>(counts[k]);
        }
        const std::vector<double> noise = segmentedReading(sums, counts, known).noise;
        CHECK(whole(noise, 59));
        if (!whole(noise, 59)) return;
        cut += std::any_of(noise.begin(), noise.end(),
                           [&noise](double n) { return n != noise.front(); })
                   ? 1
                   : 0;
        for (const double n : noise)
            mean += n / 59.0 / static_cast<double>(kTrials);
    }
    std::printf("unequal counts and parts on flat noise: mean %.4f, false cuts %zu of %zu\n", mean,
                cut, kTrials);
    CHECK(std::abs(mean - 1.0) < 0.03);
    CHECK(cut < 3 * kTrials / 100);
}

// More carriers than kMaxNoiseCarriers (the search over pieces is quadratic in them) give no
// reading; exactly that many read.
ULTRA_TEST(moreCarriersThanTheBudgetGiveNoReading) {
    std::vector<double> sums(kMaxNoiseCarriers + 1, 1.0);
    std::vector<std::size_t> counts(kMaxNoiseCarriers + 1, 1);
    CHECK(segmentedReading(sums, counts).noise.empty());
    sums.pop_back();
    counts.pop_back();
    CHECK(segmentedReading(sums, counts).noise.size() == kMaxNoiseCarriers);
}

}  // namespace ultra::phy
