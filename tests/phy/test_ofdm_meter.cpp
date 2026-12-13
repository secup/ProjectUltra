// The per-carrier noise reading from the LTS pair's difference (phy::noisePerCarrier), on
// synthetic readings: one exponential draw per carrier of the noise each scenario puts there.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include "check.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

// One frame's difference: an exponential reading of mean truth[k] on each carrier.
LtsReading reading(const std::vector<double>& truth, sim::Random& random) {
    LtsReading lts;
    lts.heard = true;
    for (const double mean : truth)
        lts.difference.push_back(-mean * std::log(1.0 - random.uniform()));
    return lts;
}

// Per carrier over many frames: the mean of reading / truth, and the RMS of its error in dB (the
// LLRs' scale error) beside an oracle's, which knows where the noise changes and reads the mean of
// the carriers sharing the carrier's noise.
struct Spread {
    std::vector<double> mean_ratio;
    std::vector<double> rms_db;
    std::vector<double> oracle_rms_db;
};

double oracleReading(const std::vector<double>& truth, const LtsReading& lts, std::size_t k) {
    std::size_t first = k;
    std::size_t last = k + 1;
    while (first > 0 && truth[first - 1] == truth[k])
        --first;
    while (last < truth.size() && truth[last] == truth[k])
        ++last;
    double sum = 0.0;
    for (std::size_t j = first; j < last; ++j)
        sum += lts.difference[j];
    return sum / static_cast<double>(last - first);
}

Spread spreadOver(const std::vector<double>& truth, std::size_t frames, std::uint64_t seed) {
    sim::Random random(seed);
    const std::size_t n = truth.size();
    Spread spread{std::vector<double>(n), std::vector<double>(n), std::vector<double>(n)};
    const auto f = static_cast<double>(frames);
    for (std::size_t frame = 0; frame < frames; ++frame) {
        const LtsReading lts = reading(truth, random);
        const std::vector<double> noise = noisePerCarrier(lts);
        for (std::size_t k = 0; k < n; ++k) {
            spread.mean_ratio[k] += noise[k] / truth[k] / f;
            spread.rms_db[k] += std::pow(10.0 * std::log10(noise[k] / truth[k]), 2) / f;
            spread.oracle_rms_db[k] +=
                std::pow(10.0 * std::log10(oracleReading(truth, lts, k) / truth[k]), 2) / f;
        }
    }
    for (std::size_t k = 0; k < n; ++k) {
        spread.rms_db[k] = std::sqrt(spread.rms_db[k]);
        spread.oracle_rms_db[k] = std::sqrt(spread.oracle_rms_db[k]);
    }
    return spread;
}

constexpr std::size_t kFrames = 4000;
constexpr std::size_t kBands[] = {59, 21};  // wideband and 500 Hz carriers

// A carrier's noise is never read much below its truth (over-confident soft bits, the harmful
// side): its mean reading stays above 0.75 of the truth.
void checkNeverUnderRead(const Spread& spread) {
    for (const double ratio : spread.mean_ratio)
        CHECK(ratio > 0.75);
}

// Flat noise: every carrier's mean reading within 1.2 % of the truth, its dB error within 10 % of
// the whole band's mean's.
void checkReadsAsTheWholeBand(const Spread& flat) {
    for (std::size_t k = 0; k < flat.mean_ratio.size(); ++k) {
        CHECK(std::abs(flat.mean_ratio[k] - 1.0) < 0.012);
        CHECK(flat.rms_db[k] < 1.1 * flat.oracle_rms_db[k]);
    }
}

}  // namespace

// The share law against closed forms: Beta(1, 1) is uniform, Beta(1, b) has CDF 1 - (1 - x)^b,
// Beta(a, a) is symmetric about 1/2.
ULTRA_TEST(theShareLawIsBeta) {
    for (const double x : {0.0, 0.1, 0.5, 0.93, 1.0})
        CHECK(std::abs(shareCdf(1, 2, x) - x) < 1e-12);
    for (const double x : {0.01, 0.2, 0.7})
        CHECK(std::abs(shareCdf(1, 59, x) - (1.0 - std::pow(1.0 - x, 58.0))) < 1e-12);
    CHECK(std::abs(shareCdf(10, 20, 0.5) - 0.5) < 1e-12);
    CHECK(std::abs(shareCdf(3, 21, 0.2) + shareCdf(18, 21, 0.8) - 1.0) < 1e-12);
    // The log law far under the smallest double: Beta(a, 1) has CDF x^a.
    for (const double x : {1e-3, 1e-10, 1e-100})
        CHECK(std::abs(logShareCdf(58, 59, x) / (58.0 * std::log(x)) - 1.0) < 1e-12);
    CHECK(logShareCdf(3, 21, 0.0) == -std::numeric_limits<double>::infinity());
    CHECK(logShareCdf(3, 21, 1.0) == 0.0);
    // Any counts: no reading holds no share, every reading all of it; a NaN share is NaN.
    CHECK(logShareCdf(0, 0, 0.5) == 0.0);
    CHECK(logShareCdf(0, 10, 0.3) == 0.0);
    CHECK(logShareCdf(5, 5, 0.5) == -std::numeric_limits<double>::infinity());
    CHECK(logShareCdf(5, 5, 1.0) == 0.0);
    CHECK(logShareCdf(7, 3, 0.5) == -std::numeric_limits<double>::infinity());
    CHECK(std::isnan(logShareCdf(3, 21, std::numeric_limits<double>::quiet_NaN())));
    CHECK(shareCdf(0, 0, 0.5) == 1.0);
}

// Flat noise reads as the whole band's mean: unbiased, and within 10 % of that mean's dB error, so
// a per-carrier reading costs nothing where the noise is flat (false cuts: 0.075 % of wideband
// frames, 0.12 % at 500 Hz). At any level.
ULTRA_TEST(flatNoiseReadsAsTheWholeBand) {
    for (const std::size_t carriers : kBands) {
        for (const double level : {1e-12, 1e6})
            checkReadsAsTheWholeBand(spreadOver(std::vector<double>(carriers, level), kFrames, 7));
    }
}

// A step of 10 dB across a quarter of the band (a noisy stretch): three carriers or more from the
// step each side reads its own noise within 25 %, where one mean over the band would read the
// quiet side 3 times too high. Measured: wideband within 3 %; at 500 Hz the noisy side within
// 6 % and the quiet side 15-19 % high on average, as one frame's 5 noisy carriers are not always
// told from noise (high is the harmless side).
ULTRA_TEST(aNoiseStepIsFollowed) {
    for (const std::size_t carriers : kBands) {
        const std::size_t step_at = carriers / 4;
        std::vector<double> truth(carriers, 1.0);
        std::fill(truth.begin(), truth.begin() + static_cast<std::ptrdiff_t>(step_at), 10.0);
        const Spread step = spreadOver(truth, kFrames, 9);
        for (std::size_t k = 0; k < carriers; ++k)
            if (k + 3 <= step_at || k >= step_at + 4)
                CHECK(std::abs(step.mean_ratio[k] - 1.0) < 0.25);
        checkNeverUnderRead(step);
    }
}

// A carrier of QRM 30 dB over the noise is read on its own (within 20 %), the band two carriers
// or more from it within 10 %; its neighbours may read high, never low.
ULTRA_TEST(aCarrierOfQrmIsReadOnItsOwn) {
    for (const std::size_t carriers : kBands) {
        std::vector<double> truth(carriers, 1.0);
        const std::size_t qrm = carriers / 2;
        truth[qrm] = 1000.0;
        const Spread spread = spreadOver(truth, kFrames, 11);
        CHECK(std::abs(spread.mean_ratio[qrm] - 1.0) < 0.2);
        for (std::size_t k = 0; k < carriers; ++k)
            if (k + 2 <= qrm || k >= qrm + 2) CHECK(std::abs(spread.mean_ratio[k] - 1.0) < 0.1);
        checkNeverUnderRead(spread);
    }
}

// An IF filter's stopbands at both ends of the band (four carriers each, 40 dB down): the passband
// two carriers or more from them reads its noise within 10 %, the stopbands theirs within 0.5 dB
// of the oracle's RMS error (a frame that cuts a stopband one carrier wide reads one stopband
// carrier 37 dB high: harmless, and rare - 0.03 % at 500 Hz - but it rules the mean ratio).
ULTRA_TEST(aFiltersStopbandsAreReadOnTheirOwn) {
    for (const std::size_t carriers : kBands) {
        std::vector<double> truth(carriers, 1.0);
        for (std::size_t k = 0; k < 4; ++k) {
            truth[k] = 1e-4;
            truth[carriers - 1 - k] = 1e-4;
        }
        const Spread spread = spreadOver(truth, kFrames, 13);
        for (std::size_t k = 0; k < carriers; ++k) {
            if (k < 4 || k >= carriers - 4)
                CHECK(spread.rms_db[k] < spread.oracle_rms_db[k] + 0.5);
            else if (k >= 6 && k + 6 < carriers)
                CHECK(std::abs(spread.mean_ratio[k] - 1.0) < 0.1);
        }
        checkNeverUnderRead(spread);
    }
}

// A deep step at the top of the band (a quarter 30 dB up: a filter's skirt seen from its
// passband, a noisy stretch): every carrier three or more from the step reads its noise within
// 10 %, the band's edge too. (Its dB error is not the oracle's: in 0.3 % of frames the edge's one
// reading is so low - 1 where the step reads 1000 - that the quiet side explains it better, which
// no reading of one draw a carrier can tell; the residuals' several draws can.)
ULTRA_TEST(aDeepStepIsFollowedToTheBandsEdge) {
    for (const std::size_t carriers : kBands) {
        const std::size_t step_at = carriers - carriers / 4;
        std::vector<double> truth(carriers, 1.0);
        std::fill(truth.begin() + static_cast<std::ptrdiff_t>(step_at), truth.end(), 1000.0);
        const Spread spread = spreadOver(truth, kFrames, 15);
        for (std::size_t k = 0; k < carriers; ++k)
            if (k + 3 <= step_at || k >= step_at + 3)
                CHECK(std::abs(spread.mean_ratio[k] - 1.0) < 0.1);
        checkNeverUnderRead(spread);
    }
}

// A 40 dB step at the top of the band whose edge carrier reads 9 to 15 (the band 1, the step
// 1e4): the step explains that reading better than the band does, by more than an inner run's
// smaller allowance, so the edge reads with the step. Both tails of the share are summed where
// they are small: a tail taken as 1 - CDF rounds to 0 under 1e-16, and then the run ending one
// carrier short of the edge won by rounding and read the edge on its own, 30 dB low.
ULTRA_TEST(aDeepStepsEdgeStaysWithTheStep) {
    for (const std::size_t carriers : kBands) {
        const std::size_t step_at = carriers - carriers / 4;
        for (const double edge : {9.0, 12.0, 15.0}) {
            LtsReading lts;
            lts.heard = true;
            for (std::size_t k = 0; k < carriers; ++k)
                lts.difference.push_back(k < step_at ? 1.0 : 1e4);
            lts.difference.back() = edge;
            const std::vector<double> noise = noisePerCarrier(lts);
            CHECK(noise.size() == carriers);
            CHECK(noise.back() > 1000.0);
            CHECK(std::abs(noise.front() - 1.0) < 1e-12);
        }
    }
}

namespace {

// 59 carriers reading exactly 1, one of them `reading` instead.
std::vector<double> oneCarrierApart(std::size_t carrier, double reading) {
    LtsReading lts;
    lts.heard = true;
    lts.difference.assign(59, 1.0);
    lts.difference[carrier] = reading;
    return noisePerCarrier(lts);
}

// Whether the band read one pooled mean (the sum over 59) or the carrier apart, the rest at 1:
// exactly 59 finite readings, each within 1e-12 of its value (a NaN or an empty reading is
// neither).
bool readsAs(const std::vector<double>& noise, std::size_t carrier, double reading, bool pooled) {
    if (noise.size() != 59) return false;
    const double mean = (58.0 + reading) / 59.0;
    for (std::size_t k = 0; k < noise.size(); ++k) {
        const double want = pooled ? mean : (k == carrier ? reading : 1.0);
        if (!std::isfinite(noise[k]) || !(std::abs(noise[k] / want - 1.0) <= 1e-12)) return false;
    }
    return true;
}

bool pooled(std::size_t carrier, double reading) {
    return readsAs(oneCarrierApart(carrier, reading), carrier, reading, true);
}

bool apart(std::size_t carrier, double reading) {
    return readsAs(oneCarrierApart(carrier, reading), carrier, reading, false);
}

}  // namespace

// One carrier's resolution at 59 carriers, on exact readings. Inside the band a carrier is an
// inner run (allowance 0.00135 / (58 x 57) = 4.08e-7): cut out above 58 (a^(-1/58) - 1) =
// 16.745 times the rest (12.24 dB); at either edge a split (0.00135 / 2 / 58 = 1.16e-5): above
// 12.550 (10.99 dB). Below that it is pooled, and the signs differ (the inverse noise the soft bits
// use; their real denominator also holds distortion, the estimate's error and the floor): the
// noisy carrier is read low - 10 read as 1.15, its soft bits over-confident by 9.4 dB - the rest
// high, under-confident by 0.6 dB. A notch's share has a lower tail of about its reading over
// the rest's mean, so it is cut only when that falls under the allowance: a 40 dB notch (mean
// 1e-4) whose one exponential draw is under 4.08e-3 of its mean inside the band (0.41 % of
// frames), 0.116 at an edge (11 %), with fixed neighbours. Pooled, the notch is read high
// (under-confident) and the rest 1.7 % low (over-confident by 0.07 dB). Each value read to
// 1e-12; each cutoff bracketed 0.5 % either side, at both edges.
ULTRA_TEST(oneCarriersResolution) {
    constexpr double kBelow = 0.995;
    constexpr double kAbove = 1.005;
    constexpr double kInnerSpike = 16.745084;
    constexpr double kEdgeSpike = 12.550338;
    constexpr double kInnerNotch = 4.083485e-7;
    constexpr double kEdgeNotch = 1.163800e-5;
    const std::size_t inside = 29;
    CHECK(pooled(inside, 10.0));
    CHECK(pooled(inside, kInnerSpike * kBelow));
    CHECK(apart(inside, kInnerSpike * kAbove));
    CHECK(pooled(inside, 1e-4));
    CHECK(pooled(inside, kInnerNotch * kAbove));
    CHECK(apart(inside, kInnerNotch * kBelow));
    for (const std::size_t edge : {std::size_t{0}, std::size_t{58}}) {
        CHECK(pooled(edge, kEdgeSpike * kBelow));
        CHECK(apart(edge, kEdgeSpike * kAbove));
        CHECK(pooled(edge, 1e-4));
        CHECK(pooled(edge, kEdgeNotch * kAbove));
        CHECK(apart(edge, kEdgeNotch * kBelow));
    }
    // The predicates themselves: an empty reading and a NaN are neither.
    CHECK(!readsAs({}, inside, 10.0, true) && !readsAs({}, inside, 10.0, false));
    std::vector<double> nan_reading(59, 1.0);
    nan_reading[inside] = std::numeric_limits<double>::quiet_NaN();
    CHECK(!readsAs(nan_reading, inside, 18.0, false));
}

// Digital silence reads zero noise, not NaN: 59 zeros, every one read.
ULTRA_TEST(silenceReadsZero) {
    LtsReading lts;
    lts.heard = true;
    lts.difference.assign(59, 0.0);
    const std::vector<double> noise = noisePerCarrier(lts);
    CHECK(noise.size() == 59);
    for (const double n : noise)
        CHECK(n == 0.0);
}

// A reading noise cannot come from gives no reading (empty), in a release build as in a debug one
// and in bounded time: an unheard pair; one reading +infinity, NaN or negative; a sum past the
// largest double. A part of zeros among noise, and readings at the extremes of the doubles, are
// read.
ULTRA_ISOLATED_TEST(aMalformedDifferenceGivesNoReading) {
    const auto read = [](bool heard, std::vector<double> difference) {
        LtsReading lts;
        lts.heard = heard;
        lts.difference = std::move(difference);
        return noisePerCarrier(lts);
    };
    const std::vector<double> band(21, 1.0);
    CHECK(read(false, band).empty());
    CHECK(read(true, {}).empty());
    for (const double bad : {std::numeric_limits<double>::infinity(),
                             std::numeric_limits<double>::quiet_NaN(), -1.0, -0.0 - 1e-300}) {
        for (const std::size_t at : {std::size_t{0}, std::size_t{10}, std::size_t{20}}) {
            std::vector<double> broken = band;
            broken[at] = bad;
            CHECK(read(true, broken).empty());
        }
    }
    CHECK(read(true, std::vector<double>(59, 0.6 * std::numeric_limits<double>::max())).empty());
    std::vector<double> holed = band;
    std::fill(holed.begin() + 5, holed.begin() + 9, 0.0);
    const std::vector<double> holes = read(true, holed);
    CHECK(holes.size() == 21);
    for (std::size_t k = 0; k < holes.size(); ++k)
        CHECK(std::isfinite(holes[k]) && holes[k] >= 0.0);
    for (const double extreme :
         {std::numeric_limits<double>::denorm_min(), std::numeric_limits<double>::max() / 100.0}) {
        const std::vector<double> noise = read(true, std::vector<double>(59, extreme));
        CHECK(noise.size() == 59);
        for (const double n : noise)
            CHECK(std::abs(n / extreme - 1.0) < 1e-12);
    }
}

}  // namespace ultra::phy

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

}  // namespace

// Several readings a carrier (the pilots' residuals: 6-8 a carrier wideband) are segmented by
// their counts: flat noise reads the band's mean, false cuts rare; a 5 dB step on a quarter of
// the band, which one reading a carrier cannot resolve, is followed from 3 carriers off it; a
// known part is taken out of each piece's mean.
ULTRA_TEST(severalReadingsACarrierAreSegmentedByTheirCounts) {
    constexpr std::size_t kReadings = 7;
    constexpr std::size_t kTrials = 1000;
    sim::Random random(11);
    const std::vector<std::size_t> counts(59, kReadings);
    std::size_t cut = 0;
    double flat_mean = 0.0;
    for (std::size_t t = 0; t < kTrials; ++t) {
        const std::vector<double> noise =
            segmentedNoise(summedReadings(std::vector<double>(59, 1.0), kReadings, random), counts);
        CHECK(noise.size() == 59);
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
            segmentedNoise(summedReadings(step, kReadings, random), counts);
        for (std::size_t k = 0; k < 59; ++k)
            ratio[k] += noise[k] / step[k] / static_cast<double>(kTrials);
    }
    for (std::size_t k = 0; k < 59; ++k)
        if (k + 3 <= 44 || k >= 47) CHECK(std::abs(ratio[k] - 1.0) < 0.05);
    // The known part: 0.4 of each reading's mean known, the rest read; never below 0.
    const std::vector<double> known(59, 0.4 * kReadings);
    const std::vector<double> sums(59, 1.0 * kReadings);
    for (const double n : segmentedNoise(sums, counts, known))
        CHECK(std::abs(n - 0.6) < 1e-12);
    for (const double n : segmentedNoise(sums, counts, std::vector<double>(59, 2.0 * kReadings)))
        CHECK(n == 0.0);
    CHECK(segmentedNoise(sums, std::vector<std::size_t>(59, 0)).empty());
    CHECK(segmentedNoise(sums, std::vector<std::size_t>(58, kReadings)).empty());
    CHECK(segmentedNoise(sums, counts, std::vector<double>(59, -1.0)).empty());
}

}  // namespace ultra::phy
