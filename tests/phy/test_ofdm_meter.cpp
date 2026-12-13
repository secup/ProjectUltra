// The per-carrier noise reading from the LTS pair's difference (phy::noisePerCarrier).

#include <cmath>
#include <cstddef>
#include <cstdio>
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

struct Spread {
    std::vector<double> mean_ratio;  // per carrier: the mean of reading / truth
    std::vector<double> variance;    // per carrier: the mean of (reading / truth - 1)^2
};

Spread spreadOver(const std::vector<double>& truth, std::size_t frames, std::uint64_t seed) {
    sim::Random random(seed);
    Spread spread{std::vector<double>(truth.size()), std::vector<double>(truth.size())};
    for (std::size_t f = 0; f < frames; ++f) {
        const std::vector<double> noise = noisePerCarrier(reading(truth, random));
        for (std::size_t k = 0; k < truth.size(); ++k) {
            const double ratio = noise[k] / truth[k];
            spread.mean_ratio[k] += ratio / static_cast<double>(frames);
            spread.variance[k] += (ratio - 1.0) * (ratio - 1.0) / static_cast<double>(frames);
        }
    }
    return spread;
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
}

// Flat noise reads as the whole band's mean: unbiased, and with no more than ~1.3 times the
// variance of that mean (1 / N for N exponential readings), so a per-carrier reading costs nothing
// where the noise is flat. At any level.
ULTRA_TEST(flatNoiseReadsAsTheWholeBand) {
    for (const std::size_t carriers : {std::size_t{59}, std::size_t{21}}) {
        for (const double level : {1e-12, 1e6}) {
            const Spread flat = spreadOver(std::vector<double>(carriers, level), 4000, 7);
            for (std::size_t k = 0; k < carriers; ++k) {
                CHECK(std::abs(flat.mean_ratio[k] - 1.0) < 0.012);
                CHECK(flat.variance[k] < 1.3 / static_cast<double>(carriers));
            }
        }
    }
}

// A step of 10 dB across a quarter of the band (an IF filter's edge, a noisy stretch): away from
// the step each side reads its own noise within 15 %, where one mean over the band would read the
// low side 3 times too high.
ULTRA_TEST(aNoiseStepIsFollowed) {
    for (const std::size_t carriers : {std::size_t{59}, std::size_t{21}}) {
        const std::size_t step_at = carriers / 4;
        std::vector<double> truth(carriers, 1.0);
        for (std::size_t k = 0; k < step_at; ++k)
            truth[k] = 10.0;
        const Spread step = spreadOver(truth, 4000, 9);
        for (std::size_t k = 0; k < carriers; ++k)
            if (k + 3 <= step_at || k >= step_at + 4)
                CHECK(std::abs(step.mean_ratio[k] - 1.0) < 0.15);
    }
}

// A carrier of QRM 30 dB over the noise is read on its own, and its neighbours are not raised.
ULTRA_TEST(aCarrierOfQrmIsReadOnItsOwn) {
    for (const std::size_t carriers : {std::size_t{59}, std::size_t{21}}) {
        std::vector<double> truth(carriers, 1.0);
        const std::size_t qrm = carriers / 2;
        truth[qrm] = 1000.0;
        const Spread spread = spreadOver(truth, 2000, 11);
        for (std::size_t k = 0; k < carriers; ++k) {
            if (std::abs(spread.mean_ratio[k] - 1.0) >= 0.1) std::printf("qrm %zu k %zu mean %.3f var %.3f\n", carriers, k, spread.mean_ratio[k], spread.variance[k]);
            CHECK(std::abs(spread.mean_ratio[k] - 1.0) < (k == qrm ? 0.2 : 0.1));
        }
    }
}

// Digital silence reads zero noise, not NaN.
ULTRA_TEST(silenceReadsZero) {
    LtsReading lts;
    lts.heard = true;
    lts.difference.assign(59, 0.0);
    for (const double noise : noisePerCarrier(lts))
        CHECK(noise == 0.0);
}

}  // namespace ultra::phy
