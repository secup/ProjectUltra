#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "check.hpp"
#include "phy/soft_bits.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

constexpr std::size_t kBits = 4;
constexpr std::size_t kHypotheses = 16;
constexpr float kCertain = std::numeric_limits<float>::infinity();

// Test data: hypothesis h carries the bits of the Gray code's inverse of h (16-FSK's labelling),
// so a label differs from its index and a demapper that read one for the other fails.
constexpr std::array<std::size_t, kHypotheses> kLabels = [] {
    std::array<std::size_t, kHypotheses> labels{};
    for (std::size_t value = 0; value < labels.size(); ++value)
        labels[value ^ (value >> 1)] = value;
    return labels;
}();

struct Group {
    std::vector<double> metric;
    std::vector<float> prior;
};

// A group of random hypothesis log-likelihoods (a few nats apart, as a symbol near the floor) and
// random priors on its bits, some strong.
Group randomGroup(sim::Random& random) {
    Group group;
    for (std::size_t h = 0; h < kHypotheses; ++h)
        group.metric.push_back(3.0 * random.gaussian());
    for (std::size_t b = 0; b < kBits; ++b)
        group.prior.push_back(static_cast<float>(4.0 * random.gaussian()));
    return group;
}

std::vector<float> extrinsic(const Group& group) {
    std::vector<float> llrs(kBits);
    marginalise(group.metric, kLabels, group.prior, llrs);
    return llrs;
}

bool labelBit(std::size_t label, std::size_t bit) {
    return ((label >> (kBits - 1 - bit)) & 1U) != 0;
}

// A bit's posterior LLR by brute force, sharing no code with phy (an oracle): every hypothesis
// weighed by its likelihood and the prior probability of all its bits, the bit's own included.
double posterior(const Group& group, std::size_t bit) {
    double zero = 0.0;
    double one = 0.0;
    for (std::size_t h = 0; h < kHypotheses; ++h) {
        double weight = std::exp(group.metric[h]);
        for (std::size_t b = 0; b < kBits; ++b) {
            const double p0 = 1.0 / (1.0 + std::exp(-static_cast<double>(group.prior[b])));
            weight *= labelBit(kLabels[h], b) ? 1.0 - p0 : p0;
        }
        (labelBit(kLabels[h], bit) ? one : zero) += weight;
    }
    return std::log(zero / one);
}

}  // namespace

// A bit's extrinsic LLR plus its own prior is its exact posterior: the demapper weighs every
// hypothesis by the prior of the other bits (Bayes), and leaves the bit's own prior out.
ULTRA_TEST(extrinsicPlusOwnPriorIsTheExactPosterior) {
    sim::Random random(31);
    for (int trial = 0; trial < 200; ++trial) {
        const Group group = randomGroup(random);
        const std::vector<float> llrs = extrinsic(group);
        for (std::size_t b = 0; b < kBits; ++b) {
            const double expected = posterior(group, b);
            CHECK_NEAR(llrs[b] + group.prior[b], expected, 1e-4 * (1.0 + std::abs(expected)));
        }
    }
}

// A bit's own prior never comes back to it, and the other bits' priors move it.
ULTRA_TEST(aBitsOwnPriorNeverComesBackToIt) {
    sim::Random random(32);
    for (int trial = 0; trial < 50; ++trial) {
        Group group = randomGroup(random);
        const std::vector<float> before = extrinsic(group);
        group.prior[1] += 10.0F;
        const std::vector<float> after = extrinsic(group);
        CHECK(after[1] == before[1]);
        CHECK(after[0] != before[0] || after[2] != before[2] || after[3] != before[3]);
    }
}

// No prior reads as the soft bits; a group of one bit reads as them whatever its prior, exactly:
// it has no other bits to learn from.
ULTRA_TEST(noPriorOrOneBitReadsAsTheSoftBits) {
    sim::Random random(33);
    const Group group = randomGroup(random);
    std::vector<float> plain(kBits);
    marginalise(group.metric, kLabels, plain);
    std::vector<float> zero_prior(kBits);
    marginalise(group.metric, kLabels, std::vector<float>(kBits, 0.0F), zero_prior);
    for (std::size_t b = 0; b < kBits; ++b)
        CHECK_NEAR(zero_prior[b], plain[b], 1e-5 * (1.0 + std::abs(plain[b])));
    constexpr std::array<std::size_t, 2> kOneBit{0, 1};
    const std::array<double, 2> metric{0.7, -1.9};
    std::array<float, 1> alone{};
    marginalise(metric, kOneBit, alone);
    std::array<float, 1> informed{};
    marginalise(metric, kOneBit, std::array<float, 1>{25.0F}, informed);
    CHECK(informed[0] == alone[0]);
}

// Certain bits (infinite priors, as known bits come back from the decoder) leave each other bit
// the likelihood ratio of the two hypotheses they allow: finite, never inf - inf.
ULTRA_TEST(certainBitsLeaveTheTwoHypothesesTheyAllow) {
    sim::Random random(34);
    Group group = randomGroup(random);
    group.prior = {kCertain, -kCertain, kCertain, 0.0F};  // bits 0, 1, 0, free
    const std::vector<float> llrs = extrinsic(group);
    std::size_t with_zero = kHypotheses;
    std::size_t with_one = kHypotheses;
    for (std::size_t h = 0; h < kHypotheses; ++h) {
        const std::size_t label = kLabels[h];
        if ((label >> 1) == 0b010) (labelBit(label, 3) ? with_one : with_zero) = h;
    }
    CHECK(with_zero < kHypotheses && with_one < kHypotheses);
    if (with_zero < kHypotheses && with_one < kHypotheses)
        CHECK_NEAR(llrs[3], group.metric[with_zero] - group.metric[with_one], 1e-5);
    for (const float llr : llrs)
        CHECK(std::isfinite(llr));
}

// softBits applies the same demapping group by group, each with its own bits' priors.
ULTRA_TEST(softBitsTakeEachGroupsOwnPriors) {
    sim::Random random(35);
    SoftSymbols symbols;
    symbols.reset(kLabels, kBits, 3);
    std::vector<float> prior;
    std::vector<Group> groups;
    for (std::size_t g = 0; g < 3; ++g) {
        groups.push_back(randomGroup(random));
        std::copy(groups.back().metric.begin(), groups.back().metric.end(),
                  symbols.metric.begin() + static_cast<std::ptrdiff_t>(g * kHypotheses));
        prior.insert(prior.end(), groups.back().prior.begin(), groups.back().prior.end());
    }
    std::vector<float> llrs(3 * kBits);
    softBits(symbols, prior, llrs);
    for (std::size_t g = 0; g < 3; ++g) {
        const std::vector<float> alone = extrinsic(groups[g]);
        for (std::size_t b = 0; b < kBits; ++b)
            CHECK(llrs[g * kBits + b] == alone[b]);
    }
}

}  // namespace ultra::phy
