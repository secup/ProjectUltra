#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "check.hpp"
#include "phy/ofdm.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

// Also exercise the proposed wider prefix and the longest offline prefix.
OfdmGeometry widePrefix(std::size_t samples) {
    OfdmGeometry geometry = kWideOfdm;
    geometry.cp_samples = samples;
    return geometry;
}

bool sameBits(std::span<const float> a, std::span<const float> b) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(), [](float x, float y) {
        return std::bit_cast<std::uint32_t>(x) == std::bit_cast<std::uint32_t>(y);
    });
}

// Independent bounded bodies with exact prefixes, like peak control's output.
std::vector<float> train(const OfdmGeometry& g, std::size_t symbols) {
    sim::Random random(1);
    std::vector<float> samples;
    for (std::size_t j = 0; j < symbols; ++j) {
        std::vector<float> body(g.fft_size);
        for (float& x : body)
            x = static_cast<float>(2.0 * random.uniform() - 1.0);
        const auto prefix = std::span<const float>(body).last(g.cp_samples);
        samples.insert(samples.end(), prefix.begin(), prefix.end());
        samples.insert(samples.end(), body.begin(), body.end());
    }
    return samples;
}

std::vector<float> render(const OfdmGeometry& g, OfdmTaper taper, std::span<const float> raw) {
    // Poison both margins. Neither participates in the sum.
    std::vector<float> samples(taper.before + raw.size() + taper.after,
                               std::numeric_limits<float>::quiet_NaN());
    std::ranges::copy(raw, std::span<float>(samples).subspan(taper.before).begin());
    CHECK(taperOfdmEdges(g, taper, samples));
    return samples;
}

// Reference synthesis by summing independently windowed periodic bodies into a fresh
// buffer. No join indices, no reliance on the copied CP, and a cosine rather than sin².
std::vector<double> synthesis(const OfdmGeometry& g, OfdmTaper taper, std::span<const float> raw) {
    const std::size_t width = taper.before + taper.after;
    const std::size_t stride = symbolSamples(g);
    std::vector<double> sum(raw.size() + width, 0.0);
    const auto rise = [width](std::size_t i) {
        const double x = (static_cast<double>(i) + 0.5) / static_cast<double>(width);
        return 0.5 - 0.5 * std::cos(std::numbers::pi * x);
    };
    for (std::size_t start = 0; start < raw.size(); start += stride) {
        const auto body = raw.subspan(start + g.cp_samples, g.fft_size);
        for (std::size_t i = 0; i < stride + width; ++i) {
            const std::size_t n = (i + 2 * g.fft_size - g.cp_samples - taper.before) % g.fft_size;
            const double w =
                i < width ? rise(i) : (i < stride ? 1.0 : rise(stride + width - 1 - i));
            sum[start + i] += w * body[n];
        }
    }
    return sum;
}

void verifyWindow(const OfdmGeometry& g, OfdmTaper taper, std::span<const float> raw) {
    const auto expected = synthesis(g, taper, raw);
    const auto actual = render(g, taper, raw);
    // Unit-bounded input, complementary weights. Allow one float rounding for each
    // product and one for the sum, including the double trigonometric evaluation.
    constexpr double kError = 3.0 * std::numeric_limits<float>::epsilon();
    for (std::size_t n = 0; n < expected.size(); ++n)
        CHECK_NEAR(actual[n], expected[n], kError);
    std::vector<float> trimmed(raw.begin(), raw.end());
    CHECK(taperOfdmEdges(g, taper, trimmed, OfdmEnds::Trimmed));
    CHECK(sameBits(trimmed, std::span<const float>(actual).subspan(taper.before, raw.size())));
}

}  // namespace

ULTRA_TEST(aZeroTaperIsABitwiseBypass) {
    for (const auto& g : {kWideOfdm, kNarrowOfdm}) {
        auto raw = train(g, 3);
        raw.back() = -0.0F;
        CHECK(sameBits(raw, render(g, {}, raw)));
        auto copy = raw;
        CHECK(taperOfdmEdges(g, {}, copy, OfdmEnds::Trimmed));
        CHECK(sameBits(raw, copy));
    }
}

ULTRA_TEST(theOverlapIsASumOfPeriodicSymbols) {
    for (const auto& g :
         {kWideOfdm, kNarrowOfdm, widePrefix(128), widePrefix(kWideOfdm.fft_size)}) {
        const auto c = g.cp_samples;
        const auto raw = train(g, 4);
        for (const OfdmTaper taper : {OfdmTaper{1, 0},
                                      {0, 1},
                                      {1, 2},
                                      {16, 8},
                                      {0, c},
                                      {c, 0},
                                      {c / 2, c / 2},
                                      {c - 1, 1}}) {
            verifyWindow(g, taper, raw);
            verifyWindow(g, taper, std::span<const float>(raw).first(symbolSamples(g)));
        }
    }
}

namespace {

void verifyJoin(const OfdmGeometry& g, OfdmTaper taper, std::span<const float> raw) {
    const auto both = render(g, taper, raw);
    const std::size_t split = raw.size() / 2;
    auto assembled = render(g, taper, raw.first(split));
    const auto second = render(g, taper, raw.subspan(split));
    assembled.resize(both.size());
    for (std::size_t i = 0; i < second.size(); ++i)
        assembled[split + i] += second[i];
    CHECK(sameBits(both, assembled));
}

// Every split compatible with the current and midpoint windows at the design delay.
void verifySplits(const OfdmGeometry& g, OfdmTaper limit) {
    const auto raw = train(g, 6);
    for (std::size_t l = 0; l <= limit.before; ++l) {
        for (std::size_t r = 0; r <= limit.after; ++r) {
            verifyJoin(g, {l, r}, raw);
        }
    }
}

}  // namespace

ULTRA_TEST(twoCachedMembersAddToTheContinuousTrainBitForBit) {
    verifySplits(widePrefix(96), {0, 0});
    verifySplits(widePrefix(128), {16, 8});
    verifySplits(kNarrowOfdm, {48, 48});
    for (const auto& g : {kWideOfdm, kNarrowOfdm}) {
        const auto raw = train(g, 6);
        verifyJoin(g, {0, g.cp_samples}, raw);
        verifyJoin(g, {g.cp_samples, 0}, raw);
    }
}

namespace {

// Cached pieces are private padded buffers. Align their nominal CP starts on the
// transmitter clock, then add both sides of each join before filtering.
void addPiece(std::span<float> job, std::size_t at, std::span<const float> piece) {
    auto dst = job.subspan(at, piece.size());
    for (std::size_t i = 0; i < piece.size(); ++i)
        dst[i] += piece[i];
}

void verifyDescriptorJoin(bool anchored) {
    constexpr OfdmTaper kTaper{48, 48};
    constexpr std::size_t kWidth = kTaper.before + kTaper.after;
    const auto& g = kNarrowOfdm;
    const auto descriptor = 21 * symbolSamples(g);
    const auto member = 151 * symbolSamples(g);
    CHECK(descriptor == 47'040);
    CHECK(member == 338'240);
    const auto raw = train(g, 21 + 2 * 151);
    const auto all = std::span<const float>(raw);
    const auto continuous = render(g, kTaper, all);
    const auto head = render(g, kTaper, all.first(descriptor));
    const auto first = render(g, kTaper, all.subspan(descriptor, member));
    const auto second = render(g, kTaper, all.last(member));

    // link.md, The burst: a 105600-sample anchor ending in a 4800-sample gap.
    // With no anchor reserve the descriptor's entire lead in the job.
    const std::size_t start = anchored ? 105'600 : kTaper.before;
    const std::size_t offset = start - kTaper.before;
    std::vector<float> job(offset + continuous.size());
    if (anchored) job[start - 4'800 - 1] = 1.0F;
    auto expected = job;
    std::ranges::copy(continuous, std::span<float>(expected).subspan(offset).begin());
    addPiece(job, offset, head);
    addPiece(job, offset + descriptor, first);
    addPiece(job, offset + descriptor + member, second);
    CHECK(sameBits(job, expected));

    const auto join = std::span<const float>(job).subspan(start + 47'040 - kTaper.before, kWidth);
    CHECK(!sameBits(join, std::span<const float>(head).last(kWidth)));
    CHECK(!sameBits(join, std::span<const float>(first).first(kWidth)));
}

}  // namespace

ULTRA_TEST(theDescriptorAndFirstMemberShareAnInternalOverlap) {
    verifyDescriptorJoin(true);
    verifyDescriptorJoin(false);
}

namespace {

void verifyGuard(const OfdmGeometry& g, OfdmTaper taper, std::size_t advance) {
    const auto raw = train(g, 3);
    const auto full = render(g, taper, raw);
    const auto original = std::span<const float>(raw);
    const auto result = std::span<const float>(full).subspan(taper.before, raw.size());
    const auto start = symbolSamples(g);
    const auto body = start + g.cp_samples;
    const auto end = start + symbolSamples(g);
    // At 48 kHz, all individual paths through the design delay of 2 ms. Thus any
    // linear combination of these paths sees the same samples before filtering.
    constexpr auto kDelay = static_cast<std::size_t>(kDesignDelayS * kSampleRateHz);
    for (std::size_t delay = 0; delay <= kDelay; ++delay) {
        const std::size_t first = body - advance - delay;
        CHECK(sameBits(result.subspan(first, g.fft_size), original.subspan(first, g.fft_size)));
    }
    // Verify both limits and the first contaminated sample outside each margin.
    const auto clean = start + taper.after;
    CHECK(sameBits(result.subspan(clean, end - taper.before - clean),
                   original.subspan(clean, end - taper.before - clean)));
    CHECK(result[clean - 1] != original[clean - 1]);
    CHECK(result[end - taper.before] != original[end - taper.before]);
}

}  // namespace

ULTRA_TEST(theOverlapRespectsTheDesignDelayAtBothWindowPlacements) {
    // For a 128-sample CP, 24 at nominal stride and 16 at the midpoint of the
    // guard left by 96 samples. Both placements allow L = 16, R = 8.
    verifyGuard(widePrefix(128), {16, 8}, 24);
    verifyGuard(widePrefix(128), {16, 8}, 16);
    verifyGuard(kNarrowOfdm, {48, 48}, 48);
}

ULTRA_TEST(anInvalidOverlapLeavesEverySampleUntouched) {
    constexpr std::size_t kMax = std::numeric_limits<std::size_t>::max();
    const OfdmGeometry g = kWideOfdm;
    const auto n = symbolSamples(g);
    const auto reject = [](OfdmGeometry geometry, OfdmTaper taper, std::size_t count,
                           OfdmEnds ends = OfdmEnds::Padded) {
        const std::vector<float> raw(count, 1.0F);
        auto copy = raw;
        CHECK(!taperOfdmEdges(geometry, taper, copy, ends));
        CHECK(sameBits(raw, copy));
    };
    reject(g, {}, 0);
    reject(g, {}, n - 1);
    reject(g, {1, 1}, 1);
    reject(g, {1, 1}, 2);
    reject(g, {1, 1}, n + 1);
    reject(g, {1, 1}, n + 3);
    reject(g, {1, 1}, n + 2, OfdmEnds::Trimmed);
    reject(g, {}, n, static_cast<OfdmEnds>(2));
    reject(g, {kMax, 1}, n);
    reject(g, {1, kMax}, n);
    reject(g, {g.cp_samples, 1}, n + g.cp_samples + 1);
    reject(g, {0, g.cp_samples + 1}, n + g.cp_samples + 1);
    reject({}, {}, n);
    reject({kMax, 1, g.carriers}, {1, 0}, n + 1);
    reject({g.fft_size, g.cp_samples, g.carriers + 1}, {1, 1}, n + 2);
    reject(widePrefix(0), {}, g.fft_size);
    reject(widePrefix(g.fft_size + 1), {}, 2 * g.fft_size + 1);
    auto narrow = kNarrowOfdm;
    --narrow.cp_samples;
    reject(narrow, {}, symbolSamples(narrow));
}

}  // namespace ultra::phy
