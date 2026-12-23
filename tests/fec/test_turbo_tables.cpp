#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <numeric>
#include <vector>

#include "check.hpp"
#include "fec/turbo_tables.hpp"

namespace ultra::fec {

namespace {

// The short control frame's information block.
constexpr std::size_t kShortBits = 160;

// Whether every value in [0, n) appears exactly once.
bool isPermutation(const std::vector<std::uint32_t>& values, std::size_t n) {
    std::vector<int> seen(n, 0);
    for (const std::uint32_t v : values) {
        if (v >= n || seen[v]++ > 0) return false;
    }
    return values.size() == n;
}

// How many air bits carry each decoder slot.
std::vector<int> slotCounts(const TurboTables& tables) {
    std::vector<int> counts(3 * tables.info_bits + kTailBits, 0);
    for (const std::uint32_t slot : tables.air_slot)
        ++counts[slot];
    return counts;
}

// Whether |pi(i) - pi(j)| >= S whenever 0 < j - i < S.
bool holdsSpread(const std::vector<std::uint32_t>& pi, std::size_t spread) {
    for (std::size_t i = 0; i < pi.size(); ++i) {
        for (std::size_t j = i + 1; j < std::min(pi.size(), i + spread); ++j) {
            const std::size_t gap = pi[i] > pi[j] ? pi[i] - pi[j] : pi[j] - pi[i];
            if (gap < spread) return false;
        }
    }
    return true;
}

// Whether two places a multiple of 7 apart have values that step a multiple of 7 to the values of
// two OTHER places a multiple of 7 apart, the four distances together up to `steps` sevens.
bool holdsChain(const std::vector<std::uint32_t>& pi, int steps) {
    const int k = static_cast<int>(pi.size());
    const auto at = [](const std::vector<int>& v, int i) { return v[static_cast<std::size_t>(i)]; };
    const std::vector<int> value(pi.begin(), pi.end());
    std::vector<int> place(pi.size());
    for (int i = 0; i < k; ++i)
        place[static_cast<std::size_t>(at(value, i))] = i;
    const auto crossed = [&](int i, int j, int left) {  // `left` sevens for the other three
        for (int b = -left; b <= left; ++b)
            for (int d = -left; d <= left; ++d) {
                const int v = at(value, i) + 7 * b;
                const int w = at(value, j) + 7 * d;
                if (b == 0 || d == 0 || std::min(v, w) < 0 || std::max(v, w) >= k) continue;
                const int p = at(place, v);
                const int q = at(place, w);
                if (p == j || q == i) continue;  // the first pair again, not a second one
                const int gap = std::abs(p - q);
                const int c = left - std::abs(b) - std::abs(d);
                if (gap > 0 && gap % 7 == 0 && gap / 7 <= c) return true;
            }
        return false;
    };
    for (int a = 1; a < steps; ++a)
        for (int i = 0; i + 7 * a < k; ++i)
            if (crossed(i, i + 7 * a, steps - a)) return true;
    return false;
}

}  // namespace

// Every code in use, its digest computed by a second program written apart from this one: equal
// tables, bit for bit, so two builds decode each other. A changed digest is a new wire version.
ULTRA_TEST(tablesMatchASecondBuild) {
    struct Pin {
        std::size_t info_bits;
        std::size_t air_bits;
        std::uint64_t digest;
    };
    constexpr std::array<Pin, 21> kPins{{
        {56, 240, 0xdc37fb1a79503f45ULL},
        {160, 224, 0x193c305d9a5a5e52ULL},
        {160, 336, 0x551398dcd5f0fdcaULL},
        {160, 648, 0xab9e3cfb3ef9075dULL},
        {160, 656, 0x6d5f020ee00d8a25ULL},
        {160, 672, 0x5b7f9bf9f2ce73d1ULL},
        {320, 1296, 0x0e8f98530d05cd71ULL},
        {320, 1344, 0xc49ec432500ca374ULL},
        {480, 1120, 0xf7b7e86a67185ed2ULL},
        {480, 1920, 0x9b75e756fdfef356ULL},
        {480, 2240, 0x64a3f26f38af7a7eULL},
        {1296, 5184, 0x4404d2da288d1be4ULL},
        {2592, 5184, 0x8ea278ba77dddbe3ULL},
        {3456, 5184, 0xb4b97523169709c9ULL},
        {3888, 5184, 0xa8c8d14eb32bc85eULL},
        {5216, 7776, 0x9f7bcb7bc47ba638ULL},  // not in the table: searched
        {5184, 7776, 0xeabaf8cdc28845aeULL},
        {6912, 10368, 0xae35e6c5376074bdULL},
        {8640, 12960, 0x064f322e843edf12ULL},
        {10368, 15552, 0x26a9dc0d754c411cULL},
        {11664, 15552, 0x54eb76a62d157d18ULL},
    }};
    for (const Pin& pin : kPins)
        CHECK(buildTurboTables(pin.info_bits, pin.air_bits).digest == pin.digest);
    CHECK(buildTurboTables(7776, 10368).digest == 0xa06523ce8e1ca2d7ULL);
}

// No pair of input ones 7m apart may land 7n apart with m + n up to 12: each encoder returns to
// state zero on it, and the word is light in both parities. Nor may one bit sit near both ends.
ULTRA_TEST(interleaverRefusesShortWords) {
    for (const std::size_t k : {std::size_t{160}, std::size_t{480}, std::size_t{1296},
                                std::size_t{5216}, std::size_t{11664}}) {
        const std::vector<std::uint32_t> pi = buildTurboTables(k, 2 * k + 16).interleaver;
        CHECK(isPermutation(pi, k));
        std::size_t short_pairs = 0;
        for (std::size_t m = 1; m < 12; ++m)
            for (std::size_t i = 0; i + 7 * m < k; ++i) {
                const std::size_t gap =
                    pi[i] > pi[i + 7 * m] ? pi[i] - pi[i + 7 * m] : pi[i + 7 * m] - pi[i];
                short_pairs += gap % 7 == 0 && gap / 7 + m <= 12 ? 1 : 0;
            }
        CHECK(short_pairs == 0);
        std::size_t ends = 0;
        while ((ends + 1) * (ends + 1) <= k / 2)
            ++ends;
        for (std::size_t back = 1; back < ends; ++back)
            CHECK(pi[k - back] < k - (ends - back));
    }
}

// The search itself: four places of a small block that make one chain, and blocks without any.
ULTRA_TEST(theChainSearchNeedsFourPlaces) {
    std::vector<std::uint32_t> pi(32);
    std::iota(pi.begin(), pi.end(), 0U);
    CHECK(!holdsChain(pi, 4));  // pairs of neighbours seven apart step onto each other alone
    // Places 0 and 7, 3 and 10: values 0 and 10, 7 and 17.
    std::swap(pi[3], pi[7]);
    std::swap(pi[7], pi[10]);
    CHECK(pi[0] == 0 && pi[3] == 7 && pi[7] == 10);
    std::swap(pi[10], pi[17]);
    CHECK(pi[10] == 17);
    CHECK(holdsChain(pi, 4));
    CHECK(!holdsChain(pi, 3));
}

// The tables' range, whole bytes or not.
ULTRA_TEST(tablesExistInTheRateMatchingRange) {
    constexpr std::size_t kMost = std::numeric_limits<std::size_t>::max();
    CHECK(!hasTurboTables(0, 12) && hasTurboTables(1, 13));
    CHECK(!hasTurboTables(161, 172) && hasTurboTables(161, 173));
    CHECK(hasTurboTables(161, 978) && !hasTurboTables(161, 979));
    CHECK(hasTurboTables(65'536, 65'548) && !hasTurboTables(65'537, 131'088));
    CHECK(!hasTurboTables(65'544, 131'104) && !hasTurboTables(kMost, kMost));
}

// No chain within the block's steps: a pair of places a multiple of 7 apart, both values stepped a
// multiple of 7, and those values' own places again a multiple of 7 apart.
ULTRA_TEST(interleaverRefusesShortChains) {
    struct Block {
        std::size_t info_bits;
        int steps;
    };
    constexpr std::array<Block, 14> kBlocks{{{56, 5},
                                             {160, 4},
                                             {320, 5},
                                             {480, 7},
                                             {1296, 8},
                                             {2592, 10},
                                             {3456, 11},
                                             {3888, 11},
                                             {5184, 12},
                                             {6912, 12},
                                             {7776, 12},
                                             {8640, 12},
                                             {10368, 12},
                                             {11664, 12}}};
    for (const Block& block : kBlocks) {
        const std::vector<std::uint32_t> pi =
            buildTurboTables(block.info_bits, 2 * block.info_bits + 16).interleaver;
        CHECK(isPermutation(pi, block.info_bits));
        CHECK(!holdsChain(pi, block.steps));
        CHECK(holdsChain(pi, 3 * block.steps));  // and the search does find one
    }
}

// Any other valid block still builds, down to one byte.
ULTRA_TEST(everyBlockHasAnInterleaver) {
    for (std::size_t k = 8; k <= 1024; k += 8)
        CHECK(isPermutation(buildTurboTables(k, 3 * k + 16).interleaver, k));
}

ULTRA_TEST(interleaverIsSRandom) {
    for (const std::size_t k : {std::size_t{160}, std::size_t{320}, std::size_t{2592}}) {
        const TurboTables tables = buildTurboTables(k, 2 * k + 16);
        CHECK(isPermutation(tables.interleaver, k));
        // The spread reaches at least 0.4 of the covering bound isqrt(K / 2).
        std::size_t s0 = 0;
        while ((s0 + 1) * (s0 + 1) <= k / 2)
            ++s0;
        CHECK(tables.spread * 5 >= s0 * 2);
        CHECK(holdsSpread(tables.interleaver, tables.spread));
    }
}

ULTRA_TEST(rateMatchingSendsEachStreamAsDesigned) {
    // Punctured (rate 1/2 of a 160-bit block), unpunctured (rate 1/3), repeated (648 bits: the
    // short control frame) and at the repetition limit 6K + 12.
    for (const std::size_t n :
         {std::size_t{336}, std::size_t{492}, std::size_t{648}, std::size_t{972}}) {
        const TurboTables tables = buildTurboTables(kShortBits, n);
        CHECK(tables.air_slot.size() == n);
        const std::vector<int> counts = slotCounts(tables);
        int sent_once = 0;
        for (std::size_t slot = 0; slot < 3 * kShortBits; ++slot)
            sent_once += counts[slot] >= 1 ? 1 : 0;
        // Every systematic bit and tail bit goes, parity fills the rest, repeats only past 1/3.
        for (std::size_t slot = 0; slot < kShortBits; ++slot)
            CHECK(counts[slot] >= 1);
        for (std::size_t t = 0; t < kTailBits; ++t)
            CHECK(counts[3 * kShortBits + t] == 1);
        CHECK(static_cast<std::size_t>(sent_once) ==
              std::min<std::size_t>(n - kTailBits, 3 * kShortBits));
    }
}

ULTRA_TEST(tablesAreDeterministic) {
    CHECK(buildTurboTables(320, 1296).digest == buildTurboTables(320, 1296).digest);
    CHECK(buildTurboTables(320, 1296).digest != buildTurboTables(320, 1304).digest);
}

}  // namespace ultra::fec
