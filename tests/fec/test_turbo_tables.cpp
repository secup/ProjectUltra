#include <algorithm>
#include <array>
#include <cstddef>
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

}  // namespace

// Every code in use, its digest computed by a second program written from fec.md alone: equal
// tables, bit for bit, so two builds decode each other. A changed digest is a new wire version.
ULTRA_TEST(tablesMatchASecondBuild) {
    struct Pin {
        std::size_t info_bits;
        std::size_t air_bits;
        std::uint64_t digest;
    };
    constexpr std::array<Pin, 18> kPins{{
        {56, 240, 0xdc37fb1a79503f45ULL},
        {160, 224, 0x193c305d9a5a5e52ULL},
        {160, 336, 0x551398dcd5f0fdcaULL},
        {160, 648, 0xab9e3cfb3ef9075dULL},
        {160, 656, 0x6d5f020ee00d8a25ULL},
        {320, 1296, 0x0e8f98530d05cd71ULL},
        {480, 1120, 0xf7b7e86a67185ed2ULL},
        {480, 1920, 0x9b75e756fdfef356ULL},
        {480, 2240, 0x64a3f26f38af7a7eULL},
        {1296, 5184, 0x4404d2da288d1be4ULL},
        {2592, 5184, 0x8ea278ba77dddbe3ULL},
        {3456, 5184, 0xb4b97523169709c9ULL},
        {3888, 5184, 0xa8c8d14eb32bc85eULL},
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
