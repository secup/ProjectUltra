#include <algorithm>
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

ULTRA_TEST(tablesMatchThePortedCode) {
    // The digests the code this module ports pinned for the same (K, N): equal tables, bit for
    // bit, so frames coded by either decode with the other.
    CHECK(buildTurboTables(2592, 5184).digest == 0xf516fdbfdf0b4bdbULL);
    CHECK(buildTurboTables(5216, 7776).digest == 0x5ba9642070558b6cULL);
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
