#include "fec/turbo_tables.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <numeric>
#include <optional>
#include <utility>

#include "base/fnv1a.hpp"
#include "base/splitmix64.hpp"

namespace ultra::fec {

namespace {

using Slots = std::vector<std::uint32_t>;

// Domain tags keep the generators independent of each other (ASCII "TURBPI01", "TURBCH01").
constexpr std::uint64_t kDomainInterleaver = 0x5455524250493031ULL;
constexpr std::uint64_t kDomainChannel = 0x5455524243483031ULL;

// The constituent encoders' period: input ones a multiple of it apart return an encoder to state
// zero, so a word of such pairs is short in both encoders' parity.
constexpr int kPeriod = 7;

// What an interleaver may not hold. Steps are multiples of kPeriod.
struct Rules {
    int pair_steps;   // no pair m steps apart whose places are n apart, m + n up to this
    int chain_steps;  // no two pairs in one encoder that are two pairs in the other, all four
                      // distances together up to this
    bool ends;        // no bit near both encoders' ends, where the tails cut its parity short
};

// The blocks in use: the draw found for each, over spreads and attempts, whose lightest short word
// is heaviest at the block's code rates (fec.md, The interleaver). One draw builds each.
struct KnownDraw {
    std::size_t info_bits;
    Rules rules;
    int spread;
    std::uint64_t attempt;
};
constexpr std::array<KnownDraw, 14> kKnownDraws{{
    {56, {6, 5, true}, 3, 4},
    {160, {12, 4, true}, 4, 26},
    {320, {12, 5, true}, 8, 52},
    {480, {12, 7, true}, 10, 170},
    {1296, {12, 8, true}, 14, 11},
    {2592, {12, 10, true}, 17, 12},
    {3456, {12, 11, true}, 16, 6},
    {3888, {12, 11, true}, 18, 8},
    {5184, {12, 12, true}, 21, 10},
    {6912, {12, 12, true}, 23, 7},
    {7776, {12, 12, true}, 25, 2},
    {8640, {12, 12, true}, 31, 14},
    {10368, {12, 12, true}, 36, 9},
    {11664, {12, 12, true}, 33, 3},
}};

// Any other block: the strongest of these that a greedy draw completes. Attempts per spread, since
// a draw near its limit fails on some shuffles and succeeds on others.
constexpr std::array<Rules, 4> kFallbackRules{{{12, 4, true}, {12, 0, true}, {6, 0, true}, {}}};
constexpr std::uint64_t kDrawAttempts = 16;

std::uint64_t seedFor(std::uint64_t domain, std::uint64_t a, std::uint64_t b, std::uint64_t c) {
    std::uint64_t state =
        domain ^ (a * 0x9E3779B97F4A7C15ULL) ^ (b << 32) ^ (c << 48) ^ (c * 0xD1B54A32D192ED03ULL);
    splitmix64Next(state);
    return state;
}

// An unbiased integer in [0, n), by rejection.
std::uint32_t below(std::uint64_t& state, std::uint32_t n) {
    const std::uint64_t limit = UINT64_MAX - (UINT64_MAX % n);
    std::uint64_t x = splitmix64Next(state);
    while (x >= limit)
        x = splitmix64Next(state);
    return static_cast<std::uint32_t>(x % n);
}

void shuffle(Slots& values, std::uint64_t& state) {
    for (std::size_t i = values.size(); i > 1; --i) {
        std::swap(values[i - 1], values[below(state, static_cast<std::uint32_t>(i))]);
    }
}

Slots identity(std::size_t n) {
    Slots values(n);
    std::iota(values.begin(), values.end(), 0U);
    return values;
}

std::size_t isqrt(std::size_t v) {
    std::size_t r = 0;
    while ((r + 1) * (r + 1) <= v)
        ++r;
    return r;
}

// A closed chain of two pairs in each encoder, as signed distances: from a place p to p + first,
// from its value to that value + in_values, from that value's place to that place + back, and from
// the value there to the value p may not take.
struct Chain {
    int first;
    int in_values;
    int back;
    int last;
};

std::vector<Chain> chainsUpTo(int steps) {
    std::vector<Chain> chains;
    for (int a = 1; a <= steps - 3; ++a)
        for (int b = 1; a + b <= steps - 2; ++b)
            for (int c = 1; a + b + c <= steps - 1; ++c)
                for (int d = 1; a + b + c + d <= steps; ++d)
                    for (unsigned sign = 0; sign < 8; ++sign)
                        chains.push_back({kPeriod * a,
                                          (sign & 1U) != 0 ? -kPeriod * b : kPeriod * b,
                                          (sign & 2U) != 0 ? -kPeriod * c : kPeriod * c,
                                          (sign & 4U) != 0 ? -kPeriod * d : kPeriod * d});
    return chains;
}

// One greedy S-random draw, |pi(i) - pi(j)| >= S whenever 0 < i - j < S, under the rules. It fills
// the places from the block's end, where the ends rule leaves the fewest values.
class GreedyDraw {
   public:
    GreedyDraw(std::size_t k, const Rules& rules, int spread)
        : k_(static_cast<int>(k)),
          ends_(rules.ends ? static_cast<int>(isqrt(k / 2)) : 0),
          rules_(rules),
          spread_(spread),
          chains_(chainsUpTo(rules.chain_steps)) {}

    std::optional<Slots> run(std::uint64_t state) {
        const auto k = static_cast<std::size_t>(k_);
        Slots pool = identity(k);
        shuffle(pool, state);
        value_.assign(k, kNone);
        place_.assign(k, kNone);
        refused_at_.assign(k, kNone);
        for (int p = k_ - 1; p >= 0; --p) {
            refuse(p);
            const auto pick =
                std::ranges::find_if(pool, [&](std::uint32_t v) { return refused_at_[v] != p; });
            if (pick == pool.end()) return std::nullopt;
            const auto value = static_cast<int>(*pick);
            *pick = pool.back();
            pool.pop_back();
            value_[at(p)] = value;
            place_[at(value)] = p;
        }
        return Slots(value_.begin(), value_.end());
    }

   private:
    static constexpr int kNone = -1;
    static std::size_t at(int i) { return static_cast<std::size_t>(i); }
    bool inBlock(int i) const { return i >= 0 && i < k_; }

    // Marks every value place `p` may not take.
    void refuse(int p) {
        const auto no = [&](int v) {
            if (inBlock(v)) refused_at_[at(v)] = p;
        };
        for (int q = p + 1; q < std::min(k_, p + spread_); ++q)
            for (int v = value_[at(q)] - spread_ + 1; v < value_[at(q)] + spread_; ++v)
                no(v);
        const int to_end = k_ - p;
        for (int v = k_ - (ends_ - to_end); v < k_ && to_end < ends_; ++v)
            no(v);
        for (int m = 1; m < rules_.pair_steps && p + kPeriod * m < k_; ++m)
            for (int n = 1; m + n <= rules_.pair_steps; ++n)
                for (const int v : {-kPeriod * n, kPeriod * n})
                    no(value_[at(p + kPeriod * m)] + v);
        for (const Chain& chain : chains_)
            if (const auto v = closing(chain, p)) no(*v);
    }

    // The value at `p` that would close the chain, where its other three places are filled.
    std::optional<int> closing(const Chain& chain, int p) const {
        if (!inBlock(p + chain.first)) return std::nullopt;
        const int across = value_[at(p + chain.first)] + chain.in_values;
        if (!inBlock(across) || place_[at(across)] == kNone) return std::nullopt;
        const int back = place_[at(across)] + chain.back;
        if (!inBlock(back) || value_[at(back)] == kNone) return std::nullopt;
        return value_[at(back)] + chain.last;
    }

    int k_;
    int ends_;  // a bit this near one end of the block stays off the same distance of the other's
    Rules rules_;
    int spread_;
    std::vector<Chain> chains_;
    std::vector<int> value_;       // each place's, kNone unfilled
    std::vector<int> place_;       // each value's
    std::vector<int> refused_at_;  // the last place each value was refused at
};

std::optional<Slots> drawn(std::size_t k, const Rules& rules, int spread, std::uint64_t attempt) {
    return GreedyDraw(k, rules, spread)
        .run(seedFor(kDomainInterleaver, k, static_cast<std::uint64_t>(spread), attempt));
}

// The interleaver and its spread. S0 = isqrt(K/2) is the covering bound (the S - 1 window entries
// forbid about 2 S^2 >= K values): a greedy draw completes only near 0.5 S0, so the search starts
// at 0.6 S0 and steps down. S = 1 without rules always succeeds.
Slots buildInterleaver(std::size_t k, std::size_t& spread) {
    const auto known = std::ranges::find(kKnownDraws, k, &KnownDraw::info_bits);
    if (known != kKnownDraws.end()) {
        spread = static_cast<std::size_t>(known->spread);
        if (auto pi = drawn(k, known->rules, known->spread, known->attempt)) return *std::move(pi);
        assert(false);  // the table's draws complete (test_turbo_tables)
    }
    const int s0 = std::max(1, static_cast<int>(isqrt(k / 2)));
    for (const Rules& rules : kFallbackRules) {
        const int lowest = rules.ends ? std::max(1, s0 * 2 / 5) : 1;
        for (int s = std::max(1, s0 * 3 / 5); s >= lowest; --s) {
            for (std::uint64_t attempt = 0; attempt < kDrawAttempts; ++attempt) {
                spread = static_cast<std::size_t>(s);
                if (auto pi = drawn(k, rules, s, attempt)) return *std::move(pi);
            }
        }
    }
    return identity(k);  // unreachable: the last rules' S = 1 completes
}

// Bresenham selection: over t in [0, K), exactly `count` (<= K) steps keep their bit, evenly
// spaced, the pattern offset by `phase`.
bool keepBit(std::size_t t, std::size_t count, std::size_t phase, std::size_t k) {
    return ((t + 1) * count + phase) / k != (t * count + phase) / k;
}

void appendKept(Slots& slots, std::size_t k, std::size_t count, std::size_t phase,
                std::size_t base) {
    for (std::size_t i = 0; i < k; ++i) {
        if (count > 0 && keepBit(i, count, phase, k))
            slots.push_back(static_cast<std::uint32_t>(base + i));
    }
}

// The decoder slot of each coded bit, in coded order: systematic, kept first parity, kept second
// parity, tails, then repeats (systematic first, as they feed both decoders, then parity).
Slots codedSlots(std::size_t k, std::size_t n) {
    const std::size_t extra = n - k - kTailBits;
    const bool repeats = extra > 2 * k;
    const std::size_t first = repeats ? k : (extra + 1) / 2;
    const std::size_t second = repeats ? k : extra / 2;
    const std::size_t repeat = repeats ? extra - 2 * k : 0;
    Slots slots = identity(k);
    slots.reserve(n);
    appendKept(slots, k, first, 0, k);
    appendKept(slots, k, second, k / 2, 2 * k);
    for (std::size_t i = 0; i < kTailBits; ++i)
        slots.push_back(static_cast<std::uint32_t>(3 * k + i));
    for (std::size_t stream = 0; stream < 3; ++stream) {
        const std::size_t done = stream * k;
        const std::size_t count = repeat > done ? std::min(repeat - done, k) : 0;
        appendKept(slots, k, count, k / 4, stream * k);
    }
    return slots;
}

}  // namespace

TurboTables buildTurboTables(std::size_t info_bits, std::size_t air_bits) {
    assert(info_bits + kTailBits <= air_bits && air_bits <= 6 * info_bits + kTailBits);
    TurboTables tables{info_bits, air_bits, 0, {}, {}, 0};
    tables.interleaver = buildInterleaver(info_bits, tables.spread);
    const Slots coded = codedSlots(info_bits, air_bits);
    // A frame-wide channel permutation: coded bit c goes to air bit channel[c].
    Slots channel = identity(air_bits);
    std::uint64_t state = seedFor(kDomainChannel, air_bits, 0, 0);
    shuffle(channel, state);
    tables.air_slot.assign(air_bits, 0);
    for (std::size_t c = 0; c < air_bits; ++c)
        tables.air_slot[channel[c]] = coded[c];
    Fnv1a hash;
    for (const std::uint32_t v : tables.interleaver)
        hash.addWord(v);
    for (const std::uint32_t v : tables.air_slot)
        hash.addWord(v);
    tables.digest = hash.value();
    return tables;
}

}  // namespace ultra::fec
