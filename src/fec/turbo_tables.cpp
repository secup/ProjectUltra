#include "fec/turbo_tables.hpp"

#include <algorithm>
#include <cassert>
#include <numeric>
#include <optional>
#include <utility>

#include "base/splitmix64.hpp"

namespace ultra::fec {

namespace {

using Slots = std::vector<std::uint32_t>;

// Domain tags keep the generators independent of each other (ASCII "TURBPI01", "TURBCH01").
constexpr std::uint64_t kDomainInterleaver = 0x5455524250493031ULL;
constexpr std::uint64_t kDomainChannel = 0x5455524243483031ULL;

// Attempts per spread before the S-random construction lowers S by one: a greedy construction
// near its limit fails on some shuffles and succeeds on others.
constexpr int kSRandomAttempts = 16;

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

// Adds `delta` to the forbidden count of every value within S - 1 of `value`.
void markWindow(std::vector<int>& forbid, std::uint32_t value, std::size_t spread, int delta) {
    const std::size_t lo = value + 1 >= spread ? value + 1 - spread : 0;
    const std::size_t hi = std::min(forbid.size() - 1, value + spread - 1);
    for (std::size_t w = lo; w <= hi; ++w)
        forbid[w] += delta;
}

// One greedy S-random attempt over a shuffled pool: |pi(i) - pi(j)| >= S whenever 0 < i - j < S.
std::optional<Slots> trySRandom(std::size_t k, std::size_t spread, std::uint64_t state) {
    Slots pool = identity(k);
    shuffle(pool, state);
    Slots pi;
    pi.reserve(k);
    std::vector<int> forbid(k, 0);
    for (std::size_t i = 0; i < k; ++i) {
        if (i >= spread) markWindow(forbid, pi[i - spread], spread, -1);
        const auto pick = std::find_if(pool.begin(), pool.end(),
                                       [&forbid](std::uint32_t v) { return forbid[v] == 0; });
        if (pick == pool.end()) return std::nullopt;
        const std::uint32_t value = *pick;
        *pick = pool.back();
        pool.pop_back();
        pi.push_back(value);
        markWindow(forbid, value, spread, +1);
    }
    return pi;
}

// The S-random interleaver. S0 = isqrt(K/2) is the covering bound (the S - 1 window entries
// forbid about 2 S^2 >= K values), so a greedy construction completes only near 0.5 S0; it starts
// at 0.6 S0 and steps down. S = 1 always succeeds.
Slots buildSRandom(std::size_t k, std::size_t& spread) {
    const std::size_t s0 = std::max<std::size_t>(1, isqrt(k / 2));
    for (spread = std::max<std::size_t>(1, s0 * 3 / 5); spread >= 1; --spread) {
        for (int attempt = 0; attempt < kSRandomAttempts; ++attempt) {
            auto pi = trySRandom(
                k, spread,
                seedFor(kDomainInterleaver, k, spread, static_cast<std::uint64_t>(attempt)));
            if (pi) return *std::move(pi);
        }
    }
    spread = 1;
    return identity(k);  // unreachable: the first attempt at S = 1 succeeds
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

std::uint64_t fnv1a(std::uint64_t hash, std::uint32_t value) {
    for (int b = 0; b < 4; ++b) {
        hash ^= (value >> (8 * b)) & 0xFFU;
        hash *= 0x100000001B3ULL;
    }
    return hash;
}

}  // namespace

TurboTables buildTurboTables(std::size_t info_bits, std::size_t air_bits) {
    assert(info_bits + kTailBits <= air_bits && air_bits <= 6 * info_bits + kTailBits);
    TurboTables tables{info_bits, air_bits, 0, {}, {}, 0};
    tables.interleaver = buildSRandom(info_bits, tables.spread);
    const Slots coded = codedSlots(info_bits, air_bits);
    // A frame-wide channel permutation: coded bit c goes to air bit channel[c].
    Slots channel = identity(air_bits);
    std::uint64_t state = seedFor(kDomainChannel, air_bits, 0, 0);
    shuffle(channel, state);
    tables.air_slot.assign(air_bits, 0);
    for (std::size_t c = 0; c < air_bits; ++c)
        tables.air_slot[channel[c]] = coded[c];
    std::uint64_t hash = 0xCBF29CE484222325ULL;
    for (const std::uint32_t v : tables.interleaver)
        hash = fnv1a(hash, v);
    for (const std::uint32_t v : tables.air_slot)
        hash = fnv1a(hash, v);
    tables.digest = hash;
    return tables;
}

}  // namespace ultra::fec
