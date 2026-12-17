#include "fec/rs16.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <functional>
#include <limits>

#include "fec/bits.hpp"

namespace ultra::fec {

namespace {

constexpr std::size_t kValues = 16;
constexpr unsigned kOrder = 15;        // alpha's
constexpr unsigned kPrimitive = 0x13;  // x^4 + x + 1

struct Field {
    std::array<std::uint8_t, std::size_t{2} * kOrder>
        exp{};  // alpha^i, twice over: a product's log sum
    std::array<std::uint8_t, kValues> log{};
};

constexpr Field buildField() {
    Field field;
    unsigned x = 1;
    for (unsigned i = 0; i < kOrder; ++i) {
        field.exp[i] = static_cast<std::uint8_t>(x);
        field.exp[i + kOrder] = static_cast<std::uint8_t>(x);
        field.log[x] = static_cast<std::uint8_t>(i);
        x <<= 1U;
        if ((x & kValues) != 0) x ^= kPrimitive;
    }
    return field;
}

constexpr Field kField = buildField();

std::uint8_t times(std::uint8_t a, std::uint8_t b) {
    if (a == 0 || b == 0) return 0;
    return kField.exp[kField.log[a] + kField.log[b]];
}

// The generator, prod over i = 1..r of (x - alpha^i): monic, highest degree first.
std::vector<std::uint8_t> generatorOf(std::size_t r) {
    std::vector<std::uint8_t> g{1};
    for (std::size_t i = 1; i <= r; ++i) {
        const std::uint8_t root = kField.exp[i];
        g.push_back(0);
        for (std::size_t j = g.size() - 1; j > 0; --j)
            g[j] ^= times(root, g[j - 1]);
    }
    return g;
}

// The inner code's word of each nibble: bit j (sent j-th) is the parity of v & (j + 1).
constexpr std::array<std::array<std::uint8_t, kRs16SymbolAirBits>, kValues> buildInner() {
    std::array<std::array<std::uint8_t, kRs16SymbolAirBits>, kValues> inner{};
    for (unsigned v = 0; v < kValues; ++v) {
        for (unsigned j = 0; j < kRs16SymbolAirBits; ++j) {
            unsigned parity = v & (j + 1);
            parity ^= parity >> 2U;
            parity ^= parity >> 1U;
            inner[v][j] = static_cast<std::uint8_t>(parity & 1U);
        }
    }
    return inner;
}

constexpr auto kInner = buildInner();

bool finiteNonZero(Llr llr) {
    return std::isfinite(llr) && llr != 0.0F;
}

}  // namespace

bool isValidRs16(const CodeSpec& spec) {
    const std::size_t k = spec.info_bits / kRs16SymbolBits;
    const std::size_t n = spec.air_bits / kRs16SymbolAirBits;
    return spec.family == CodeFamily::ReedSolomon16 && spec.info_bits % kRs16SymbolBits == 0 &&
           spec.air_bits % kRs16SymbolAirBits == 0 && k > 0 && k <= kRs16MaxInfoSymbols &&
           kRs16MaxInfoSymbols < n && n <= kRs16MaxSymbols;
}

Rs16Code::Rs16Code(const CodeSpec& spec)
    : spec_(spec),
      n_(spec.air_bits / kRs16SymbolAirBits),
      k_(spec.info_bits / kRs16SymbolBits),
      generator_(generatorOf(n_ - k_)),
      candidate_(infoBytes(spec)),
      best_(infoBytes(spec)) {
    assert(isValidRs16(spec));
    const std::vector<std::uint8_t> coset = generatorOf(n_ - k_ - 1);
    std::ranges::copy(coset, coset_.begin() + static_cast<std::ptrdiff_t>(n_ - coset.size()));
}

std::size_t Rs16Code::guardDistance() const {
    return std::min(distance(), n_ - kRs16MaxInfoSymbols);
}

// symbols_: the word of `info`'s k nibbles: the parity the remainder of info(x) x^(n-k) by the
// generator (a division register, highest degree first), then the coset added.
void Rs16Code::encodeSymbols(std::span<const std::uint8_t> info) const {
    const std::size_t r = n_ - k_;
    const std::span<std::uint8_t> parity = std::span(symbols_).subspan(k_, r);
    std::ranges::fill(parity, std::uint8_t{0});
    for (std::size_t i = 0; i < k_; ++i) {
        auto symbol = static_cast<std::uint8_t>(0);
        for (std::size_t b = 0; b < kRs16SymbolBits; ++b)
            symbol = static_cast<std::uint8_t>(symbol << 1U | bitOf(info, i * kRs16SymbolBits + b));
        symbols_[i] = symbol;
        const std::uint8_t feedback = symbol ^ parity[0];
        for (std::size_t j = 0; j + 1 < r; ++j)
            parity[j] = parity[j + 1] ^ times(feedback, generator_[j + 1]);
        parity[r - 1] = times(feedback, generator_[r]);
    }
    for (std::size_t s = k_; s < n_; ++s)
        symbols_[s] ^= coset_[s];
}

void Rs16Code::encode(std::span<const std::uint8_t> info, std::span<std::uint8_t> air) const {
    assert(info.size() == infoBytes(spec_) && air.size() == airBytes(spec_));
    encodeSymbols(info);
    std::ranges::fill(air, std::uint8_t{0});
    for (std::size_t s = 0; s < n_; ++s) {
        for (std::size_t j = 0; j < kRs16SymbolAirBits; ++j)
            setBit(air, s * kRs16SymbolAirBits + j, kInner[symbols_[s]][j]);
    }
}

// metric_: each symbol's log-likelihood at each value, its inner word's bits' summed (an LLR is
// ln p(0) / p(1); one not finite is no evidence).
void Rs16Code::readSymbols(std::span<const Llr> air_llrs) {
    for (std::size_t s = 0; s < n_; ++s) {
        for (std::size_t v = 0; v < kValues; ++v) {
            double m = 0.0;
            for (std::size_t j = 0; j < kRs16SymbolAirBits; ++j) {
                const Llr llr = air_llrs[s * kRs16SymbolAirBits + j];
                const double evidence = std::isfinite(llr) ? 0.5 * static_cast<double>(llr) : 0.0;
                m += kInner[v][j] != 0 ? -evidence : evidence;
            }
            metric_[s][v] = m;
        }
    }
}

// Scores every candidate (`info`'s known bits, each value of the `free` bits free_ lists) the
// check accepts; best_ and best_symbols_ hold the best. Returns how many it scored.
std::size_t Rs16Code::searchCandidates(std::span<const std::uint8_t> info, InfoCheck check,
                                       std::size_t free) {
    std::size_t tried = 0;
    double best = -std::numeric_limits<double>::infinity();
    for (std::size_t value = 0; value < (std::size_t{1} << free); ++value) {
        std::ranges::copy(info, candidate_.begin());
        for (std::size_t f = 0; f < free; ++f)
            setBit(candidate_, free_[f], static_cast<int>((value >> (free - 1 - f)) & 1U));
        if (!check.accepts(candidate_, check.context)) continue;
        ++tried;
        encodeSymbols(candidate_);
        double score = 0.0;
        for (std::size_t s = 0; s < n_; ++s)
            score += metric_[s][symbols_[s]];
        if (score <= best) continue;
        best = score;
        std::ranges::copy(candidate_, best_.begin());
        std::ranges::copy(symbols_, best_symbols_.begin());
    }
    return tried;
}

// The most any word of the family other than best_symbols_ scores above it: it differs in at
// least guardDistance() symbols, each worth at most its gap (the symbol's best other value less
// its own).
double Rs16Code::bestOtherBound() const {
    std::array<double, kRs16MaxSymbols> gaps{};
    for (std::size_t s = 0; s < n_; ++s) {
        const std::array<double, kValues>& m = metric_[s];
        double other = -std::numeric_limits<double>::infinity();
        for (std::size_t v = 0; v < kValues; ++v) {
            if (v != best_symbols_[s]) other = std::max(other, m[v]);
        }
        gaps[s] = other - m[best_symbols_[s]];
    }
    const std::span<double> used = std::span(gaps).first(n_);
    std::ranges::sort(used, std::greater<>());
    double bound = 0.0;
    for (std::size_t s = 0; s < n_; ++s) {
        if (s < guardDistance() || used[s] > 0.0) bound += used[s];
    }
    return bound;
}

DecodeOutcome Rs16Code::decode(std::span<const Llr> air_llrs, InfoCheck check,
                               std::span<std::uint8_t> info, KnownBits known,
                               std::span<Llr> air_posterior) {
    assert(air_llrs.size() == spec_.air_bits && info.size() == infoBytes(spec_));
    assert(air_posterior.empty() || air_posterior.size() == spec_.air_bits);
    assert(known.mask.empty() ||
           (known.mask.size() == info.size() && known.values.size() == info.size()));
    if (!air_posterior.empty()) std::ranges::copy(air_llrs, air_posterior.begin());
    startFromKnown(info, known);
    DecodeOutcome outcome{.stop = DecodeStop::NoEnergy, .iterations = 0, .half_agreement = 0.5F};
    if (std::ranges::none_of(air_llrs, finiteNonZero)) return outcome;
    outcome.stop = DecodeStop::Converged;

    std::size_t free = 0;
    for (std::size_t i = 0; i < spec_.info_bits; ++i) {
        if (!known.mask.empty() && bitOf(known.mask, i) != 0) continue;
        if (free == kRs16MaxFreeBits) return outcome;
        free_[free++] = i;
    }
    readSymbols(air_llrs);
    outcome.iterations = 1;
    const std::size_t tried = searchCandidates(info, check, free);
    if (tried == 0) return outcome;
    std::ranges::copy(best_, info.begin());
    const double threshold = std::log(static_cast<double>(tried) / kRs16FalseAcceptance);
    const double score = -bestOtherBound();
    if (score >= threshold) outcome.stop = DecodeStop::Accepted;
    outcome.margin = score - threshold;
    return outcome;
}

}  // namespace ultra::fec
