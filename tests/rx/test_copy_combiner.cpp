#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/splitmix64.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "rx/copy_combiner.hpp"
#include "sim/random.hpp"

namespace ultra::rx {

namespace {

constexpr std::size_t kBits = 1296;

std::vector<std::uint8_t> randomBits(std::uint64_t seed) {
    std::vector<std::uint8_t> bits(kBits);
    for (std::uint8_t& bit : bits)
        bit = static_cast<std::uint8_t>(splitmix64Next(seed) >> 63U);
    return bits;
}

// One reception of `bits` on a BPSK/AWGN channel at mean |LLR| `strength`: LLR = 2y/s2 with
// y = +-1 + noise, so its mean is strength and its variance 2 strength (a consistent LLR).
std::vector<float> reception(const std::vector<std::uint8_t>& bits, double strength,
                             sim::Random& random) {
    std::vector<float> llrs(bits.size());
    for (std::size_t i = 0; i < bits.size(); ++i) {
        const double sign = bits[i] == 0 ? 1.0 : -1.0;
        llrs[i] =
            static_cast<float>(sign * strength + std::sqrt(2.0 * strength) * random.gaussian());
    }
    return llrs;
}

phy::SoftSymbols symbolsOf(std::span<const float> llrs) {
    static constexpr std::array<std::size_t, 2> kLabels{0, 1};
    phy::SoftSymbols symbols;
    symbols.reset(kLabels, 1, llrs.size());
    for (std::size_t i = 0; i < llrs.size(); ++i)
        symbols.metric[2 * i] = llrs[i];  // hypothesis 0 against 1: the LLR itself
    return symbols;
}

// A reception held and confirmed: its frame refused as every shape.
void keep(CopyCombiner& combiner, std::size_t shape, std::size_t epoch,
          const std::vector<float>& llrs) {
    const std::array<std::size_t, 1> id{combiner.hold(shape, epoch, symbolsOf(llrs), llrs)};
    combiner.confirm(id);
}

}  // namespace

// Receptions of different codewords: z is N(0, 1), so a match above kMatchZ is the 1e-4 tail.
// 400 pairs at a weak 0.3 mean |LLR| and a strong 4: mean within 4 standard errors (0.2),
// variance within [0.75, 1.3], and no pair above kMatchZ.
ULTRA_TEST(differentFramesGiveAStandardNormalZ) {
    sim::Random random(3);
    for (const double strength : {0.3, 4.0}) {
        double sum = 0.0;
        double squares = 0.0;
        std::size_t above = 0;
        const int pairs = 400;
        for (int p = 0; p < pairs; ++p) {
            const auto a =
                reception(randomBits(2 * static_cast<std::uint64_t>(p)), strength, random);
            const auto b =
                reception(randomBits(2 * static_cast<std::uint64_t>(p) + 1), strength, random);
            const double z = copyMatchZ(a, b);
            sum += z;
            squares += z * z;
            above += z > CopyCombiner::kMatchZ ? 1 : 0;
        }
        const double mean = sum / pairs;
        const double variance = squares / pairs - mean * mean;
        CHECK_NEAR(mean, 0.0, 0.2);
        CHECK(variance > 0.75 && variance < 1.3);
        CHECK(above == 0);
    }
}

// Two receptions of one codeword, each 3 dB under a rate-1/4 turbo code's threshold (about
// -0.5 dB Eb/N0, so -9.5 dB per coded bit: mean |LLR| 4 Es/N0 = 0.45), so that only both together
// decode: z is about sqrt(n) E[t]^2 / E[t^2] = 6.6 over 1296 bits, above kMatchZ in every trial.
ULTRA_TEST(receptionsOfOneFrameMatch) {
    sim::Random random(5);
    const std::vector<std::uint8_t> bits = randomBits(9);
    double lowest = 1e9;
    for (int trial = 0; trial < 200; ++trial) {
        lowest = std::min(lowest,
                          copyMatchZ(reception(bits, 0.45, random), reception(bits, 0.45, random)));
    }
    CHECK(lowest > CopyCombiner::kMatchZ);
}

namespace {

// `bits` with every bit flipped at random with probability `flip`: a codeword sharing about
// 1 - flip of its bits with them, as two frames of one call with the same payload do.
std::vector<std::uint8_t> related(const std::vector<std::uint8_t>& bits, double flip,
                                  sim::Random& random) {
    std::vector<std::uint8_t> out = bits;
    for (std::uint8_t& bit : out)
        bit = random.uniform() < flip ? static_cast<std::uint8_t>(1U - bit) : bit;
    return out;
}

// A robust data frame's code (480 information bits at R1/4): the most another frame's codeword
// shares with one of its own (relatedAgreement).
double dataRelated() {
    const fec::Codec codec({.info_bits = 480, .air_bits = 1920});
    return relatedAgreement(codec.systematicAirBits(), 1920);
}

std::vector<float> certain(const std::vector<std::uint8_t>& bits) {
    std::vector<float> llrs(bits.size());
    for (std::size_t i = 0; i < bits.size(); ++i)
        llrs[i] = bits[i] == 0 ? 32.0F : -32.0F;
    return llrs;
}

}  // namespace

// Codex on #133: a frame that decodes releases its own held copies and no other frame's, however
// much the two share. B shares 60 % of its bits with A (a same-payload frame of the call; z
// against A about 0.2 sqrt(M), past kMatchZ from mean |LLR| 1): over 200 trials at mean |LLR| 1
// and 4, A's decode releases every reading of A and none of B.
ULTRA_TEST(aDecodedFrameReleasesItsCopiesAndNoRelatedFramesOnes) {
    sim::Random random(17);
    for (const double strength : {1.0, 4.0}) {
        std::size_t a_kept = 0;
        std::size_t b_lost = 0;
        for (std::uint64_t trial = 0; trial < 200; ++trial) {
            const std::vector<std::uint8_t> a = randomBits(100 + trial);
            const std::vector<std::uint8_t> b = related(a, 0.4, random);
            CopyCombiner combiner({dataRelated()});
            keep(combiner, 0, 0, reception(b, strength, random));
            keep(combiner, 0, 0, reception(a, strength, random));
            combiner.forgetCopiesOf(0, 0, certain(a));
            b_lost += combiner.size() == 0 ? 1 : 0;
            a_kept += combiner.size() == 2 ? 1 : 0;
        }
        CHECK(b_lost == 0);
        CHECK(a_kept == 0);
    }
}

// A new reception of B joins B's held copy and not a related frame A's, which only dilutes
// (docs/design/rx.md: two true copies at the two-copy threshold decoded 4 of 60, and 0 of 60
// with a seq-differing third): 200 trials at mean |LLR| 1.
ULTRA_TEST(aJoinTakesTheFramesOwnCopiesNotARelatedFrames) {
    sim::Random random(19);
    std::size_t wrong = 0;
    std::size_t missed = 0;
    for (std::uint64_t trial = 0; trial < 200; ++trial) {
        const std::vector<std::uint8_t> a = randomBits(500 + trial);
        const std::vector<std::uint8_t> b = related(a, 0.4, random);
        CopyCombiner combiner({dataRelated()});
        keep(combiner, 0, 0, reception(a, 1.0, random));
        keep(combiner, 0, 0, reception(b, 1.0, random));  // id 1
        const std::vector<float> fresh = reception(b, 1.0, random);
        const std::optional<JoinedCopies> joined = combiner.join(0, 0, symbolsOf(fresh), fresh);
        missed +=
            joined && std::ranges::find(joined->held_ids, 1U) != joined->held_ids.end() ? 0 : 1;
        wrong +=
            joined && std::ranges::find(joined->held_ids, 0U) != joined->held_ids.end() ? 1 : 0;
    }
    CHECK(wrong == 0);
    CHECK(missed == 0);
}

// relatedAgreement is what two real codewords of a frame shape share on average when their blocks
// differ as two frames of one call with the same payload do: the seq first (16 bits) and the CRC
// last (24). Over 40 block pairs per shape, rate 1/4 and 1/2: the mean at or under it (measured
// over 400: 0.726 and 0.731 against 0.747 and 0.750), no pair halfway to a copy's 1 (the most
// measured: 0.78 and 0.80), and every pair over the half unrelated codewords share.
ULTRA_TEST(framesOfOneCallShareNoMoreThanTheirCodesBound) {
    sim::Random random(23);
    for (const fec::CodeSpec spec : {fec::CodeSpec{480, 1920}, fec::CodeSpec{480, 960}}) {
        const fec::Codec codec(spec);
        const double bound = relatedAgreement(codec.systematicAirBits(), spec.air_bits);
        double mean = 0.0;
        for (std::uint64_t pair = 0; pair < 40; ++pair) {
            std::vector<std::uint8_t> a(spec.info_bits / 8);
            for (std::uint8_t& byte : a)
                byte = static_cast<std::uint8_t>(random.uniform() * 256.0);
            std::vector<std::uint8_t> b = a;
            b[1] ^= 0x01;  // the next seq
            for (std::size_t i = b.size() - 3; i < b.size(); ++i)
                b[i] = static_cast<std::uint8_t>(random.uniform() * 256.0);
            std::vector<std::uint8_t> air_a(spec.air_bits / 8);
            std::vector<std::uint8_t> air_b(spec.air_bits / 8);
            codec.encode(a, air_a);
            codec.encode(b, air_b);
            std::size_t same = 0;
            for (std::size_t i = 0; i < air_a.size(); ++i)
                same += 8 - static_cast<std::size_t>(
                                std::popcount(static_cast<unsigned>(air_a[i] ^ air_b[i])));
            const double share = static_cast<double>(same) / static_cast<double>(spec.air_bits);
            mean += share / 40.0;
            CHECK(share < 0.5 * (1.0 + bound));
            CHECK(share > CopyCombiner::kUnrelated);
        }
        CHECK(mean <= bound);
    }
}

// A join adds every matching held reception of the same shape, newest kHeldCopies only; others
// and other shapes stay out; forget drops what a decoded join used.
ULTRA_TEST(joinAddsTheMatchingHeldReceptions) {
    sim::Random random(7);
    const std::vector<std::uint8_t> bits = randomBits(11);
    CopyCombiner combiner;
    for (int copy = 0; copy < 5; ++copy) {
        const std::vector<float> llrs = reception(bits, 0.5, random);
        keep(combiner, 0, 0, llrs);
    }
    const std::vector<float> other = reception(randomBits(12), 0.5, random);
    keep(combiner, 0, 0, other);  // a different frame, now among the newest three
    const std::vector<float> elsewhere = reception(bits, 0.5, random);
    keep(combiner, 1, 0, elsewhere);  // the same frame read as another shape

    const std::vector<float> fresh = reception(bits, 0.5, random);
    const phy::SoftSymbols symbols = symbolsOf(fresh);
    const std::optional<JoinedCopies> joined = combiner.join(0, 0, symbols, fresh);
    CHECK(joined.has_value());
    if (!joined) return;
    CHECK(joined->held_ids.size() == 2);  // the two of the newest three that are this frame
    double added = 0.0;
    for (std::size_t i = 0; i < kBits; ++i)
        added += joined->symbols.metric[2 * i] - symbols.metric[2 * i];
    CHECK(added != 0.0);

    combiner.forget(joined->held_ids);
    CHECK(!combiner.join(0, 0, symbols, fresh).has_value());
    CHECK(combiner.join(1, 0, symbols, fresh).has_value());
}

// Receptions join only within their epoch; capacity counts per shape and epoch, so a new epoch's
// copies never push an older one's out; forgetEpochsBefore drops the earlier epochs.
ULTRA_TEST(receptionsJoinOnlyWithinTheirEpoch) {
    sim::Random random(13);
    const std::vector<std::uint8_t> bits = randomBits(15);
    CopyCombiner combiner;
    for (const std::size_t epoch : {std::size_t{0}, std::size_t{1}}) {
        for (std::size_t copy = 0; copy < CopyCombiner::kHeldCopies; ++copy) {
            const std::vector<float> llrs = reception(bits, 0.5, random);
            keep(combiner, 0, epoch, llrs);
        }
    }
    const std::vector<float> fresh = reception(bits, 0.5, random);
    const phy::SoftSymbols symbols = symbolsOf(fresh);
    for (const std::size_t epoch : {std::size_t{0}, std::size_t{1}}) {
        const std::optional<JoinedCopies> joined = combiner.join(0, epoch, symbols, fresh);
        CHECK(joined.has_value() && joined->held_ids.size() == CopyCombiner::kHeldCopies);
    }
    CHECK(!combiner.join(0, 2, symbols, fresh).has_value());
    combiner.forgetEpochsBefore(1);
    CHECK(!combiner.join(0, 0, symbols, fresh).has_value());
    CHECK(combiner.join(0, 1, symbols, fresh).has_value());
}

// A provisional hold joins at once but never counts against capacity: kHeldCopies confirmed copies
// and a provisional misreading all stay; once confirmed, it pushes the oldest confirmed copy out.
// Withdrawn (its frame decoded as another shape), it no longer joins.
ULTRA_TEST(aProvisionalHoldJoinsButPushesNothingOut) {
    sim::Random random(17);
    const std::vector<std::uint8_t> bits = randomBits(19);
    CopyCombiner combiner;
    for (std::size_t copy = 0; copy < CopyCombiner::kHeldCopies; ++copy)
        keep(combiner, 0, 0, reception(bits, 0.5, random));
    const std::vector<float> pending = reception(bits, 0.5, random);
    const std::array<std::size_t, 1> id{combiner.hold(0, 0, symbolsOf(pending), pending)};

    const std::vector<float> fresh = reception(bits, 0.5, random);
    const phy::SoftSymbols symbols = symbolsOf(fresh);
    const auto joined_count = [&] {
        const std::optional<JoinedCopies> joined = combiner.join(0, 0, symbols, fresh);
        return joined ? joined->held_ids.size() : std::size_t{0};
    };
    CHECK(joined_count() == CopyCombiner::kHeldCopies + 1);
    combiner.forget(id);
    CHECK(joined_count() == CopyCombiner::kHeldCopies);

    const std::array<std::size_t, 1> again{combiner.hold(0, 0, symbolsOf(pending), pending)};
    combiner.confirm(again);
    CHECK(joined_count() == CopyCombiner::kHeldCopies);
}

// An epoch given a capacity keeps that many confirmed receptions per shape, the oldest dropped
// beyond it; another epoch keeps kHeldCopies; forgetEpochsBefore drops a capacity with its epoch.
ULTRA_TEST(anEpochKeepsTheCapacityItWasGiven) {
    sim::Random random(23);
    CopyCombiner combiner;
    combiner.setCapacity(1, 6);
    for (std::uint64_t frame = 0; frame < 7; ++frame)
        keep(combiner, 0, 1, reception(randomBits(100 + frame), 0.5, random));
    for (std::uint64_t frame = 0; frame < 4; ++frame)
        keep(combiner, 0, 2, reception(randomBits(200 + frame), 0.5, random));
    CHECK(combiner.size() == 6 + CopyCombiner::kHeldCopies);
    const auto joins = [&](std::uint64_t frame, std::size_t epoch) {
        const std::vector<float> fresh = reception(randomBits(frame), 0.5, random);
        return combiner.join(0, epoch, symbolsOf(fresh), fresh).has_value();
    };
    CHECK(!joins(100, 1) && joins(101, 1) && joins(106, 1));  // the oldest of seven went
    CHECK(!joins(200, 2) && joins(201, 2));
    combiner.forgetEpochsBefore(2);
    combiner.setCapacity(3, 1);
    CHECK(combiner.size() == CopyCombiner::kHeldCopies);
}

// A decoded frame's codeword, as certain soft bits, takes every held copy of it in its shape and
// epoch, weak ones included (mean |LLR| 0.3, z near 13 against the codeword), and nothing else:
// another frame's, the same frame's as another shape or in another epoch.
ULTRA_TEST(aDecodedCodewordReleasesItsHeldCopies) {
    sim::Random random(29);
    const std::vector<std::uint8_t> bits = randomBits(31);
    CopyCombiner combiner;
    combiner.setCapacity(0, 12);
    for (int copy = 0; copy < 3; ++copy)
        keep(combiner, 0, 0, reception(bits, 0.3, random));
    keep(combiner, 0, 0, reception(randomBits(32), 0.3, random));
    keep(combiner, 1, 0, reception(bits, 0.3, random));
    keep(combiner, 0, 1, reception(bits, 0.3, random));
    std::vector<float> codeword(kBits);
    for (std::size_t i = 0; i < kBits; ++i)
        codeword[i] = bits[i] == 0 ? 32.0F : -32.0F;
    combiner.forgetCopiesOf(0, 0, codeword);
    CHECK(combiner.size() == 3);
    const std::vector<float> fresh = reception(bits, 0.5, random);
    CHECK(!combiner.join(0, 0, symbolsOf(fresh), fresh).has_value());
    CHECK(combiner.join(1, 0, symbolsOf(fresh), fresh).has_value());
    CHECK(combiner.join(0, 1, symbolsOf(fresh), fresh).has_value());
}

}  // namespace ultra::rx
