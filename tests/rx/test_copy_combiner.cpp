#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/arq_limits.hpp"
#include "check.hpp"
#include "copy_receptions.hpp"
#include "rx/copy_combiner.hpp"
#include "sim/random.hpp"

namespace ultra::rx {

using test::kBits;
using test::keep;
using test::randomBits;
using test::reception;
using test::symbolsOf;

namespace {

// Check the production identity test with no shared bits against its null statistic.
double copyMatchZ(std::span<const float> a, std::span<const float> b) {
    double agreement = 0.0;
    double spread = 0.0;
    for (std::size_t i = 0; i < a.size() && i < b.size(); ++i) {
        const double product = std::tanh(0.5 * a[i]) * std::tanh(0.5 * b[i]);
        agreement += product;
        spread += product * product;
    }
    const double z = spread > 0.0 ? agreement / std::sqrt(spread) : 0.0;
    CHECK(sameCodeword(a, b, 0.0) == (z >= CopyCombiner::kMatchZ));
    return z;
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

// A join adds every matching held reception of the same shape, newest kHeldCopies only; others
// and other shapes stay out; forget drops the ids it is given.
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

// A held reception goes at the kMaxSends-th closure of a burst of its shape counted from its own
// burst's (a hold is taken before its burst closes: the count is inclusive, Codex on #140); bursts
// of another shape do not age it, and one held later ages from its own burst.
ULTRA_TEST(aHoldAgesOutAfterMaxSendsBurstsOfItsShape) {
    sim::Random random(29);
    CopyCombiner combiner;
    const std::size_t first = keep(combiner, 0, 0, reception(randomBits(31), 0.5, random));
    for (int burst = 0; burst < 3 * kMaxSends; ++burst)
        combiner.noteBurst(1);
    CHECK(combiner.holds(first));
    for (int burst = 1; burst < kMaxSends; ++burst)
        combiner.noteBurst(0);
    const std::size_t later = keep(combiner, 0, 0, reception(randomBits(32), 0.5, random));
    CHECK(combiner.holds(first));
    combiner.noteBurst(0);
    CHECK(!combiner.holds(first) && combiner.holds(later));
    for (int burst = 1; burst < kMaxSends; ++burst)
        combiner.noteBurst(0);
    CHECK(!combiner.holds(later));
}

// No held reception outlives half the data seq space of decoded frames, so none survives the
// seq's wrap to meet a later frame of its seq (Codex on #135).
ULTRA_TEST(noHoldOutlivesTheSeqsWrap) {
    static_assert(CopyCombiner::kHoldDecodes == 32768);
    sim::Random random(37);
    CopyCombiner combiner;
    const std::size_t id = keep(combiner, 0, 0, reception(randomBits(41), 0.5, random));
    for (std::size_t decoded = 1; decoded < CopyCombiner::kHoldDecodes; ++decoded)
        combiner.noteDecoded();
    CHECK(combiner.holds(id));
    combiner.noteDecoded();
    CHECK(!combiner.holds(id));
}

}  // namespace ultra::rx
