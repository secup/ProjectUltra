#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "copy_receptions.hpp"
#include "fec/codec.hpp"
#include "rx/copy_combiner.hpp"
#include "rx/data_shape.hpp"
#include "sim/random.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

// Copies and frames that only resemble them: two frames of one call with the same payload share
// much of their codewords (docs/design/rx.md, Codex on #133).

namespace ultra::rx {

using test::kBits;
using test::keep;
using test::randomBits;
using test::reception;
using test::symbolsOf;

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
// against A about 0.2 sqrt(M), past kMatchZ from mean |LLR| 1): over 200 trials at mean |LLR| 2
// and 4, A's decode releases every reading of A and none of B (by their ids). (At mean |LLR| 1, M
// about 300 on these 1296 bits, a copy proves itself only most of the time; the rest stay held.)
ULTRA_TEST(aDecodedFrameReleasesItsCopiesAndNoRelatedFramesOnes) {
    sim::Random random(17);
    for (const double strength : {2.0, 4.0}) {
        std::size_t a_kept = 0;
        std::size_t b_lost = 0;
        for (std::uint64_t trial = 0; trial < 200; ++trial) {
            const std::vector<std::uint8_t> a = randomBits(100 + trial);
            const std::vector<std::uint8_t> b = related(a, 0.4, random);
            CopyCombiner combiner({dataRelated()});
            const std::size_t b_id = keep(combiner, 0, 0, reception(b, strength, random));
            const std::size_t a_id = keep(combiner, 0, 0, reception(a, strength, random));
            combiner.forgetCopiesOf(0, 0, certain(a));
            b_lost += combiner.holds(b_id) ? 0 : 1;
            a_kept += combiner.holds(a_id) ? 1 : 0;
        }
        CHECK(b_lost == 0);
        CHECK(a_kept == 0);
    }
}

namespace {

// Uniform soft bits of magnitude `t` (t = tanh(LLR / 2)): + on the first `agree` of kBits, -
// after.
std::vector<float> agreeingOn(std::size_t agree, double t) {
    const auto llr = static_cast<float>(2.0 * std::atanh(t));
    std::vector<float> llrs(kBits, llr);
    std::fill(llrs.begin() + static_cast<std::ptrdiff_t>(agree), llrs.end(), -llr);
    return llrs;
}

}  // namespace

// Codex on #133: weak receptions pass the join's test on z alone (M under (kMatchZ / f)^2, about
// 25), where a related frame's cannot be told from a copy. Two receptions with every product
// t_a t_b = 0.135 (|LLR| 0.771 each) agreeing on 715 of 1296 bits (two Connects of one pair share
// 896 and could): M = 23.6, S = 18.09 over z's 18.08 and the midpoint's 17.64, so they would join
// (tentatively: the CRC judges what that decodes); at 714 they do not. Neither is proven the same,
// and a held reception like it (|LLR| 0.27 against a decoded codeword, the same products) stays
// held when that codeword is released.
ULTRA_TEST(aWeakRelatedReceptionMayJoinButIsNeverReleased) {
    const fec::Codec connect({.info_bits = 320, .air_bits = 1296});
    const double f = relatedAgreement(connect.systematicAirBits(), 1296);  // 0.747
    const std::vector<float> a = agreeingOn(kBits, std::sqrt(0.135));
    CHECK(sameCodeword(a, agreeingOn(715, std::sqrt(0.135)), f));
    CHECK(!sameCodeword(a, agreeingOn(714, std::sqrt(0.135)), f));
    CHECK(!provenSameCodeword(a, agreeingOn(715, std::sqrt(0.135)), f));
    const std::vector<float> codeword = agreeingOn(kBits, std::tanh(16.0));
    CopyCombiner combiner({f});
    const std::size_t weak = keep(combiner, 0, 0, agreeingOn(715, 0.135));
    const std::size_t copy = keep(combiner, 0, 0, agreeingOn(kBits - 100, 0.9));
    CHECK(sameCodeword(codeword, agreeingOn(715, 0.135), f));
    combiner.forgetCopiesOf(0, 0, codeword);
    CHECK(combiner.holds(weak));
    CHECK(!combiner.holds(copy));
}

// Codex on #133: a reception whose only informative bits are 16 where a related frame agrees
// with the decoded codeword has S / sqrt(M) = 4 at any magnitude, past kMatchZ, and at |t| 0.05
// (M 0.04) it passed the release's S test. Under the evidence floor no such reception is
// released, at |t| 0.10, 0.05 or 0.01; a copy at mean |LLR| 2 still is (200 trials).
ULTRA_TEST(aReleaseNeedsTheEvidenceToProveACopy) {
    const double f = dataRelated();
    const std::vector<float> codeword = agreeingOn(kBits, std::tanh(16.0));
    for (const double t : {0.10, 0.05, 0.01}) {
        std::vector<float> few(kBits, 0.0F);
        std::fill_n(few.begin(), 16, static_cast<float>(2.0 * std::atanh(t)));
        CHECK(!provenSameCodeword(codeword, few, f));
    }
    sim::Random random(43);
    std::size_t kept = 0;
    for (std::uint64_t trial = 0; trial < 200; ++trial) {
        const std::vector<std::uint8_t> bits = randomBits(900 + trial);
        kept += provenSameCodeword(certain(bits), reception(bits, 2.0, random), f) ? 0 : 1;
    }
    CHECK(kept == 0);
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

namespace {

// A data frame as wire seals it (seq, then `payload`, under `key`) for `spec`'s code, encoded.
std::vector<std::uint8_t> sealedData(std::uint16_t seq, std::span<const std::uint8_t> payload,
                                     std::uint32_t key, const fec::Codec& codec,
                                     const fec::CodeSpec& spec) {
    std::vector<std::uint8_t> content(wire::contentBytes(spec.info_bits / 8));
    wire::packData({.seq = seq, .offset = 0, .epoch_rebase = false, .move_epoch = 0}, payload,
                   content);
    std::vector<std::uint8_t> block(spec.info_bits / 8);
    wire::sealInfoBlock(content, key, block);
    std::vector<std::uint8_t> air(spec.air_bits / 8);
    codec.encode(block, air);
    return air;
}

double shareOf(std::span<const std::uint8_t> a, std::span<const std::uint8_t> b) {
    std::size_t same = 0;
    for (std::size_t i = 0; i < a.size(); ++i)
        same += 8 - static_cast<std::size_t>(std::popcount(static_cast<unsigned>(a[i] ^ b[i])));
    return static_cast<double>(same) / static_cast<double>(8 * a.size());
}

}  // namespace

// Two data frames of one call with the same payload, sealed and encoded as sent, never come
// halfway to a copy ((1 + f) / 2, the release's bound). Over seq a/a+1 for every carry length (k
// trailing ones) and seqs 0-15 pairwise, two payloads, at every robust rung's code (rungs 1 and
// 2's 3/14 and 3/7 on the spread modem, rung 3's 1/4; the 1/4 and 1/2 codes were theirs). Measured
// under v2's fixed whitening, where the chain was linear and a pair's share set by its difference
// alone: most 0.70-0.74, but 7 and 14 flipped seq bits (63/64, 16383/16384) reached 0.83-0.85, past
// the join's midpoint (docs/design/rx.md). wire's head whitening (#135) brings them to about 0.5.
ULTRA_TEST(framesOfOneCallShareLessThanHalfwayToACopy) {
    sim::Random random(23);
    const std::uint32_t key = wire::dataKey(0x1234'5678U, 7);
    for (const Rung& rung : kRungs) {
        if (rung.waveform == Waveform::Ofdm) continue;
        const fec::CodeSpec spec = robustDataShape(rung).code;
        const fec::Codec codec(spec);
        const double halfway =
            0.5 * (1.0 + relatedAgreement(codec.systematicAirBits(), spec.air_bits));
        const std::size_t payload_bytes =
            wire::dataCapacityBytes(wire::contentBytes(spec.info_bits / 8));
        std::vector<std::vector<std::uint8_t>> payloads(2,
                                                        std::vector<std::uint8_t>(payload_bytes));
        for (std::vector<std::uint8_t>& payload : payloads)
            for (std::uint8_t& byte : payload)
                byte = static_cast<std::uint8_t>(random.uniform() * 256.0);
        const auto share = [&](std::uint16_t a, std::uint16_t b, std::size_t payload) {
            return shareOf(sealedData(a, payloads[payload], key, codec, spec),
                           sealedData(b, payloads[payload], key, codec, spec));
        };
        double most = 0.0;
        for (std::size_t payload = 0; payload < payloads.size(); ++payload) {
            for (unsigned k = 0; k < 16; ++k) {
                const auto seq = static_cast<std::uint16_t>((1U << k) - 1U);
                most = std::max(most, share(seq, static_cast<std::uint16_t>(seq + 1), payload));
            }
            for (std::uint16_t a = 0; a < 16; ++a)
                for (std::uint16_t b = a + 1; b < 16; ++b)
                    most = std::max(most, share(a, b, payload));
        }
        CHECK(most < halfway);
    }
}

}  // namespace ultra::rx
