#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <vector>

#include "check.hpp"
#include "codec_support.hpp"
#include "fec/codec.hpp"
#include "fec/rs16.hpp"

namespace ultra::fec {

namespace {

using test::bpskAwgn;
using test::fromHex;
using test::Gaussian;

constexpr CodeSpec kCall = kCallSignatureCode;
constexpr CodeSpec kAnswer = kAnswerSignatureCode;

// The hash's 24 bits known, the rest free (wire's signature layout: the hash first).
constexpr std::array<std::uint8_t, 4> kHashMask{0xFF, 0xFF, 0xFF, 0x00};

bool acceptAll(std::span<const std::uint8_t> /*info*/, const void* /*context*/) {
    return true;
}
constexpr InfoCheck kAnyBlock{acceptAll, nullptr};

std::vector<std::uint8_t> wordOf(const CodeSpec& spec, std::vector<std::uint8_t> info) {
    std::vector<std::uint8_t> air(airBytes(spec));
    Codec(spec).encode(info, air);
    return air;
}

// Noise-free soft bits of `air`, 16 nats each: one clean symbol alone clears the threshold
// (ln(16 / 1e-4) = 12.0 nats).
std::vector<Llr> clean(std::span<const std::uint8_t> air) {
    std::vector<Llr> llrs(kCall.air_bits);
    for (std::size_t a = 0; a < llrs.size(); ++a)
        llrs[a] = ((air[a / 8] >> (7 - a % 8)) & 1) != 0 ? -16.0F : 16.0F;
    return llrs;
}

// `spec`'s decode of `llrs` with `hash` (its first three bytes) known.
DecodeOutcome decodeUnder(const CodeSpec& spec, std::span<const Llr> llrs,
                          std::span<const std::uint8_t> hash, std::vector<std::uint8_t>& info) {
    const std::vector<std::uint8_t> values{hash[0], hash[1], hash[2], 0};
    info.assign(infoBytes(spec), 0);
    return Codec(spec).decode(llrs, kAnyBlock, info, {.values = values, .mask = kHashMask});
}

// Symbols in which two signatures differ: their inner words (14 air bits each) differ.
std::size_t differingSymbols(std::span<const std::uint8_t> a, std::span<const std::uint8_t> b) {
    std::size_t differ = 0;
    for (std::size_t s = 0; s < kCall.air_bits / kRs16SymbolAirBits; ++s) {
        bool same = true;
        for (std::size_t j = s * kRs16SymbolAirBits; j < (s + 1) * kRs16SymbolAirBits; ++j)
            same = same && ((a[j / 8] ^ b[j / 8]) >> (7 - j % 8) & 1U) == 0;
        differ += static_cast<std::size_t>(!same);
    }
    return differ;
}

}  // namespace

// The vectors (an independent encoder's): GF(16) on x^4 + x + 1, alpha = 2, systematic, each word
// offset by its coset (the generator one degree down: g6 = 1793cac for the call, g5 = 1b4621 for
// the answer), each symbol in its 14-bit inner word. The call 0x123456 class 7 is the RS word
// 1234567111832e (without the coset, 1234567068bf82: Codex's encoder and mine agreed on it); the
// answers with code 1 and 2 are 123456710ac50f and 123456729292d8.
ULTRA_TEST(theSignatureWordsMatchTheirVectors) {
    CHECK(wordOf(kCall, {0x12, 0x34, 0x56, 0x70}) ==
          fromHex("aaa9999cccc787b4b5e1ed2d2aaaaaaaaaa01ff3336665e610"));
    CHECK(wordOf(kAnswer, {0x12, 0x34, 0x56, 0x71}) ==
          fromHex("aaa9999cccc787b4b5e1ed2d2aaa00019e61fe2d2d00034cb0"));
    CHECK(wordOf(kAnswer, {0x12, 0x34, 0x56, 0x72}) ==
          fromHex("aaa9999cccc787b4b5e1ed2d1999ab55999ab55999b54807f0"));
    CHECK(isValid(kCall) && isValid(kAnswer) && airBytes(kCall) == 25);
    CHECK((kCall != CodeSpec{.info_bits = 28, .air_bits = 196}));  // the family is part of a spec
    CHECK(Codec(kCall).systematicAirBits() == std::size_t{7} * kRs16SymbolAirBits &&
          Codec(kAnswer).systematicAirBits() == std::size_t{8} * kRs16SymbolAirBits);
    CHECK(Rs16Code(kCall).distance() == 8 && Rs16Code(kAnswer).distance() == 7);
    CHECK(Rs16Code(kCall).guardDistance() == 6 && Rs16Code(kAnswer).guardDistance() == 6);
}

// A call and an answer of the same station differ in at least 6 symbols, whatever their fields:
// without the cosets every call word was also an answer word (Codex). Sampled over random
// fields, the same hash in both: no pair comes closer than the guard.
ULTRA_TEST(aCallAndAnAnswerDifferInAtLeastTheGuard) {
    Gaussian random(16101);
    std::size_t closest = 14;
    for (int t = 0; t < 20'000; ++t) {
        const std::array<std::uint8_t, 3> hash{random.byte(), random.byte(), random.byte()};
        const auto call = wordOf(
            kCall, {hash[0], hash[1], hash[2], static_cast<std::uint8_t>(random.byte() & 0xF0U)});
        const auto answer = wordOf(kAnswer, {hash[0], hash[1], hash[2], random.byte()});
        closest = std::min(closest, differingSymbols(call, answer));
    }
    CHECK(closest >= 6);
}

// Known the hash, a clean signature decodes to its fields; the station's own answer, or a call
// to it, read as the other kind is refused (the coset keeps them 6 symbols apart).
ULTRA_TEST(aCleanSignatureDecodesAsItsOwnKindOnly) {
    const std::array<std::uint8_t, 3> hash{0xAB, 0xCD, 0xEF};
    const std::vector<std::uint8_t> call_info{0xAB, 0xCD, 0xEF, 0x30};
    const std::vector<std::uint8_t> answer_info{0xAB, 0xCD, 0xEF, 0x31};
    const auto call = clean(wordOf(kCall, call_info));
    const auto answer = clean(wordOf(kAnswer, answer_info));
    std::vector<std::uint8_t> info;
    CHECK(decodeUnder(kCall, call, hash, info).stop == DecodeStop::Accepted && info == call_info);
    CHECK(decodeUnder(kAnswer, answer, hash, info).stop == DecodeStop::Accepted &&
          info == answer_info);
    CHECK(decodeUnder(kCall, answer, hash, info).stop != DecodeStop::Accepted);
    CHECK(decodeUnder(kAnswer, call, hash, info).stop != DecodeStop::Accepted);
}

// A signature faded in as many symbols as the guard cannot be told from another word that
// differs exactly there: refused. One symbol fewer, the rest clean, it decodes.
ULTRA_TEST(aSignatureFadedInTheGuardsSymbolsIsRefused) {
    const std::array<std::uint8_t, 3> hash{0x12, 0x34, 0x56};
    const std::vector<std::uint8_t> sent{0x12, 0x34, 0x56, 0x70};
    std::vector<std::uint8_t> info;
    for (const std::size_t faded : {std::size_t{5}, std::size_t{6}}) {
        std::vector<Llr> llrs = clean(wordOf(kCall, sent));
        std::fill_n(llrs.begin() + 2 * kRs16SymbolAirBits, faded * kRs16SymbolAirBits,
                    0.0F);  // symbols 2 .. 2 + faded
        const auto outcome = decodeUnder(kCall, llrs, hash, info);
        CHECK((outcome.stop == DecodeStop::Accepted) == (faded < 6));
        // With five erasures the sixth symbol still differs in at least seven
        // inner bits at 16 nats each. With six the entire guard has zero evidence.
        const double score = faded == 5 ? 7.0 * 16.0 : 0.0;
        const double threshold = std::log(16.0 / kRs16FalseAcceptance);
        CHECK(outcome.margin && std::abs(*outcome.margin - (score - threshold)) < 1e-10);
    }
}

// Another station's call, heard at any SNR, is never taken for ours: 0 of 4,000 under the
// 1e-4 bound (calibrated BPSK LLRs, Eb/N0 -2 .. 10 dB per information bit).
ULTRA_TEST(aCallToAnotherStationIsRefused) {
    Gaussian noise(16102);
    const std::array<std::uint8_t, 3> ours{0x12, 0x34, 0x56};
    std::size_t accepted = 0;
    std::vector<std::uint8_t> info;
    for (int t = 0; t < 4'000; ++t) {
        const std::vector<std::uint8_t> theirs{noise.byte(), noise.byte(), noise.byte(),
                                               static_cast<std::uint8_t>(noise.byte() & 0xF0U)};
        const auto llrs = bpskAwgn(wordOf(kCall, theirs), kCall, -2.0 + 3.0 * (t % 5), noise);
        accepted += static_cast<std::size_t>(decodeUnder(kCall, llrs, ours, info).stop ==
                                             DecodeStop::Accepted);
    }
    CHECK(accepted == 0);
}

// Too many free bits is no search; soft bits with no evidence are no frame.
ULTRA_TEST(aDecodeNeedsItsKnownBitsAndSomeEvidence) {
    const auto llrs = clean(wordOf(kAnswer, {0x12, 0x34, 0x56, 0x71}));
    std::vector<std::uint8_t> info(4);
    const DecodeOutcome blind = Codec(kAnswer).decode(llrs, kAnyBlock, info);
    CHECK(blind.stop == DecodeStop::Converged && blind.iterations == 0 && !blind.margin);
    const std::array<std::uint8_t, 3> hash{0x12, 0x34, 0x56};
    const std::vector<Llr> silent(kAnswer.air_bits, 0.0F);
    const auto quiet = decodeUnder(kAnswer, silent, hash, info);
    CHECK(quiet.stop == DecodeStop::NoEnergy && !quiet.margin);
    const InfoCheck none{[](std::span<const std::uint8_t>, const void*) { return false; }, nullptr};
    const std::array<std::uint8_t, 4> values{0x12, 0x34, 0x56, 0};
    const auto refused =
        Codec(kAnswer).decode(llrs, none, info, {.values = values, .mask = kHashMask});
    CHECK(refused.stop == DecodeStop::Converged && refused.iterations == 1 && !refused.margin);
    std::vector<Llr> posterior(kAnswer.air_bits);
    Codec(kAnswer).decode(llrs, kAnyBlock, info, {}, posterior);
    CHECK(posterior == llrs);  // no extrinsic evidence
}

// The detection curve on AWGN (calibrated BPSK LLRs), a call at each Es/N0 per air bit, 400
// trials, its own hash known. Every air bit of a spread frame carries the same energy, so a
// signature and frame 3 compare at one Es/N0: frame 3 decodes 99 % at about +2.7 dB (160/224) and
// -0.9 dB (160/336) on the same model. Printed for the record; pinned where it is certain.
ULTRA_TEST(aCallIsDetectedAboveItsFloorOnAwgn) {
    Gaussian noise(16103);
    const std::array<std::uint8_t, 3> hash{0x12, 0x34, 0x56};
    const std::vector<std::uint8_t> sent{0x12, 0x34, 0x56, 0x70};
    const auto air = wordOf(kCall, sent);
    std::vector<std::uint8_t> info;
    const double per_info_bit = 10.0 * std::log10(static_cast<double>(kCall.air_bits) /
                                                  static_cast<double>(kCall.info_bits));
    for (const double esn0 : {-6.0, -4.0, -2.0, 0.0}) {
        int detected = 0;
        for (int t = 0; t < 400; ++t) {
            const auto llrs = bpskAwgn(air, kCall, esn0 + per_info_bit, noise);
            detected += static_cast<int>(
                decodeUnder(kCall, llrs, hash, info).stop == DecodeStop::Accepted && info == sent);
        }
        std::printf("call Es/N0 %+.0f dB per air bit: %d/400 detected\n", esn0, detected);
        if (esn0 >= 0.0) CHECK(detected == 400);
    }
}

}  // namespace ultra::fec
