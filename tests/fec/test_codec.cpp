#include <algorithm>
#include <cstdint>
#include <vector>

#include "base/bits.hpp"
#include "check.hpp"
#include "codec_support.hpp"
#include "fec/codec.hpp"

namespace ultra::fec {

namespace {

using test::checkFor;
using test::fromHex;

// Blocks and air bits produced by the turbo code this module ports (its encoder, the same block).
struct Vector {
    CodeSpec spec;
    const char* block;
    const char* air;
};
constexpr Vector kPortedVectors[] = {
    {{160, 648},
     "c7fa6f3fe382bf0d9c9fa20138750e65ae02fa33",
     "1e7ab880dbfea8f7e897966e5052f1b20907b41ec016b68ead05580893349630aa6c808fadf308a5ddcb58c42b4ca"
     "be08e23e862353e2f85555037f88488a866b8d8df3d542c0bef1bebc1dade59a9e4da"},
    {{320, 1296},
     "c7fa6f3fe382bf0d9c9fa20138750e651351cf4dcfa6ee23a9d5ae70d7d433b1928a574271ae1af1",
     "a1e155ec2d1bf7cb3dcef732a18fa65c9eb2b030b01221ae7d286d375a34343358ba537bbe6d83fa19ab174bc248"
     "bbb0d88936219fd1b4209c7692e7f7d7b8a17b601a74fe43d7183c7a6ec62d5c0f7b949f168dc81d384ea635ff72"
     "c14f4f1ffa65822238a5a3a61d13c1342598436272efddbf468cc2be5b116e684f10ebb573dfcaca57a36a1ece92"
     "c3ef30c335193f55bf54a7defdebbe8a3e01567b16c47472"},
};

bool neverAccepts(std::span<const std::uint8_t> /*info*/, const void* /*context*/) {
    return false;
}

std::vector<std::uint8_t> encoded(const Codec& codec, const std::vector<std::uint8_t>& block) {
    std::vector<std::uint8_t> air(codec.spec().air_bits / 8);
    codec.encode(block, air);
    return air;
}

// Noiseless LLRs of packed air bits, at unit magnitude.
std::vector<Llr> clean(const std::vector<std::uint8_t>& air) {
    std::vector<Llr> llrs(air.size() * 8);
    for (std::size_t a = 0; a < llrs.size(); ++a)
        llrs[a] = bitOf(air, a) != 0 ? -1.0F : 1.0F;
    return llrs;
}

}  // namespace

ULTRA_TEST(encoderMatchesThePortedCode) {
    for (const Vector& v : kPortedVectors) {
        const Codec codec(v.spec);
        CHECK(encoded(codec, fromHex(v.block)) == fromHex(v.air));
    }
}

ULTRA_TEST(validityIsTheRateMatchingRange) {
    CHECK(isValid({160, 648}));
    CHECK(isValid({160, 176}));   // K + 12 rounded up to whole bytes
    CHECK(isValid({160, 968}));   // the last whole byte under 6K + 12 = 972
    CHECK(!isValid({160, 168}));  // no room for the tails
    CHECK(!isValid({160, 976}));  // more repetition than one extra copy of every stream
    CHECK(!isValid({164, 648}));  // not whole bytes
    CHECK(!isValid({0, 648}));
}

ULTRA_TEST(noiselessFramesDecodeInOneIteration) {
    // The control frames, a DQPSK-sized robust frame and a large data frame.
    const CodeSpec specs[] = {{160, 648}, {320, 648}, {320, 1296}, {448, 1952}, {2592, 5184}};
    test::Gaussian source(7);
    for (const CodeSpec& spec : specs) {
        Codec codec(spec);
        std::vector<std::uint8_t> block(spec.info_bits / 8);
        for (auto& b : block)
            b = source.byte();
        std::vector<std::uint8_t> info(block.size());
        const DecodeOutcome out = codec.decode(clean(encoded(codec, block)), checkFor(block), info);
        CHECK(out.stop == DecodeStop::Accepted && !out.margin);
        CHECK(out.iterations == 1);
        CHECK(info == block);
    }
}

ULTRA_TEST(silenceCarriesNoEnergy) {
    Codec codec({160, 648});
    const std::vector<Llr> zeros(648, 0.0F);
    std::vector<std::uint8_t> info(20, 0xFF);
    const DecodeOutcome out = codec.decode(zeros, {neverAccepts, nullptr}, info);
    CHECK(out.stop == DecodeStop::NoEnergy);
    CHECK(out.iterations == 0);
    CHECK(std::all_of(info.begin(), info.end(), [](std::uint8_t b) { return b == 0; }));
}

ULTRA_TEST(decodingIgnoresAUniformScale) {
    Codec codec({160, 648});
    test::Gaussian noise(11);
    std::vector<std::uint8_t> block(20);
    for (auto& b : block)
        b = noise.byte();
    const std::vector<Llr> llrs = test::bpskAwgn(encoded(codec, block), codec.spec(), 1.0, noise);
    std::vector<std::uint8_t> reference(20);
    const DecodeOutcome base = codec.decode(llrs, checkFor(block), reference);
    for (const float scale : {0.01F, 100.0F}) {
        std::vector<Llr> scaled(llrs);
        for (Llr& v : scaled)
            v *= scale;
        std::vector<std::uint8_t> info(20);
        const DecodeOutcome out = codec.decode(scaled, checkFor(block), info);
        CHECK(out.stop == base.stop);
        CHECK(out.iterations == base.iterations);
        CHECK(info == reference);
    }
}

ULTRA_TEST(aRefusingCheckStillReturnsTheDecisions) {
    Codec codec({320, 648});
    const std::vector<std::uint8_t> block(40, 0x5A);
    std::vector<std::uint8_t> info(40);
    const DecodeOutcome out =
        codec.decode(clean(encoded(codec, block)), {neverAccepts, nullptr}, info);
    // Clean soft bits converge at once; the decoder stops when its decisions stop moving.
    CHECK(out.stop == DecodeStop::Converged);
    CHECK(out.iterations == 3);
    CHECK(info == block);
    CHECK(out.half_agreement > 0.99F);
}

ULTRA_TEST(knownBitsComeBackAsGiven) {
    // Even against soft bits that contradict them: known bits are certain, wherever they lie.
    Codec codec({160, 648});
    const std::vector<std::uint8_t> block(20, 0x00);
    std::vector<std::uint8_t> values(20, 0x00);
    std::vector<std::uint8_t> mask(20, 0x00);
    values[0] = 0xA5;  // byte 0 known as A5
    mask[0] = 0xFF;
    values[9] = 0x81;  // bits 0 and 7 of byte 9 known as 1, the rest of it free
    mask[9] = 0x81;
    values[19] = 0x0F;  // byte 19's low nibble known as 1111
    mask[19] = 0x0F;
    std::vector<std::uint8_t> info(20);
    codec.decode(clean(encoded(codec, block)), {neverAccepts, nullptr}, info, {values, mask});
    CHECK(info[0] == 0xA5);
    CHECK(info[9] == 0x81);
    CHECK(info[19] == 0x0F);
}

}  // namespace ultra::fec
