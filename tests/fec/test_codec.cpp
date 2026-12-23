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

// Blocks and air bits produced by a second encoder, written apart from this one.
struct Vector {
    CodeSpec spec;
    const char* block;
    const char* air;
};
constexpr Vector kVectors[] = {
    {{160, 648},
     "c7fa6f3fe382bf0d9c9fa20138750e65ae02fa33",
     "1e7bba80ddfcb8f5e8d7066e5852f1b28107b43acc16be8eac055c2897349630aafd808fadb30805fcf24cc52bc4"
     "eba08ab3e0661db6af81654037fc8688a427b8fcde3c5c2c4fa7136b41dade19edec5a"},
    {{320, 1296},
     "c7fa6f3fe382bf0d9c9fa20138750e651351cf4dcfa6ee23a9d5ae70d7d433b1928a574271ae1af1",
     "a180554c2d0ff7693de7f532a1afa6389cb8e134b03a39be5d386d3b5a3434b378bb555bb64d83ea19a9474bc248"
     "3f94588836209dd1bc209e7492c7b6dd38abfbe21a75fa60d71838686ec62d5d0fab0497378dcc1d3d46a635ef72"
     "c1cd5b0ffa6582e2b8b529a75f13c57c2598434270aeddff468cc6becb3176684e11eb7572d54b4a57e1521d8eb2"
     "d2ef38ca05193f559f54a5deefebaeca3e011e6b16c4257a"},
    {{160, 672},
     "c7fa6f3fe382bf0d9c9fa20138750e65ae02fa33",
     "3aba3b8106ba309ea704c185e7e2854e58867d72416e5f5ad4623fcdc789196b65f6d74e84c7b6664e7559f29341"
     "abae738c3bd7d2524c410c01ce4325fd74132669b2bed9c80944d44bfd09cf037fd7ee6c4086"},
    {{320, 1344},
     "c7fa6f3fe382bf0d9c9fa20138750e651351cf4dcfa6ee23a9d5ae70d7d433b1928a574271ae1af1",
     "7a9e329828f6fefd13ec4b025274e4b15280d934f1e1ada327cc18cba3d0717a72f0facd915932a038353bee1262"
     "1dfd01637d93b0b81c535d36a4b37276dea967bd5bc479c12b5e2f0b74e6f956552fc2205c75565e83b6654e7d79"
     "5bf27633610276f140a6474a456b4e96dbd1eada882e3640fd1c75f44bc861da21ad76e749e98e774f6696cdbc83"
     "ce91b6f342adb2f1f03ff1fe7ef8a3478ea83e2cf7a222e4148c1b957396"},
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

ULTRA_TEST(encoderMatchesASecondEncoder) {
    for (const Vector& v : kVectors) {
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
    CHECK(isValid({65'536, 131'088}));  // the longest block
    CHECK(!isValid({65'544, 131'104}));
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
