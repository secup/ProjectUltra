#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/bits.hpp"
#include "check.hpp"
#include "codec_support.hpp"
#include "fec/codec.hpp"
#include "fec/turbo_tables.hpp"

namespace ultra::fec {

namespace {

using test::checkFor;

// The kinds of decoder slot an air bit can carry (turbo_tables.hpp's layout).
enum Kind : std::uint8_t { Systematic, Parity1, Parity2, Tail1, Tail2, kKinds };

Kind kindOf(std::uint32_t slot, std::size_t k) {
    if (slot < k) return Systematic;
    if (slot < 2 * k) return Parity1;
    if (slot < 3 * k) return Parity2;
    return slot - 3 * k < kTailBits / 2 ? Tail1 : Tail2;
}

int airBit(std::span<const std::uint8_t> air, std::size_t a) {
    return bitOf(air, a);
}

bool neverAccepts(std::span<const std::uint8_t> /*info*/, const void* /*context*/) {
    return false;
}

// Punctured (R1/2 and R3/4 of a data frame) and repeated (the control frames) codes.
constexpr std::array<CodeSpec, 4> kSpecs = {CodeSpec{2592, 5184}, CodeSpec{3888, 5184},
                                            CodeSpec{160, 648}, CodeSpec{320, 1296}};

struct Sent {
    std::vector<std::uint8_t> block;
    std::vector<std::uint8_t> air;
};

Sent sent(const Codec& codec, test::Gaussian& source) {
    Sent s{std::vector<std::uint8_t>(codec.spec().info_bits / 8),
           std::vector<std::uint8_t>(codec.spec().air_bits / 8)};
    for (auto& b : s.block)
        b = source.byte();
    codec.encode(s.block, s.air);
    return s;
}

// Decodes `llrs` without and with the posterior, checks the two report the same, and returns
// the stop.
DecodeStop decodedBothWays(Codec& codec, const Sent& s, const std::vector<Llr>& llrs) {
    std::vector<std::uint8_t> plain(s.block.size());
    std::vector<std::uint8_t> with(s.block.size());
    std::vector<Llr> posterior(codec.spec().air_bits);
    const DecodeOutcome a = codec.decode(llrs, checkFor(s.block), plain);
    const DecodeOutcome b = codec.decode(llrs, checkFor(s.block), with, {}, posterior);
    CHECK(a.stop == b.stop && a.iterations == b.iterations);
    CHECK(a.half_agreement == b.half_agreement && plain == with);
    return a.stop;
}

}  // namespace

// Every air bit's posterior is the bit sent, from the code alone where the channel says nothing:
// noiseless air with every tail bit erased and a share of the rest (one in 5 at the lower rates,
// none at R3/4), each slot kind on the air checked on erased bits. A posterior read from the
// wrong slot, stream or step is a coin toss on those.
ULTRA_TEST(everyAirBitsPosteriorIsTheBitSent) {
    test::Gaussian source(31);
    for (const CodeSpec& spec : kSpecs) {
        Codec codec(spec);
        const TurboTables tables = buildTurboTables(spec.info_bits, spec.air_bits);
        const Sent s = sent(codec, source);
        const bool dense = spec.air_bits >= 2 * spec.info_bits;
        std::vector<Llr> llrs(spec.air_bits);
        std::array<int, kKinds> erased{};
        std::array<int, kKinds> right{};
        std::vector<Llr> posterior(spec.air_bits);
        for (std::size_t a = 0; a < spec.air_bits; ++a) {
            const Kind kind = kindOf(tables.air_slot[a], spec.info_bits);
            const bool erase = kind == Tail1 || kind == Tail2 || (dense && a % 5 == 2);
            llrs[a] = erase ? 0.0F : (airBit(s.air, a) != 0 ? -1.0F : 1.0F);
        }
        std::vector<std::uint8_t> info(s.block.size());
        const DecodeOutcome out = codec.decode(llrs, checkFor(s.block), info, {}, posterior);
        CHECK(out.stop == DecodeStop::Accepted);
        for (std::size_t a = 0; a < spec.air_bits; ++a) {
            const bool zero = airBit(s.air, a) == 0;
            CHECK(posterior[a] != 0.0F && (posterior[a] > 0.0F) == zero);
            if (llrs[a] != 0.0F) continue;
            const Kind kind = kindOf(tables.air_slot[a], spec.info_bits);
            ++erased[kind];
            right[kind] += posterior[a] != 0.0F && (posterior[a] > 0.0F) == zero ? 1 : 0;
        }
        CHECK(erased[Tail1] > 0 && erased[Tail2] > 0);
        if (dense) CHECK(erased[Systematic] > 0 && erased[Parity1] > 0 && erased[Parity2] > 0);
        CHECK(right == erased);
    }
}

// Every copy of a repeated slot carries the slot's one posterior.
ULTRA_TEST(aRepeatedSlotsCopiesShareItsPosterior) {
    test::Gaussian source(37);
    const CodeSpec spec{160, 968};  // close to two copies of every slot
    Codec codec(spec);
    const TurboTables tables = buildTurboTables(spec.info_bits, spec.air_bits);
    const Sent s = sent(codec, source);
    const std::vector<Llr> llrs = test::bpskAwgn(s.air, spec, 1.0, source);
    std::vector<std::uint8_t> info(s.block.size());
    std::vector<Llr> posterior(spec.air_bits);
    (void)codec.decode(llrs, {neverAccepts, nullptr}, info, {}, posterior);
    std::vector<int> copies(3 * spec.info_bits + kTailBits, 0);
    std::vector<Llr> first(copies.size(), 0.0F);
    int repeated = 0;
    for (std::size_t a = 0; a < spec.air_bits; ++a) {
        const std::uint32_t slot = tables.air_slot[a];
        if (copies[slot]++ == 0) {
            first[slot] = posterior[a];
            continue;
        }
        ++repeated;
        CHECK(posterior[a] == first[slot]);
    }
    CHECK(repeated > 300);
}

// Asking for the posterior changes nothing the decode reports: the same stop, iterations,
// agreement and decisions on the same soft bits, over Eb/N0 from hopeless to clean (each stop
// seen), at a punctured and a repeated code.
ULTRA_TEST(thePosteriorLeavesTheDecodeAsItWas) {
    test::Gaussian source(41);
    std::array<int, 4> stops{};
    for (const CodeSpec& spec : {CodeSpec{2592, 5184}, CodeSpec{320, 1296}}) {
        Codec codec(spec);
        for (const double ebn0 : {-1.0, 0.5, 1.0, 1.5, 3.0}) {
            for (int trial = 0; trial < 3; ++trial) {
                const Sent s = sent(codec, source);
                ++stops[static_cast<std::size_t>(
                    decodedBothWays(codec, s, test::bpskAwgn(s.air, spec, ebn0, source)))];
            }
        }
    }
    CHECK(stops[static_cast<std::size_t>(DecodeStop::Accepted)] > 0);
    CHECK(stops[static_cast<std::size_t>(DecodeStop::Exhausted)] +
              stops[static_cast<std::size_t>(DecodeStop::Converged)] >
          0);
}

// An accepted noisy frame's posteriors correct the channel's wrong bits: every air bit's sign is
// the bit sent, where some soft bits said otherwise.
ULTRA_TEST(anAcceptedFramesPosteriorCorrectsTheChannel) {
    test::Gaussian source(43);
    const CodeSpec spec{2592, 5184};
    Codec codec(spec);
    const Sent s = sent(codec, source);
    const std::vector<Llr> llrs = test::bpskAwgn(s.air, spec, 2.0, source);
    std::vector<std::uint8_t> info(s.block.size());
    std::vector<Llr> posterior(spec.air_bits);
    CHECK(codec.decode(llrs, checkFor(s.block), info, {}, posterior).stop == DecodeStop::Accepted);
    int wrong_in = 0;
    int wrong_out = 0;
    for (std::size_t a = 0; a < spec.air_bits; ++a) {
        const bool zero = airBit(s.air, a) == 0;
        wrong_in += (llrs[a] > 0.0F) != zero ? 1 : 0;
        wrong_out += (posterior[a] > 0.0F) != zero ? 1 : 0;
    }
    CHECK(wrong_in > 100);
    CHECK(wrong_out == 0);
}

// A known information bit's posterior is certain, on every air bit that carries it; a frame with
// no energy leaves the posterior zero.
ULTRA_TEST(knownBitsAreCertainAndNoEnergyLeavesZero) {
    test::Gaussian source(47);
    const CodeSpec spec{160, 648};
    Codec codec(spec);
    const TurboTables tables = buildTurboTables(spec.info_bits, spec.air_bits);
    const Sent s = sent(codec, source);
    const std::vector<std::uint8_t> mask = {0xff, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                            0,    0, 0, 0, 0, 0, 0, 0, 0, 0};
    const std::vector<Llr> llrs = test::bpskAwgn(s.air, spec, 0.0, source);
    std::vector<std::uint8_t> info(s.block.size());
    std::vector<Llr> posterior(spec.air_bits);
    (void)codec.decode(llrs, {neverAccepts, nullptr}, info, {.values = s.block, .mask = mask},
                       posterior);
    int carried = 0;
    for (std::size_t a = 0; a < spec.air_bits; ++a) {
        if (tables.air_slot[a] >= 8) continue;
        ++carried;
        CHECK(std::isinf(posterior[a]) && (posterior[a] > 0.0F) == (airBit(s.air, a) == 0));
    }
    CHECK(carried >= 8);
    std::vector<Llr> silent(spec.air_bits, 0.0F);
    std::vector<Llr> zeroed(spec.air_bits, 5.0F);
    CHECK(codec.decode(silent, {neverAccepts, nullptr}, info, {}, zeroed).stop ==
          DecodeStop::NoEnergy);
    for (const Llr v : zeroed)
        CHECK(v == 0.0F);
}

}  // namespace ultra::fec
