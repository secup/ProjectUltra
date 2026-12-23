#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <vector>

#include "base/bits.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "fec/llr.hpp"
#include "phy/ofdm.hpp"
#include "phy/robust.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::rx {

// Every robust rung's data shape is a code fec builds, in whole symbols of the rung's modulation,
// at exactly the rung's rate: spread R3/14 {480, 2240} 10.24 s (160 blocks of 14 bits, 3072
// samples each: 16-FSK R1/4's airtime, which rung 1 carried before the spread modem), spread R3/7
// {480, 1120} 5.12 s (80 blocks: 16-FSK R1/2's, rung 2's before), DQPSK R1/4 {480, 1920} with its
// reference 2.58 s.
ULTRA_TEST(everyRobustRungCarriesOneDataBlock) {
    constexpr std::array<std::size_t, 3> kAir{2240, 1120, 1920};
    constexpr SampleTime kSymbol = 1024;
    constexpr std::array<SampleTime, 3> kSamples{480 * kSymbol, 240 * kSymbol, 121 * kSymbol};
    std::size_t robust = 0;
    for (const Rung& rung : kRungs) {
        if (rung.waveform == Waveform::Ofdm) continue;
        const RobustShape shape = robustDataShape(rung);
        CHECK(shape.modulation == rung.modulation && shape.code.info_bits == kDataInfoBits);
        CHECK(fec::isValid(shape.code));
        CHECK(shape.code.air_bits % phy::robustBitsPerSymbol(Band::Wide, shape.modulation) == 0);
        CHECK(shape.code.info_bits * rung.rate.denominator ==
              shape.code.air_bits * rung.rate.numerator);
        if (robust < kAir.size()) {
            CHECK(shape.code.air_bits == kAir[robust]);
            CHECK(frameSamples(Band::Wide, shape) == kSamples[robust]);
        }
        ++robust;
    }
    CHECK(robust == kAir.size());
}

// Every rung's data shape names it back, so no two rungs share a shape; any other shape names none.
ULTRA_TEST(everyRungsDataShapeNamesItBack) {
    for (const Rung& rung : kRungs) {
        if (rung.waveform == Waveform::Ofdm) {
            CHECK(rungOfShape(rung.modulation, ofdmDataCode(rung)) == rung.code);
        } else {
            const RobustShape shape = robustDataShape(rung);
            CHECK(rungOfShape(shape.modulation, shape.code) == rung.code);
        }
    }
    const Rung& last = kRungs.back();
    const fec::CodeSpec code =
        last.waveform == Waveform::Ofdm ? ofdmDataCode(last) : robustDataShape(last).code;
    CHECK(
        !rungOfShape(last.modulation, {.info_bits = code.info_bits - 8, .air_bits = code.air_bits})
             .has_value());
}

// DATA is its shape or code, never its size: every rung's data shape and code read as data, and a
// code with a data frame's information size at another air size (what a control frame of a data
// frame's size would be) does not, where a size test called it data.
ULTRA_TEST(dataIsAShapeNotASize) {
    for (const Rung& rung : kRungs) {
        const RobustShape shape =
            rung.waveform == Waveform::Ofdm
                ? RobustShape{.modulation = rung.modulation, .code = ofdmDataCode(rung)}
                : robustDataShape(rung);
        CHECK(isDataShape(shape.modulation, shape.code));
        CHECK(isDataCode(shape.code));
        const fec::CodeSpec same_size{.info_bits = shape.code.info_bits,
                                      .air_bits = shape.code.air_bits + 648};
        CHECK(!isDataCode(same_size) && !isDataShape(shape.modulation, same_size));
    }
}

namespace {

bool sameBlock(std::span<const std::uint8_t> info, const void* context) {
    const auto* sent = static_cast<const std::vector<std::uint8_t>*>(context);
    return std::equal(info.begin(), info.end(), sent->begin(), sent->end());
}

// A noiseless round trip through fec at `code`: whether the block sent comes back.
bool roundTrips(const fec::CodeSpec& code) {
    fec::Codec codec(code);
    std::vector<std::uint8_t> info(code.info_bits / 8);
    for (std::size_t i = 0; i < info.size(); ++i)
        info[i] = static_cast<std::uint8_t>(i * 73U + 19U);
    std::vector<std::uint8_t> air(code.air_bits / 8);
    codec.encode(info, air);
    std::vector<fec::Llr> llrs(code.air_bits);
    for (std::size_t a = 0; a < llrs.size(); ++a)
        llrs[a] = bitOf(air, a) != 0 ? -4.0F : 4.0F;
    std::vector<std::uint8_t> decoded(info.size());
    const fec::DecodeOutcome outcome =
        codec.decode(llrs, {.accepts = &sameBlock, .context = &info}, decoded);
    return outcome.stop == fec::DecodeStop::Accepted && decoded == info;
}

}  // namespace

// Every OFDM rung's data member on both geometries: phy builds its shape; its code
// carries whole bytes, no more than the rung's rate allows, is one fec builds and round-trips, and
// leaves wire a positive payload. Wideband QPSK R1/4 {1296, 5184} and 64QAM R3/4 {11664, 15552}
// are pinned.
ULTRA_TEST(everyOfdmRungHasOneDataMember) {
    std::size_t members = 0;
    for (const phy::OfdmGeometry* g : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        for (const Rung& rung : kRungs) {
            if (rung.waveform != Waveform::Ofdm) continue;
            const std::optional<OfdmDataShape> data = ofdmDataShape(*g, rung.code);
            CHECK(data.has_value());
            if (!data) continue;
            const fec::CodeSpec& code = data->code;
            CHECK(data->shape.air_bits == code.air_bits);
            CHECK(code.air_bits ==
                  phy::kOfdmMemberCells * static_cast<std::size_t>(bitsPerSymbol(rung.modulation)));
            CHECK(code.info_bits % 8 == 0);
            CHECK(code.info_bits * rung.rate.denominator <= code.air_bits * rung.rate.numerator);
            CHECK(fec::isValid(code));
            CHECK(roundTrips(code));
            CHECK(wire::dataCapacityBytes(wire::contentBytes(code.info_bits / 8)) > 0);
            ++members;
        }
    }
    CHECK(members == 20);
    const std::optional<OfdmDataShape> r4 = ofdmDataShape(phy::kWideOfdm, {4});
    const std::optional<OfdmDataShape> r13 = ofdmDataShape(phy::kWideOfdm, {13});
    CHECK(r4 && r4->code.info_bits == 1296 && r4->code.air_bits == 5184);
    CHECK(r13 && r13->code.info_bits == 11664 && r13->code.air_bits == 15552);
    CHECK(!ofdmDataShape(phy::kWideOfdm, {3}).has_value());
}

}  // namespace ultra::rx
