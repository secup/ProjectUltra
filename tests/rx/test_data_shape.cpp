#include <array>
#include <cstddef>

#include "base/rung.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "phy/robust.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"

namespace ultra::rx {

// Every robust rung's data shape is a code fec builds, in whole symbols of the rung's modulation,
// at exactly the rung's rate: 16-FSK R1/4 {480, 1920} 10.24 s, 16-FSK R1/2 {480, 960} 5.12 s,
// DQPSK R1/4 {480, 1920} with its reference 2.58 s.
ULTRA_TEST(everyRobustRungCarriesOneDataBlock) {
    constexpr std::array<std::size_t, 3> kAir{1920, 960, 1920};
    constexpr SampleTime kSymbol = 1024;
    constexpr std::array<SampleTime, 3> kSamples{480 * kSymbol, 240 * kSymbol, 121 * kSymbol};
    std::size_t robust = 0;
    for (const Rung& rung : kRungs) {
        if (rung.waveform == Waveform::Ofdm) continue;
        const RobustShape shape = robustDataShape(rung);
        CHECK(shape.modulation == rung.modulation && shape.code.info_bits == kDataInfoBits);
        CHECK(fec::isValid(shape.code));
        CHECK(shape.code.air_bits % phy::robustBitsPerSymbol(shape.modulation) == 0);
        CHECK(shape.code.info_bits * rung.rate.denominator ==
              shape.code.air_bits * rung.rate.numerator);
        if (robust < kAir.size()) {
            CHECK(shape.code.air_bits == kAir[robust]);
            CHECK(frameSamples(shape) == kSamples[robust]);
        }
        ++robust;
    }
    CHECK(robust == kAir.size());
}

}  // namespace ultra::rx
