#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"

namespace ultra {

ULTRA_TEST(decibelsRoundTrip) {
    CHECK_NEAR(dbFromPowerRatio(100.0), 20.0, 1e-12);
    CHECK_NEAR(dbFromAmplitudeRatio(10.0), 20.0, 1e-12);
    for (int step = -8; step <= 8; ++step) {
        const double db = 5.0 * step;
        CHECK_NEAR(dbFromPowerRatio(powerRatioFromDb(db)), db, 1e-9);
        CHECK_NEAR(dbFromAmplitudeRatio(amplitudeRatioFromDb(db)), db, 1e-9);
    }
}

ULTRA_TEST(powerAndAmplitudeAgree) {
    // A power ratio is the square of its amplitude ratio: the same dB either way.
    CHECK_NEAR(dbFromPowerRatio(4.0), dbFromAmplitudeRatio(2.0), 1e-12);
}

ULTRA_TEST(sampleClockConversions) {
    CHECK(samplesFromSeconds(1.0) == 48000);
    CHECK(samplesFromSeconds(0.002) == 96);  // the wideband OFDM cyclic prefix
    CHECK_NEAR(secondsFromSamples(24000), 0.5, 1e-12);
    // A day of audio stays exact in 64 bits.
    CHECK(samplesFromSeconds(86400.0) == static_cast<SampleTime>(86400) * 48000);
}

}  // namespace ultra
