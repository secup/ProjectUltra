#include <cmath>
#include <cstddef>
#include <limits>

#include "check.hpp"
#include "rate/chirp_choice.hpp"

namespace ultra::rate {

// The table is the measurement: its points as measured, linear between them, nothing assumed
// below the lowest point, the last share above the highest.
ULTRA_TEST(theShortChirpsExtraMissFollowsItsMeasurement) {
    for (const ExtraMiss& point : kShortChirpExtraMiss)
        CHECK_NEAR(shortChirpExtraMiss(point.reading_db), point.share, 1e-12);
    CHECK_NEAR(shortChirpExtraMiss(-1.5), (0.045 + 0.025) / 2.0, 1e-12);
    CHECK(shortChirpExtraMiss(-6.01) == 1.0);
    CHECK(shortChirpExtraMiss(std::numeric_limits<double>::quiet_NaN()) == 1.0);
    CHECK(shortChirpExtraMiss(30.0) == kShortChirpExtraMiss.back().share);
    for (std::size_t k = 1; k < kShortChirpExtraMiss.size(); ++k)
        CHECK(kShortChirpExtraMiss[k].share < kShortChirpExtraMiss[k - 1].share);
}

// A short chirp saving 0.9 s pays where its extra misses cost less in retries: at 10 s a retry,
// from -3 dB (0.45 s) but not at -6 (1.8 s); at 61 s a retry not even at +3 dB (0.915 s), at 59 s
// there (0.885 s); no reading, no short chirp.
ULTRA_TEST(aShortChirpPaysWhereItsMissesCostLessThanItSaves) {
    constexpr double kSaved = 0.9;
    CHECK(shortChirpPays(-3.0, 10.0, kSaved));
    CHECK(!shortChirpPays(-6.0, 10.0, kSaved));
    CHECK(shortChirpPays(0.0, 10.0, kSaved));
    CHECK(!shortChirpPays(0.0, 60.0, kSaved));
    CHECK(!shortChirpPays(3.0, 61.0, kSaved));
    CHECK(shortChirpPays(3.0, 59.0, kSaved));
    CHECK(!shortChirpPays(std::numeric_limits<double>::quiet_NaN(), 10.0, kSaved));
    CHECK(!shortChirpPays(-12.0, 1.0, kSaved));
}

}  // namespace ultra::rate
