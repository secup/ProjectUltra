#include <cmath>
#include <optional>
#include <vector>

#include "check.hpp"
#include "dsp/band_filter.hpp"

namespace ultra::dsp {

namespace {

BandFilterSpec narrowAt(double stopband_db) {
    return {
        .low_hz = 1250.0, .high_hz = 1750.0, .transition_hz = 100.0, .stopband_db = stopband_db};
}

}  // namespace

// Codex on 06ae868b: Kaiser's estimate at a low rejection is negative (6 dB: about -64) or a
// single tap (7.95 dB), which the window cannot take (its centre divides by zero). Under three
// taps the spec is refused, never designed; 60 dB (tx's and sim's) designs finite taps.
ULTRA_TEST(aRejectionTooLowForThreeTapsIsRefused) {
    for (const double db : {6.0, 7.95}) {
        CHECK(!isValid(narrowAt(db)));
        CHECK(!designBandFilter(narrowAt(db)).has_value());
    }
}

ULTRA_TEST(sixtyDbDesignsFiniteTapsThatKeepThePromise) {
    const std::optional<std::vector<float>> taps = designBandFilter(narrowAt(60.0));
    CHECK(taps.has_value());
    if (!taps) return;
    CHECK(taps->size() >= 3 && taps->size() % 2 == 1);
    bool finite = true;
    for (const float tap : *taps)
        finite = finite && std::isfinite(tap);
    CHECK(finite);
    const double error = bandFilterWorstError(*taps, narrowAt(60.0));
    CHECK(std::isfinite(error) && error <= 1e-3);
}

}  // namespace ultra::dsp
