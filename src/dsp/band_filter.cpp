#include "dsp/band_filter.hpp"

#include <cassert>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "dsp/kaiser.hpp"
#include "dsp/response_bound.hpp"

namespace ultra::dsp {

namespace {

// An ideal band filter between f1 and f2 (cycles per sample), Kaiser-windowed: its response
// passes 0.5 at each cutoff, so the cutoffs are the -6 dB edges.
std::vector<float> windowedBandTaps(std::size_t length, double f1, double f2, double beta) {
    const KaiserWindow window(beta);
    const double centre = static_cast<double>(length - 1) / 2.0;
    const auto lowpass = [](double f, double t) {
        return t == 0.0 ? 2.0 * f
                        : std::sin(2.0 * std::numbers::pi * f * t) / (std::numbers::pi * t);
    };
    std::vector<float> taps(length);
    for (std::size_t n = 0; n < length; ++n) {
        const double t = static_cast<double>(n) - centre;
        taps[n] = static_cast<float>((lowpass(f2, t) - lowpass(f1, t)) * window(t / centre));
    }
    return taps;
}

}  // namespace

// The promise as bands for the shared bound (dsp/response_bound.hpp): 0 in the stopbands, 1 in the
// flat band, each read as it is. The grid is refined until its margin is a tenth of the promise.
double bandFilterWorstError(std::span<const float> taps, const BandFilterSpec& spec) {
    assert(taps.size() % 2 == 1 && taps.size() <= kMaxBandFilterTaps);
    const double limit = std::pow(10.0, -spec.stopband_db / 20.0);
    const double half = spec.transition_hz / 2.0;
    const ResponseBand bands[] = {{.from_hz = 0.0,
                                   .to_hz = spec.low_hz - half,
                                   .gain = 0.0,
                                   .log_slope_per_hz = 0.0,
                                   .relative = false},
                                  {.from_hz = spec.low_hz + half,
                                   .to_hz = spec.high_hz - half,
                                   .gain = 1.0,
                                   .log_slope_per_hz = 0.0,
                                   .relative = false},
                                  {.from_hz = spec.high_hz + half,
                                   .to_hz = kSampleRateHz / 2.0,
                                   .gain = 0.0,
                                   .log_slope_per_hz = 0.0,
                                   .relative = false}};
    return worstDeviationBound(taps, bands, limit / 10.0);
}

bool isValid(const BandFilterSpec& spec) {
    const double half = spec.transition_hz / 2.0;
    if (!std::isfinite(spec.low_hz) || !std::isfinite(spec.high_hz) ||
        !std::isfinite(spec.transition_hz) || !(spec.transition_hz > 0.0) ||
        !std::isfinite(spec.stopband_db) || !(spec.stopband_db > 0.0) ||
        !(spec.low_hz - half > 0.0) || !(spec.high_hz - spec.low_hz > spec.transition_hz) ||
        !(spec.high_hz + half < kSampleRateHz / 2.0))
        return false;
    // The length limit, twice the odd estimate, within the cap: compared as doubles, before any
    // conversion to a size.
    const double estimate =
        kaiserLengthEstimate(spec.stopband_db, spec.transition_hz / kSampleRateHz);
    // At least three taps (a window needs a centre with a sample either side): a rejection too
    // low for Kaiser's estimate to reach them (under ~8 dB) is refused, not designed.
    return std::isfinite(estimate) && std::ceil(estimate) >= 3.0 &&
           2.0 * (std::ceil(estimate) + 1.0) <= static_cast<double>(kMaxBandFilterTaps);
}

std::optional<std::vector<float>> designBandFilter(const BandFilterSpec& spec) {
    if (!isValid(spec)) return std::nullopt;
    const double limit = std::pow(10.0, -spec.stopband_db / 20.0);
    auto length = static_cast<std::size_t>(
        std::ceil(kaiserLengthEstimate(spec.stopband_db, spec.transition_hz / kSampleRateHz)));
    length += length % 2 == 0 ? 1 : 0;
    const std::size_t length_limit = 2 * length;
    const double f1 = spec.low_hz / kSampleRateHz;
    const double f2 = spec.high_hz / kSampleRateHz;
    // Kaiser's beta and length are fits, not guarantees: at the promise's own beta the first
    // passing length can be far above the estimate (wideband at 100 Hz: 2131 taps against
    // 1741), while a window built for 1-2 dB more passes near it (1773). Each length tries the
    // promise's beta and those two, and the first that keeps the promise is returned.
    for (; length <= length_limit; length += 2) {
        for (const double headroom_db : {0.0, 1.0, 2.0}) {
            std::vector<float> taps =
                windowedBandTaps(length, f1, f2, kaiserBeta(spec.stopband_db + headroom_db));
            if (bandFilterWorstError(taps, spec) <= limit) return taps;
        }
    }
    return std::nullopt;
}

}  // namespace ultra::dsp
