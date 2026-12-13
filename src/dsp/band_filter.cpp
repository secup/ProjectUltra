#include "dsp/band_filter.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>

#include "base/units.hpp"
#include "dsp/fft.hpp"
#include "dsp/kaiser.hpp"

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

namespace {

// The real, zero-phase response of odd symmetric taps at f Hz, summed in double: H(f) = h[c] +
// 2 sum_j h[c + j] cos(2 pi j f / fs).
double zeroPhase(std::span<const float> taps, double f) {
    const std::size_t c = taps.size() / 2;
    double sum = taps[c];
    for (std::size_t j = 1; j <= c; ++j)
        sum += 2.0 * static_cast<double>(taps[c + j]) *
               std::cos(2.0 * std::numbers::pi * static_cast<double>(j) * f / kSampleRateHz);
    return sum;
}

// A bound on |H''(f)| (per Hz^2) over every f: sum_j 2 |h[c + j]| (2 pi j / fs)^2.
double curvatureBound(std::span<const float> taps) {
    const std::size_t c = taps.size() / 2;
    double sum = 0.0;
    for (std::size_t j = 1; j <= c; ++j) {
        const double w = 2.0 * std::numbers::pi * static_cast<double>(j) / kSampleRateHz;
        sum += 2.0 * std::abs(static_cast<double>(taps[c + j])) * w * w;
    }
    return sum;
}

// The largest grid the check reads: 2^22 points (32 MB of float pairs). Past it the margin is what
// it is, and a filter that needs a finer grid to keep its promise is refused, never passed.
constexpr std::size_t kMaxResponseGrid = std::size_t{1} << 22U;

}  // namespace

// Codex on e094c995: the grid alone missed a 59.5 dB lobe between its points (and at the exact
// stopband edge) on a design that read 60.2 dB there. H is real and its second derivative bounded
// (curvatureBound), so between two grid points at spacing d it lies within M2 d^2 / 8 of the
// straight line through them: each region's worst over the continuum is at most the worst of its
// grid points and its exact edges (zeroPhase) plus that margin. The grid is refined (a power of
// two, at least 8 times the taps) until the margin is a tenth of the promise, up to
// kMaxResponseGrid.
double bandFilterWorstError(std::span<const float> taps, const BandFilterSpec& spec) {
    assert(taps.size() % 2 == 1 && taps.size() <= kMaxBandFilterTaps);
    const double limit = std::pow(10.0, -spec.stopband_db / 20.0);
    const double curvature = curvatureBound(taps);
    const auto margin = [&](std::size_t points) {
        const double d = kSampleRateHz / static_cast<double>(points);
        return curvature * d * d / 8.0;
    };
    std::size_t length = 1;
    while (length < 8 * taps.size() || (margin(length) > limit / 10.0 && length < kMaxResponseGrid))
        length *= 2;
    std::vector<Complex> spectrum(length);
    std::copy(taps.begin(), taps.end(), spectrum.begin());
    Fft(length).forward(spectrum);
    const std::size_t centre = taps.size() / 2;
    const auto c = static_cast<double>(centre);
    const double half = spec.transition_hz / 2.0;
    const struct Region {
        double from;
        double to;
        bool flat;
    } regions[] = {{0.0, spec.low_hz - half, false},
                   {spec.low_hz + half, spec.high_hz - half, true},
                   {spec.high_hz + half, kSampleRateHz / 2.0, false}};
    const auto deviation = [](double h, bool flat) {
        return flat ? std::abs(h - 1.0) : std::abs(h);
    };
    double worst = 0.0;
    for (const Region& region : regions) {
        worst = std::max({worst, deviation(zeroPhase(taps, region.from), region.flat),
                          deviation(zeroPhase(taps, region.to), region.flat)});
        for (std::size_t k = 0; k <= length / 2; ++k) {
            const double f = kSampleRateHz * static_cast<double>(k) / static_cast<double>(length);
            if (f < region.from || f > region.to) continue;
            // The zero-phase value: undo the taps' delay of c samples.
            const double phase =
                2.0 * std::numbers::pi * static_cast<double>(k) * c / static_cast<double>(length);
            const std::complex<double> bin(spectrum[k].real(), spectrum[k].imag());
            const double h = (bin * std::polar(1.0, phase)).real();
            worst = std::max(worst, deviation(h, region.flat));
        }
    }
    return worst + margin(length);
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
