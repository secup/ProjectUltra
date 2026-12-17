#include "dsp/response_bound.hpp"

#include <algorithm>
#include <bit>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <vector>

#include "base/units.hpp"
#include "dsp/fft.hpp"

namespace ultra::dsp {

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

double targetAt(const ResponseBand& band, double f) {
    return band.gain * std::exp(band.log_slope_per_hz * (f - band.from_hz));
}

// The largest |target''| over a band: slope^2 times the target at its larger end (it is monotone).
double targetCurvature(const ResponseBand& band) {
    return band.log_slope_per_hz * band.log_slope_per_hz *
           std::max(std::abs(targetAt(band, band.from_hz)), std::abs(targetAt(band, band.to_hz)));
}

// H at points k fs / points, k = 0 .. points / 2, and the bound between two of them.
struct Grid {
    std::vector<double> values;
    std::size_t points;
    double margin;

    double frequency(std::size_t k) const {
        return kSampleRateHz * static_cast<double>(k) / static_cast<double>(points);
    }
};

Grid gridFor(std::span<const float> taps, double curvature, double tolerance) {
    const auto margin = [&](std::size_t points) {
        const double d = kSampleRateHz / static_cast<double>(points);
        return curvature * d * d / 8.0;
    };
    std::size_t points = std::bit_ceil(8 * taps.size());
    while (margin(points) > tolerance && points < kMaxResponseGrid)
        points *= 2;
    std::vector<Complex> spectrum(points);
    std::copy(taps.begin(), taps.end(), spectrum.begin());
    Fft(points).forward(spectrum);
    // The zero-phase value: undo the taps' delay of c samples.
    const std::size_t centre = taps.size() / 2;
    const auto c = static_cast<double>(centre);
    Grid grid{
        .values = std::vector<double>(points / 2 + 1), .points = points, .margin = margin(points)};
    for (std::size_t k = 0; k <= points / 2; ++k) {
        const double phase =
            2.0 * std::numbers::pi * static_cast<double>(k) * c / static_cast<double>(points);
        const std::complex<double> bin(spectrum[k].real(), spectrum[k].imag());
        grid.values[k] = (bin * std::polar(1.0, phase)).real();
    }
    return grid;
}

// One band's bound. Between two read points (grid points or the band's edges, at most one spacing
// apart) the deviation lies within the margin of its larger end; read relative, the target there
// is at least the read point's over e^(|slope| spacing), and at least the band's smaller end.
double bandBound(std::span<const float> taps, const Grid& grid, const ResponseBand& band) {
    const auto deviation = [&](double h, double f) {
        const double wanted = targetAt(band, f);
        return std::abs(h - wanted) / (band.relative ? wanted : 1.0);
    };
    double worst = std::max(deviation(zeroPhase(taps, band.from_hz), band.from_hz),
                            deviation(zeroPhase(taps, band.to_hz), band.to_hz));
    for (std::size_t k = 0; k < grid.values.size(); ++k) {
        const double f = grid.frequency(k);
        if (f < band.from_hz || f > band.to_hz) continue;
        worst = std::max(worst, deviation(grid.values[k], f));
    }
    const double spacing_hz = grid.frequency(1);
    const double drift =
        band.relative ? std::exp(std::abs(band.log_slope_per_hz) * spacing_hz) : 1.0;
    const double floor =
        band.relative ? std::min(targetAt(band, band.from_hz), targetAt(band, band.to_hz)) : 1.0;
    return worst * drift + grid.margin / floor;
}

}  // namespace

double worstDeviationBound(std::span<const float> taps, std::span<const ResponseBand> bands,
                           double tolerance) {
    assert(taps.size() % 2 == 1 && taps.size() <= kMaxResponseGrid / 8);
    double curvature = curvatureBound(taps);
    double target_curvature = 0.0;
    for (const ResponseBand& band : bands)
        target_curvature = std::max(target_curvature, targetCurvature(band));
    curvature += target_curvature;
    const Grid grid = gridFor(taps, curvature, tolerance);
    double worst = 0.0;
    for (const ResponseBand& band : bands)
        worst = std::max(worst, bandBound(taps, grid, band));
    return worst;
}

}  // namespace ultra::dsp
