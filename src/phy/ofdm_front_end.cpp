#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "phy/ofdm_rx.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;

dsp::Complex unit(double angle) {
    return {static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle))};
}

}  // namespace

OfdmFrontEnd::OfdmFrontEnd(const OfdmGeometry& geometry)
    : geometry_(geometry), fft_(geometry.fft_size), work_(geometry.fft_size) {}

void OfdmFrontEnd::read(const OfdmGridRead& grid, std::span<const dsp::Complex> analytic,
                        std::size_t symbols, OfdmCells& cells) {
    const std::size_t n = geometry_.fft_size;
    cells.carriers = geometry_.carriers;
    cells.y.assign(symbols * geometry_.carriers, dsp::Complex{});
    cells.heard.assign(symbols, 0);
    const double origin = std::floor(grid.first);
    for (std::size_t s = 0; s < symbols; ++s) {
        // The symbol's body starts `body` samples in; the window opens `backoff` earlier, on a
        // whole sample, and the difference comes off as a phase ramp below.
        const double body = grid.first + static_cast<double>(s) * grid.stride +
                            static_cast<double>(geometry_.cp_samples);
        const double start = std::floor(body - grid.backoff);
        if (start < 0.0 || start + static_cast<double>(n) > static_cast<double>(analytic.size()))
            continue;
        const auto first = static_cast<std::size_t>(start);
        const std::span<const dsp::Complex> window = analytic.subspan(first, n);
        if (!heardSymbol(window)) continue;
        cells.heard[s] = 1;
        for (std::size_t m = 0; m < n; ++m) {
            const double turns = std::fmod(
                grid.cfo_hz * (static_cast<double>(first + m) - origin) / kSampleRateHz, 1.0);
            work_[m] = window[m] * unit(-kTwoPi * turns);
        }
        fft_.forward(work_);
        // Bin b of a window opened `lead` samples before the body reads X_b e^(-2 pi j b lead / N).
        const double lead = body - start;
        for (std::size_t c = 0; c < geometry_.carriers; ++c) {
            const std::size_t bin = carrierBin(geometry_, c);
            const double ramp = kTwoPi * static_cast<double>(bin) * lead / static_cast<double>(n);
            cells.y[s * geometry_.carriers + c] = work_[bin] * unit(ramp);
        }
    }
}

LtsReading readLts(const OfdmCells& cells, std::span<const dsp::Complex> lts, double stride) {
    LtsReading reading;
    if (cells.symbols() < kLtsSymbols || cells.heard[0] == 0 || cells.heard[1] == 0) return reading;
    reading.heard = true;
    const std::size_t carriers = cells.carriers;
    // The rotation over one stride: each carrier's y1 conj(y0) turns by it whatever the LTS cell
    // (unit modulus), weighted by its own strength.
    std::complex<double> sum = 0.0;
    double weight2 = 0.0;
    std::complex<double> double2 = 0.0;
    for (std::size_t c = 0; c < carriers; ++c) {
        const std::complex<double> z =
            std::complex<double>(cells.at(1, c)) * std::conj(std::complex<double>(cells.at(0, c)));
        sum += z;
        weight2 += std::norm(z);
        double2 += z * z;
    }
    const double angle = sum == 0.0 ? 0.0 : std::arg(sum);
    const double hz_per_radian = kSampleRateHz / (kTwoPi * stride);
    reading.residual_hz = angle * hz_per_radian;
    // The angle's standard error (delta method, as DPSK's): the terms' spread across the mean
    // direction over |sum|.
    const double across = 0.5 * (weight2 - std::real(std::polar(1.0, -2.0 * angle) * double2));
    reading.residual_sigma_hz =
        sum == 0.0 ? 0.0 : std::sqrt(std::max(0.0, across)) / std::abs(sum) * hz_per_radian;
    reading.significant =
        std::norm(sum) > kResidualRayleigh * weight2 &&
        std::abs(reading.residual_hz) >= kResidualSignificance * reading.residual_sigma_hz;
    // Fitting the rotation takes one of the pair's 2 N_c real degrees of freedom from the noise.
    const double restored =
        2.0 * static_cast<double>(carriers) / (2.0 * static_cast<double>(carriers) - 1.0);
    const dsp::Complex half = unit(angle / 2.0);
    reading.channel.resize(carriers);
    reading.difference.resize(carriers);
    for (std::size_t c = 0; c < carriers; ++c) {
        const dsp::Complex y0 = cells.at(0, c) * half;
        const dsp::Complex y1 = cells.at(1, c) * std::conj(half);
        reading.channel[c] = 0.5F * (y0 + y1) * std::conj(lts[c]);
        reading.difference[c] = restored * 0.5 * static_cast<double>(std::norm(y1 - y0));
    }
    return reading;
}

double cellRounding(const OfdmGeometry& geometry) {
    const double per_cell = static_cast<double>(std::numeric_limits<float>::epsilon()) *
                            std::log2(static_cast<double>(geometry.fft_size));
    return per_cell * per_cell;
}

}  // namespace ultra::phy
