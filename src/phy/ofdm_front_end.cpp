#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <utility>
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

double OfdmFrontEnd::windowStart(const OfdmGridRead& grid, std::size_t s) const {
    // The symbol's body starts `body` samples in; the window opens `backoff` earlier, on a whole
    // sample, and the difference comes off as a phase ramp (readSymbol).
    const double body = grid.first + static_cast<double>(s) * grid.stride +
                        static_cast<double>(geometry_.cp_samples);
    return std::floor(body - grid.backoff);
}

void OfdmFrontEnd::readSymbol(const OfdmGridRead& grid, std::size_t s, std::size_t start,
                              std::span<const dsp::Complex> window, OfdmCells& cells) {
    const std::size_t n = geometry_.fft_size;
    if (!heardSymbol(window)) return;
    cells.heard[s] = 1;
    const double origin = std::floor(grid.first);
    for (std::size_t m = 0; m < n; ++m) {
        const double turns =
            std::fmod(grid.cfo_hz * (static_cast<double>(start + m) - origin) / kSampleRateHz, 1.0);
        work_[m] = window[m] * unit(-kTwoPi * turns);
    }
    fft_.forward(work_);
    ++transforms_;
    // Bin b of a window opened `lead` samples before the body reads X_b e^(-2 pi j b lead / N).
    const double body = grid.first + static_cast<double>(s) * grid.stride +
                        static_cast<double>(geometry_.cp_samples);
    const double lead = body - static_cast<double>(start);
    for (std::size_t c = 0; c < geometry_.carriers; ++c) {
        const std::size_t bin = carrierBin(geometry_, c);
        const double ramp = kTwoPi * static_cast<double>(bin) * lead / static_cast<double>(n);
        cells.y[s * geometry_.carriers + c] = work_[bin] * unit(ramp);
    }
}

void OfdmFrontEnd::read(const OfdmGridRead& grid, std::span<const dsp::Complex> analytic,
                        std::size_t symbols, OfdmCells& cells) {
    const std::size_t n = geometry_.fft_size;
    cells.carriers = geometry_.carriers;
    cells.y.assign(symbols * geometry_.carriers, dsp::Complex{});
    cells.heard.assign(symbols, 0);
    for (std::size_t s = 0; s < symbols; ++s) {
        const double start = windowStart(grid, s);
        if (start < 0.0 || start + static_cast<double>(n) > static_cast<double>(analytic.size()))
            continue;
        const auto first = static_cast<std::size_t>(start);
        readSymbol(grid, s, first, analytic.subspan(first, n), cells);
    }
}

OfdmGridReader::OfdmGridReader(OfdmFrontEnd& front_end, const OfdmGridRead& grid,
                               std::size_t symbols)
    : front_end_(&front_end), grid_(grid) {
    cells_.carriers = front_end.geometry().carriers;
    cells_.heard.assign(symbols, 0);
    cells_.y.assign(symbols * cells_.carriers, dsp::Complex{});
}

void OfdmGridReader::extend(std::span<const dsp::Complex> stream, std::size_t offset,
                            std::size_t through) {
    const std::size_t n = front_end_->geometry().fft_size;
    const double end = static_cast<double>(offset) + static_cast<double>(stream.size());
    const std::size_t last = std::min(through, cells_.heard.size());
    while (decided_ < last) {
        const double start = front_end_->windowStart(grid_, decided_);
        if (start >= 0.0 && start >= static_cast<double>(offset)) {
            if (start + static_cast<double>(n) > end) return;  // not all here yet
            const auto first = static_cast<std::size_t>(start);
            front_end_->readSymbol(grid_, decided_, first, stream.subspan(first - offset, n),
                                   cells_);
        }
        ++decided_;  // read, or unheard: its window opened before the samples kept
    }
}

void OfdmGridReader::finish() {
    decided_ = cells_.heard.size();
}

OfdmCells OfdmGridReader::prefix(std::size_t symbols) const {
    const std::size_t kept = std::min(symbols, decided_);
    const std::size_t carriers = cells_.carriers;
    OfdmCells out;
    out.carriers = carriers;
    out.heard.assign(cells_.heard.begin(),
                     cells_.heard.begin() + static_cast<std::ptrdiff_t>(kept));
    out.y.assign(cells_.y.begin(), cells_.y.begin() + static_cast<std::ptrdiff_t>(kept * carriers));
    return out;
}

namespace {

// One fit of the pair's rotation over one stride, and the reading it gives. Each carrier's
// y1 conj(y0) turns by the rotation whatever the LTS cell (unit modulus), weighted by its own
// strength and by weight[c].
void fitPair(const OfdmCells& cells, std::span<const dsp::Complex> lts, double stride,
             std::span<const double> weight, LtsReading& reading) {
    const std::size_t carriers = cells.carriers;
    std::complex<double> sum = 0.0;
    double weight2 = 0.0;
    std::complex<double> double2 = 0.0;
    for (std::size_t c = 0; c < carriers; ++c) {
        const std::complex<double> z = weight[c] * std::complex<double>(cells.at(1, c)) *
                                       std::conj(std::complex<double>(cells.at(0, c)));
        sum += z;
        weight2 += std::norm(z);
        double2 += z * z;
    }
    // A resultant of 0 (a cancelling sum) has no angle: the rotation is invalid, its residual and
    // error NaN, and the pair is read unrotated for the channel and the difference.
    reading.rotation_valid = std::abs(sum) > 0.0 && std::isfinite(std::abs(sum));
    const double angle = reading.rotation_valid ? std::arg(sum) : 0.0;
    const double hz_per_radian = kSampleRateHz / (kTwoPi * stride);
    if (reading.rotation_valid) {
        reading.residual_hz = angle * hz_per_radian;
        // The angle's standard error (delta method, as DPSK's): the terms' spread across the mean
        // direction over |sum|. Roundoff below 0 is clamped to 0, a coherent pair's error.
        const double across = 0.5 * (weight2 - std::real(std::polar(1.0, -2.0 * angle) * double2));
        reading.residual_sigma_hz =
            std::sqrt(std::max(0.0, across)) / std::abs(sum) * hz_per_radian;
        // Strictly beyond: significance is evidence of a residual, and a measured 0 is none, even
        // at an error of 0 (a coherent pair's nonzero rotation is).
        reading.significant =
            std::norm(sum) > kResidualRayleigh * weight2 &&
            std::abs(reading.residual_hz) > kResidualSignificance * reading.residual_sigma_hz;
    } else {
        reading.residual_hz = std::numeric_limits<double>::quiet_NaN();
        reading.residual_sigma_hz = std::numeric_limits<double>::quiet_NaN();
        reading.significant = false;
    }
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
}

// The next fit's weights from a reading: 1 / each carrier's noise (noisePerCarrier), the largest
// weight 1, each noise at least the cells' rounding of the pair's mean power (a guard against a
// zero divisor, not a cap on one carrier's leverage). All 1 where the noise reads flat, or gives
// no reading.
std::vector<double> weightsOf(const OfdmCells& cells, const LtsReading& reading) {
    const std::size_t carriers = cells.carriers;
    const std::vector<double> noise = noisePerCarrier(reading);
    std::vector<double> weight(carriers, 1.0);
    if (noise.size() != carriers) return weight;
    double power = 0.0;
    for (std::size_t c = 0; c < carriers; ++c)
        power += 0.5 * (std::norm(std::complex<double>(cells.at(0, c))) +
                        std::norm(std::complex<double>(cells.at(1, c))));
    const double epsilon = std::numeric_limits<float>::epsilon();
    const double floor = epsilon * epsilon * power / static_cast<double>(carriers);
    double least = std::numeric_limits<double>::infinity();
    for (const double n : noise)
        least = std::min(least, std::max(n, floor));
    if (!(least > 0.0)) return weight;
    for (std::size_t c = 0; c < carriers; ++c)
        weight[c] = least / std::max(noise[c], floor);
    return weight;
}

// Each carrier's weight 1 / its pair's power (the largest 1), each power at least the cells'
// rounding of the pair's mean power: every product then counts for at most one carrier.
std::vector<double> boundedWeights(const OfdmCells& cells) {
    const std::size_t carriers = cells.carriers;
    std::vector<double> power(carriers);
    double total = 0.0;
    for (std::size_t c = 0; c < carriers; ++c) {
        power[c] = 0.5 * (std::norm(std::complex<double>(cells.at(0, c))) +
                          std::norm(std::complex<double>(cells.at(1, c))));
        total += power[c];
    }
    std::vector<double> weight(carriers, 1.0);
    const double epsilon = std::numeric_limits<float>::epsilon();
    const double floor = epsilon * epsilon * total / static_cast<double>(carriers);
    double least = std::numeric_limits<double>::infinity();
    for (const double p : power)
        least = std::min(least, std::max(p, floor));
    if (!(least > 0.0)) return weight;
    for (std::size_t c = 0; c < carriers; ++c)
        weight[c] = least / std::max(power[c], floor);
    return weight;
}

}  // namespace

LtsReading readLts(const OfdmCells& cells, std::span<const dsp::Complex> lts, double stride) {
    LtsReading reading;
    // Cells of another shape, LTS cells of another count or a stride that is not finite and
    // positive give no reading (sizes divided, not multiplied, so none can wrap).
    const std::size_t carriers = cells.carriers;
    if (carriers == 0 || lts.size() != carriers || cells.y.size() % carriers != 0 ||
        cells.y.size() / carriers != cells.symbols() || !std::isfinite(stride) || stride <= 0.0)
        return reading;
    if (cells.symbols() < kLtsSymbols || cells.heard[0] == 0 || cells.heard[1] == 0) return reading;
    reading.heard = true;
    // The rotation's fit weights each carrier by 1 / its noise (the products' maximum-ratio weight
    // at high SNR), the noise read from the previous fit's difference: at most kLtsFits fits,
    // ending early when the weights repeat; after the last fit no weights are computed.
    // The first fit bounds each carrier's say instead: its product over its pair's power,
    // |y1 conj(y0)| <= (|y0|^2 + |y1|^2) / 2, at most one carrier's worth, so a carrier of QRM
    // cannot turn the first fit and hide itself in a difference its own error inflated. A flat
    // reading then gives equal weights: the plain fit, as before.
    std::vector<double> weight = boundedWeights(cells);
    for (int pass = 0; pass < kLtsFits; ++pass) {
        fitPair(cells, lts, stride, weight, reading);
        if (pass + 1 == kLtsFits) break;
        std::vector<double> next = weightsOf(cells, reading);
        if (next == weight) break;
        weight = std::move(next);
    }
    return reading;
}

double cellRounding(const OfdmGeometry& geometry) {
    const double per_cell = static_cast<double>(std::numeric_limits<float>::epsilon()) *
                            std::log2(static_cast<double>(geometry.fft_size));
    return per_cell * per_cell;
}

namespace {

bool finite(const dsp::Complex& z) {
    return std::isfinite(z.real()) && std::isfinite(z.imag());
}

}  // namespace

namespace {

// No data, or one finite symbol of variance >= 0 for each of the tables' data cells.
bool dataFits(const OfdmTables& tables, std::span<const DataSymbol> data) {
    if (data.empty()) return true;
    const auto cells = static_cast<std::size_t>(std::count_if(
        tables.roles.begin(), tables.roles.end(), [](std::int32_t r) { return r >= 0; }));
    if (data.size() != cells) return false;
    return std::ranges::all_of(data, [](const DataSymbol& d) {
        return finite(d.mean) && std::isfinite(d.variance) && d.variance >= 0.0F;
    });
}

}  // namespace

bool channelInputsFit(const OfdmTables& tables, const OfdmCells& cells,
                      const ChannelInputs& inputs) {
    const std::size_t carriers = tables.shape.geometry.carriers;
    if (carriers == 0 || cells.carriers != carriers || cells.symbols() < kLtsSymbols) return false;
    // Divided, not multiplied, so no size can wrap.
    if (cells.y.size() % carriers != 0 || cells.y.size() / carriers != cells.symbols())
        return false;
    if (tables.roles.size() / carriers < cells.symbols() - kLtsSymbols) return false;
    for (std::size_t i = 0; i < cells.y.size(); ++i)
        if (cells.heard[i / carriers] != 0 && !finite(cells.y[i])) return false;
    const LtsReading* lts = inputs.lts;
    if (lts == nullptr || !lts->heard || lts->channel.size() != carriers) return false;
    for (const dsp::Complex& h : lts->channel)
        if (!finite(h)) return false;
    if (inputs.noise.size() != carriers) return false;
    for (const double n : inputs.noise)
        if (!std::isfinite(n) || n < 0.0) return false;
    if (!dataFits(tables, inputs.data)) return false;
    // The prior and the stride in their physical domain (ofdm_rx.hpp), NaN failing each test.
    const ChannelPrior& p = inputs.prior;
    const double symbol = static_cast<double>(symbolSamples(tables.shape.geometry));
    return p.doppler_hz >= 0.0 && p.doppler_hz <= kMaxPriorDopplerHz && p.delay_rms_s >= 0.0 &&
           p.delay_rms_s <= kMaxPriorDelayRmsS &&
           std::abs(inputs.stride / symbol - 1.0) <= kMaxStrideOffset;
}

}  // namespace ultra::phy
