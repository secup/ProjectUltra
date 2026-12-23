#include "ofdm_fer/genie.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

namespace ultra::ofdmfer {

namespace {

// A tap's gain moves by under 1e-3 between records at the fastest design Doppler (1 Hz).
constexpr std::size_t kEverySamples = 16;

}  // namespace

void Chain::add(const phy::OfdmCells& heard, std::span<const dsp::Complex> sent,
                std::span<const std::int32_t> roles) {
    assert(roles.size() == sent.size());
    carriers_.resize(heard.carriers);
    assert(sent.size() <= (heard.symbols() - phy::kLtsSymbols) * heard.carriers);
    for (std::size_t i = 0; i < sent.size(); ++i) {
        const std::size_t carrier = i % heard.carriers;
        if (roles[i] < 0) continue;  // a pilot or a spare cell
        const std::complex<double> x(sent[i]);
        const std::complex<double> y(heard.at(phy::kLtsSymbols + i / heard.carriers, carrier));
        Sums& sums = carriers_[carrier];
        sums.cross += y * std::conj(x);
        sums.sent += std::norm(x);
        sums.heard += std::norm(y);
        ++sums.cells;
    }
}

std::complex<double> Chain::gain(std::size_t carrier) const {
    return carriers_.at(carrier).cross / carriers_.at(carrier).sent;
}

double Chain::distortion(std::size_t carrier) const {
    const Sums& sums = carriers_.at(carrier);
    const double linear = std::norm(sums.cross) / sums.sent;
    return std::max(sums.heard - linear, 0.0) / static_cast<double>(sums.cells);
}

PathRecord::PathRecord(const phy::OfdmGeometry& geometry) {
    for (std::size_t c = 0; c < geometry.carriers; ++c)
        carrier_hz_.push_back(static_cast<double>(phy::carrierBin(geometry, c)) *
                              phy::carrierSpacingHz(geometry));
}

void PathRecord::step(const sim::Path& path) {
    if (steps_++ % kEverySamples != 0) return;
    for (const double hz : carrier_hz_)
        response_.push_back(path.frequencyResponse(hz));
}

std::complex<double> PathRecord::mean(std::size_t carrier, double first,
                                      std::size_t samples) const {
    const auto begin = static_cast<std::size_t>(std::max(first, 0.0)) / kEverySamples;
    const std::size_t rows = samples / kEverySamples;
    assert((begin + rows) * carrier_hz_.size() <= response_.size());
    std::complex<double> sum;
    for (std::size_t row = begin; row < begin + rows; ++row)
        sum += response_[row * carrier_hz_.size() + carrier];
    return sum / static_cast<double>(rows);
}

phy::ChannelEstimate trueEstimate(const phy::OfdmGeometry& geometry, const Chain& chain,
                                  const PathRecord& path, std::span<const double> window_starts) {
    phy::ChannelEstimate estimate;
    double power = 0.0;
    for (const double start : window_starts) {
        for (std::size_t c = 0; c < geometry.carriers; ++c) {
            const std::complex<double> h = chain.gain(c) * path.mean(c, start, geometry.fft_size);
            estimate.h.emplace_back(h);
            power += std::norm(h);
        }
    }
    estimate.error.assign(estimate.h.size(), 0.0);
    estimate.power = power / static_cast<double>(estimate.h.size());
    return estimate;
}

}  // namespace ultra::ofdmfer
