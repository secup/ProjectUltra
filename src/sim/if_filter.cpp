#include "sim/if_filter.hpp"

#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "dsp/band_filter.hpp"

namespace ultra::sim {

namespace {

dsp::BandFilterSpec specOf(const IfFilterConfig& config) {
    return {.low_hz = config.low_hz,
            .high_hz = config.high_hz,
            .transition_hz = config.transition_hz,
            .stopband_db = kIfStopbandDb};
}

}  // namespace

double ifFilterWorstError(std::span<const dsp::Complex> taps, const IfFilterConfig& config) {
    std::vector<float> real(taps.size());
    for (std::size_t n = 0; n < taps.size(); ++n)
        real[n] = taps[n].real();
    return dsp::bandFilterWorstError(real, specOf(config));
}

bool isValid(const IfFilterConfig& config) {
    return dsp::isValid(specOf(config));
}

std::optional<IfFilter> IfFilter::design(const IfFilterConfig& config) {
    const std::optional<std::vector<float>> real = dsp::designBandFilter(specOf(config));
    if (!real) return std::nullopt;
    std::vector<dsp::Complex> taps(real->size());
    for (std::size_t n = 0; n < real->size(); ++n)
        taps[n] = dsp::Complex((*real)[n], 0.0F);
    return IfFilter(config, std::move(taps));
}

}  // namespace ultra::sim
