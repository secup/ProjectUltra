#include "tx/band_filter.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <optional>
#include <utility>

#include "base/units.hpp"
#include "dsp/band_filter.hpp"
#include "dsp/fft.hpp"

namespace ultra::tx {

namespace {

std::size_t powerOfTwoAtLeast(std::size_t n) {
    std::size_t length = 1;
    while (length < n)
        length *= 2;
    return length;
}

// The flat band and transition as dsp's -6 dB edges.
dsp::BandFilterSpec specOf(const BandFilter& filter) {
    const double half = filter.transition_hz / 2.0;
    return {.low_hz = filter.flat_low_hz - half,
            .high_hz = filter.flat_high_hz + half,
            .transition_hz = filter.transition_hz,
            .stopband_db = kBandStopbandDb};
}

}  // namespace

BandFilter ofdmBand(const phy::OfdmGeometry& geometry, const sync::ChirpGeometry& chirp,
                    double transition_hz) {
    const double spacing = phy::carrierSpacingHz(geometry);
    const auto centre = [&](std::size_t carrier) {
        return static_cast<double>(phy::carrierBin(geometry, carrier)) * spacing;
    };
    // The sweep's ramps spread its spectrum about 1 / ramp_s beyond its end frequencies; cut there,
    // the filtered sweep overshoots near each end and its plateau sits that much under the PEP
    // (1.2 % at 500 Hz with the flat band at the sweep's ends, Codex on 862073ab).
    const double ramp_spread = 1.0 / chirp.ramp_s;
    return {.flat_low_hz = std::min(chirp.low_hz - ramp_spread, centre(0) - spacing / 2.0),
            .flat_high_hz = std::max(chirp.high_hz + ramp_spread,
                                     centre(geometry.carriers - 1) + spacing / 2.0),
            .transition_hz = transition_hz};
}

double bandFilterWorstError(std::span<const float> taps, const BandFilter& filter) {
    return dsp::bandFilterWorstError(taps, specOf(filter));
}

std::optional<std::vector<float>> bandFilterTaps(const BandFilter& filter) {
    return dsp::designBandFilter(specOf(filter));
}

BandFiltered filterBand(std::span<const float> audio, std::span<const float> taps) {
    if (taps.empty()) return {.samples = std::vector<float>(audio.begin(), audio.end()), .lead = 0};
    assert(taps.size() % 2 == 1);
    const std::size_t out = audio.size() + taps.size() - 1;
    const dsp::Fft fft(powerOfTwoAtLeast(out));
    std::vector<dsp::Complex> x(fft.length());
    std::vector<dsp::Complex> h(fft.length());
    std::copy(audio.begin(), audio.end(), x.begin());
    std::copy(taps.begin(), taps.end(), h.begin());
    fft.forward(x);
    fft.forward(h);
    for (std::size_t k = 0; k < x.size(); ++k)
        x[k] *= h[k];
    fft.inverse(x);
    // Output n is input n - (taps - 1) / 2 delayed by nothing: the first (taps - 1) / 2 samples
    // are the precursor before the input's first sample.
    BandFiltered filtered{.samples = std::vector<float>(out), .lead = (taps.size() - 1) / 2};
    for (std::size_t n = 0; n < out; ++n)
        filtered.samples[n] = x[n].real();
    return filtered;
}

}  // namespace ultra::tx
