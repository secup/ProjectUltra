#include "tx/band_filter.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <optional>
#include <utility>
#include <vector>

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

double ofdmBandTransitionHz(const phy::OfdmGeometry& geometry) {
    // The rule's pick (ofdmBandChoice), held; test_clip_rule re-derives it on each geometry.
    return geometry == phy::kNarrowOfdm ? 50.0 : 100.0;
}

double adjacentChannelDbc(std::span<const float> audio, const phy::OfdmGeometry& geometry) {
    return adjacentChannelDbc(adjacentChannelPowers(audio, geometry));
}

double adjacentChannelDbc(const AdjacentPowers& powers) {
    return 10.0 * std::log10(std::max(powers.below, powers.above) / powers.all);
}

AdjacentPowers adjacentChannelPowers(std::span<const float> audio,
                                     const phy::OfdmGeometry& geometry) {
    std::size_t length = 1;
    while (length < audio.size())
        length *= 2;
    std::vector<dsp::Complex> z(length);
    std::copy(audio.begin(), audio.end(), z.begin());
    dsp::Fft(length).forward(z);
    const double width = geometry == phy::kNarrowOfdm ? 500.0 : 2800.0;
    constexpr double kCentreHz = 1500.0;
    constexpr double kSkirtHz = 50.0;
    const double low = kCentreHz - width / 2.0 - kSkirtHz;
    const double high = kCentreHz + width / 2.0 + kSkirtHz;
    AdjacentPowers powers;
    for (std::size_t k = 1; k < length / 2; ++k) {
        const double hz = static_cast<double>(k) * kSampleRateHz / static_cast<double>(length);
        const auto power = static_cast<double>(std::norm(z[k]));
        powers.all += power;
        if (hz >= low - width && hz <= low) powers.below += power;
        if (hz >= high && hz <= high + width) powers.above += power;
    }
    return powers;
}

BandFilter ofdmBand(const phy::OfdmGeometry& geometry, const sync::ChirpGeometry& chirp) {
    return ofdmBand(geometry, chirp, ofdmBandTransitionHz(geometry));
}

BandFilter ofdmBand(const phy::OfdmGeometry& geometry, const sync::ChirpGeometry& chirp,
                    double transition_hz) {
    const double spacing = phy::carrierSpacingHz(geometry);
    const auto centre = [&](std::size_t carrier) {
        return static_cast<double>(phy::carrierBin(geometry, carrier)) * spacing;
    };
    // The sweep's own ends, not its ramps' spread beyond them (1 / ramp_s): widened by that,
    // the 500 Hz band passed the frame's sidelobes into both neighbours, -30 dBc against the
    // -40 dBc mask (tx.md, the in-band filter).
    return {.flat_low_hz = std::min(chirp.low_hz, centre(0) - spacing / 2.0),
            .flat_high_hz = std::max(chirp.high_hz, centre(geometry.carriers - 1) + spacing / 2.0),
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
