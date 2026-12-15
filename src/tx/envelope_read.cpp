#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "tx/ofdm_air.hpp"

// The oversampled envelope reads (ofdm_air.hpp): the whole signal's envelope and its peak,
// kEnvelopeOversample times oversampled, and the data's envelope RMS.

namespace ultra::tx {

namespace {

constexpr std::size_t kOversample = kEnvelopeOversample;

// The analytic signal of real audio, kOversample times oversampled, over the whole zero-padded
// transform (its last samples hold the audio's wrap).
std::vector<dsp::Complex> analyticOversampled(std::span<const float> audio) {
    std::size_t length = 1;
    while (length < audio.size() + 64)
        length *= 2;
    std::vector<dsp::Complex> z(length);
    std::copy(audio.begin(), audio.end(), z.begin());
    dsp::Fft(length).forward(z);
    const dsp::Fft fine(length * kOversample);
    std::vector<dsp::Complex> spectrum(fine.length());
    for (std::size_t k = 1; k < length / 2; ++k)
        spectrum[k] = 2.0F * static_cast<float>(kOversample) * z[k];
    fine.inverse(spectrum);
    return spectrum;
}

}  // namespace

std::vector<double> envelope(std::span<const float> audio) {
    const std::vector<dsp::Complex> analytic = analyticOversampled(audio);
    std::vector<double> out(audio.size() * kOversample);
    for (std::size_t i = 0; i < out.size(); ++i)
        out[i] = static_cast<double>(std::abs(analytic[i]));
    return out;
}

double envelopePeak(std::span<const float> audio) {
    double largest = 0.0;
    for (const dsp::Complex& s : analyticOversampled(audio))
        largest = std::max(largest, static_cast<double>(std::abs(s)));
    return largest;
}

double dataEnvelopeRms(std::span<const float> filtered, std::size_t data_start,
                       std::size_t data_samples) {
    assert(data_samples > 0 && data_start + data_samples <= filtered.size());
    const std::vector<double> magnitude = envelope(filtered);
    double power = 0.0;
    const std::size_t first = data_start * kOversample;
    const std::size_t last = (data_start + data_samples) * kOversample;
    for (std::size_t i = first; i < last; ++i)
        power += magnitude[i] * magnitude[i];
    return std::sqrt(power / static_cast<double>(last - first));
}

}  // namespace ultra::tx
