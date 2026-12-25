#include "rx/sense_spectrum.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>
#include <utility>

namespace ultra::rx {
namespace {

// The channel's centre falls on a bin, so the baseband needs no mixer.
constexpr std::size_t kCentreBin = 64;
static_assert(static_cast<double>(kCentreBin) * kSenseBinHz == kChannelCentreHz);

}  // namespace

std::vector<float> hannWindow(std::size_t samples) {
    std::vector<float> window(samples);
    for (std::size_t n = 0; n < samples; ++n)
        window[n] = static_cast<float>(
            0.5 - 0.5 * std::cos(2.0 * std::numbers::pi * static_cast<double>(n) /
                                 static_cast<double>(samples)));
    return window;
}

SenseBins sentBins(Band band) {
    if (band == Band::Wide) return {0, kSenseBins};
    const auto from = static_cast<std::size_t>(std::ceil(1250.0 / kSenseBinHz));
    const auto to = static_cast<std::size_t>(std::floor(1750.0 / kSenseBinHz));
    return {from - kSenseFirstBin, to + 1 - kSenseFirstBin};
}

SenseSpectrum::SenseSpectrum(Band band)
    : sent_(sentBins(band)),
      fft_(kSenseFftSamples),
      baseband_fft_(kSenseBasebandFft),
      window_(hannWindow(kSenseFftSamples)),
      last_(kSenseHopSamples),
      work_(kSenseFftSamples),
      baseband_(kSenseBasebandFft) {}

bool SenseSpectrum::push(std::span<const float> hop) {
    assert(hop.size() == kSenseHopSamples);
    if (primed_) {
        for (std::size_t n = 0; n < kSenseHopSamples; ++n) {
            work_[n] = last_[n] * window_[n];
            work_[n + kSenseHopSamples] = hop[n] * window_[n + kSenseHopSamples];
        }
        fft_.forward(work_);
        for (std::size_t k = 0; k < kSenseBins; ++k)
            power_[k] = std::norm(work_[kSenseFirstBin + k]);
        rebuild();
    } else {
        tail_.fill({});
    }
    std::ranges::copy(hop, last_.begin());
    return std::exchange(primed_, true);
}

// Hann windows half a length apart add to one, so the kept bins' inverse transforms, overlapped,
// are the audio in that band.
void SenseSpectrum::rebuild() {
    std::ranges::fill(baseband_, dsp::Complex{});
    for (std::size_t k = sent_.first; k < sent_.end; ++k) {
        if (left_out_[k]) continue;
        const std::size_t bin = kSenseFirstBin + k;
        baseband_[(bin + kSenseBasebandFft - kCentreBin) % kSenseBasebandFft] = work_[bin];
    }
    baseband_fft_.inverse(baseband_);
    for (std::size_t n = 0; n < kSenseBasebandHop; ++n) {
        const dsp::Complex z = tail_[n] + baseband_[n];
        const float size = std::abs(z);
        phases_[n] = size > 0.0F ? z / size : dsp::Complex{};
        tail_[n] = baseband_[n + kSenseBasebandHop];
    }
}

}  // namespace ultra::rx
