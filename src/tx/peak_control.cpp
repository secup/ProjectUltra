#include "tx/peak_control.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "base/units.hpp"
#include "dsp/fft.hpp"

namespace ultra::tx {

namespace {

using dsp::Complex;

// Silence on each side of the signal inside the FFT: the tails it keeps, and as much again so the
// circular filter's tails stay off the other end. The transform is padded further, with silence
// after the signal, to dsp::fastLength: a whole burst's length can carry a large prime factor.
constexpr std::size_t kGuardSamples = 2 * kPeakControlTailSamples;

struct Band {
    std::size_t first_bin;
    std::size_t end_bin;  // one past the last
};

Band bandBins(const PeakControl& control, std::size_t length) {
    const double per_bin = kSampleRateHz / static_cast<double>(length);
    return {static_cast<std::size_t>(std::floor(control.low_hz / per_bin)),
            static_cast<std::size_t>(std::ceil(control.high_hz / per_bin)) + 1};
}

// Keeps the band's positive frequencies only: the result is analytic and in band. `gain` scales
// what is kept (2 turns a real signal's spectrum into its analytic signal's).
void keepBand(const dsp::Fft& fft, const Band& band, float gain, std::span<Complex> signal) {
    fft.forward(signal);
    for (std::size_t k = 0; k < signal.size(); ++k)
        signal[k] = k >= band.first_bin && k < band.end_bin ? signal[k] * gain : Complex{};
    fft.inverse(signal);
}

double envelopeRms(std::span<const Complex> signal) {
    double sum = 0.0;
    for (const Complex& z : signal)
        sum += static_cast<double>(std::norm(z));
    return std::sqrt(sum / static_cast<double>(signal.size()));
}

void clipEnvelope(std::span<Complex> signal, float level) {
    for (Complex& z : signal) {
        const float magnitude = std::abs(z);
        if (magnitude > level) z *= level / magnitude;
    }
}

// Raised-cosine fades over the first and last kPeakControlTailSamples.
void fadeTails(std::span<Complex> kept) {
    for (std::size_t n = 0; n < kPeakControlTailSamples; ++n) {
        const auto w =
            static_cast<float>(0.5 - 0.5 * std::cos(std::numbers::pi * static_cast<double>(n) /
                                                    static_cast<double>(kPeakControlTailSamples)));
        kept[n] *= w;
        kept[kept.size() - 1 - n] *= w;
    }
}

}  // namespace

double envelopePaprDb(std::span<const float> audio) {
    const dsp::Fft fft(dsp::fastLength(audio.size() + 2 * kGuardSamples));
    std::vector<Complex> z(fft.length());
    std::copy(audio.begin(), audio.end(), z.begin() + kGuardSamples);
    // Every positive bin: (N + 1) / 2 keeps an odd length's last one, an even length's Nyquist
    // bin is no positive frequency.
    keepBand(fft, {1, (fft.length() + 1) / 2}, 2.0F, z);
    const std::span<const Complex> frame(z.data() + kGuardSamples, audio.size());
    double largest = 0.0;
    for (const Complex& s : frame)
        largest = std::max(largest, static_cast<double>(std::abs(s)));
    const double rms = envelopeRms(frame);
    return rms > 0.0 ? dbFromAmplitudeRatio(largest / rms) : 0.0;
}

Controlled controlPeak(std::span<const float> audio, const PeakControl& control, double peak) {
    const dsp::Fft fft(dsp::fastLength(audio.size() + 2 * kGuardSamples));
    const Band band = bandBins(control, fft.length());
    std::vector<Complex> z(fft.length());
    std::copy(audio.begin(), audio.end(), z.begin() + kGuardSamples);
    keepBand(fft, band, 2.0F, z);
    const std::span<Complex> frame(z.data() + kGuardSamples, audio.size());
    for (int i = 0; i < control.iterations; ++i) {
        clipEnvelope(frame, static_cast<float>(control.clip_ratio * envelopeRms(frame)));
        keepBand(fft, band, 1.0F, z);
    }
    const std::span<Complex> kept(z.data() + kGuardSamples - kPeakControlTailSamples,
                                  audio.size() + 2 * kPeakControlTailSamples);
    fadeTails(kept);
    float largest = 0.0F;
    for (const Complex& s : kept)
        largest = std::max(largest, std::abs(s));
    const float gain = largest > 0.0F ? static_cast<float>(peak) / largest : 0.0F;
    Controlled out{.samples = std::vector<float>(kept.size()), .lead = kPeakControlTailSamples};
    for (std::size_t n = 0; n < kept.size(); ++n)
        out.samples[n] = kept[n].real() * gain;
    return out;
}

}  // namespace ultra::tx
