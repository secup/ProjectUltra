#include "phy/fsk16.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <complex>
#include <limits>
#include <numbers>

#include "base/units.hpp"
#include "dsp/kaiser.hpp"

namespace ultra::phy {

namespace {

int toneBin(int tone) {
    return kFsk16FirstBin + kFsk16SpacingBins * tone;
}

// ln I0(x), exact below 30 and by Hankel's expansion above (its next term is under 3e-6 there).
double logBesselI0(double x) {
    if (x < 30.0) return std::log(dsp::besselI0(x));
    return x - 0.5 * std::log(2.0 * std::numbers::pi * x) +
           std::log1p(1.0 / (8.0 * x) + 9.0 / (128.0 * x * x));
}

double logSumExp(double a, double b) {
    return std::max(a, b) + std::log1p(std::exp(-std::abs(a - b)));
}

// The signal-bearing bin's law, Y = h + n with h a Rician path: a line of power a2 and scatter,
// so |Y|^2 has mean a2 + v and v = scatter + noise. Moments of the frame's symbols give both.
struct Rician {
    double a2;
    double v;
};

// Each tone's bits (the Gray code's inverse), MSB first.
constexpr std::array<int, kFsk16Tones> kToneValue = [] {
    std::array<int, kFsk16Tones> values{};
    for (int tone = 0; tone < kFsk16Tones; ++tone)
        values[static_cast<std::size_t>(tone ^ (tone >> 1))] = tone;
    return values;
}();

Rician ricianFromMoments(double mean, double variance, double noise) {
    // mean = a2 + v and variance = 2 a2 v + v^2, so v = mean - sqrt(mean^2 - variance).
    const double v = std::clamp(mean - std::sqrt(std::max(0.0, mean * mean - variance)), noise,
                                std::max(noise, mean));
    return {.a2 = std::max(0.0, mean - v), .v = v};
}

// The four bit LLRs of one symbol from its tone energies: each tone's log-likelihood ratio against
// noise alone, e (1/noise - 1/v) + ln I0(2 sqrt(a2 e) / v), marginalised over the tones.
void symbolLlrs(std::span<const double> energies, const Rician& law, double noise,
                std::span<float> llrs) {
    std::array<double, kFsk16Tones> metric{};
    for (std::size_t tone = 0; tone < metric.size(); ++tone) {
        const double e = energies[tone];
        metric[tone] =
            e * (1.0 / noise - 1.0 / law.v) + logBesselI0(2.0 * std::sqrt(law.a2 * e) / law.v);
    }
    for (int bit = 0; bit < kFsk16BitsPerSymbol; ++bit) {
        const int mask = 1 << (kFsk16BitsPerSymbol - 1 - bit);
        double zero = -std::numeric_limits<double>::infinity();
        double one = -std::numeric_limits<double>::infinity();
        for (std::size_t tone = 0; tone < metric.size(); ++tone) {
            double& side = (kToneValue[tone] & mask) != 0 ? one : zero;
            side = logSumExp(side, metric[tone]);
        }
        llrs[static_cast<std::size_t>(bit)] = static_cast<float>(zero - one);
    }
}

}  // namespace

double fsk16ToneHz(int tone) {
    return toneBin(tone) * kSampleRateHz / static_cast<double>(kRobustSymbolSamples);
}

void fsk16Modulate(std::span<const std::uint8_t> bits, double amplitude,
                   std::vector<float>& audio) {
    assert(bits.size() % kFsk16BitsPerSymbol == 0);
    for (std::size_t first = 0; first + kFsk16BitsPerSymbol <= bits.size();
         first += kFsk16BitsPerSymbol) {
        int value = 0;
        for (std::size_t b = 0; b < kFsk16BitsPerSymbol; ++b)
            value = (value << 1) | (bits[first + b] & 1);
        const auto bin = static_cast<std::size_t>(toneBin(value ^ (value >> 1)));
        for (std::size_t n = 0; n < kRobustSymbolSamples; ++n) {
            const double turns = static_cast<double>((bin * n) % kRobustSymbolSamples) /
                                 static_cast<double>(kRobustSymbolSamples);
            audio.push_back(
                static_cast<float>(amplitude * std::cos(2.0 * std::numbers::pi * turns)));
        }
    }
}

Fsk16Demodulator::Fsk16Demodulator() : fft_(kRobustSymbolSamples), work_(kRobustSymbolSamples) {}

FrameQuality Fsk16Demodulator::demodulate(std::span<const dsp::Complex> analytic,
                                          const SymbolGrid& grid, double cfo_hz,
                                          std::span<float> llrs) {
    assert(llrs.size() == kFsk16BitsPerSymbol * grid.count);
    std::ranges::fill(llrs, 0.0f);
    double noise = measure(analytic, grid, cfo_hz);
    // The symbol's total holds its signal bin and 15 bins of noise alone.
    double sum = 0.0;
    double sum_squares = 0.0;
    for (std::size_t k = 0; k < grid.count; ++k) {
        double total = 0.0;
        for (std::size_t tone = 0; tone < kFsk16Tones; ++tone)
            total += energies_[k * kFsk16Tones + tone];
        sum += total;
        sum_squares += total * total;
    }
    const double count = static_cast<double>(grid.count);
    const double mean = grid.count > 0 ? sum / count : 0.0;
    if (mean <= 0.0) return {.noise_per_bin = 0.0, .signal_per_bin = 0.0, .residual_cfo_hz = 0.0};
    // The FFT's own rounding is noise too: a noiseless frame still gives finite soft bits.
    const double eps = std::numeric_limits<float>::epsilon();
    noise =
        std::max(noise, eps * eps * std::log2(static_cast<double>(kRobustSymbolSamples)) * mean);
    const double noise_bins = kFsk16Tones - 1;
    const Rician law =
        ricianFromMoments(mean - noise_bins * noise,
                          sum_squares / count - mean * mean - noise_bins * noise * noise, noise);
    for (std::size_t k = 0; k < grid.count; ++k) {
        symbolLlrs(std::span(energies_).subspan(k * kFsk16Tones, kFsk16Tones), law, noise,
                   llrs.subspan(k * kFsk16BitsPerSymbol, kFsk16BitsPerSymbol));
    }
    return {
        .noise_per_bin = noise, .signal_per_bin = law.a2 + law.v - noise, .residual_cfo_hz = 0.0};
}

// A symbol the span does not hold leaves its energies at 0: no evidence either way.
double Fsk16Demodulator::measure(std::span<const dsp::Complex> analytic, const SymbolGrid& grid,
                                 double cfo_hz) {
    energies_.assign(grid.count * kFsk16Tones, 0.0);
    double noise = 0.0;
    std::size_t noise_count = 0;
    for (std::size_t k = 0; k < grid.count; ++k) {
        const long long start = std::llround(grid.first + static_cast<double>(k) * grid.stride);
        if (start < 0 || static_cast<std::size_t>(start) + kRobustSymbolSamples > analytic.size())
            continue;
        for (std::size_t n = 0; n < kRobustSymbolSamples; ++n) {
            const double phase =
                -2.0 * std::numbers::pi * cfo_hz * static_cast<double>(n) / kSampleRateHz;
            work_[n] = analytic[static_cast<std::size_t>(start) + n] *
                       dsp::Complex(static_cast<float>(std::cos(phase)),
                                    static_cast<float>(std::sin(phase)));
        }
        fft_.forward(work_);
        for (int tone = 0; tone < kFsk16Tones; ++tone) {
            const auto bin = static_cast<std::size_t>(toneBin(tone));
            energies_[k * kFsk16Tones + static_cast<std::size_t>(tone)] =
                std::norm(std::complex<double>(work_[bin]));
            // The bins between this tone and the next carry noise alone.
            for (std::size_t gap = 1; tone + 1 < kFsk16Tones && gap < kFsk16SpacingBins; ++gap) {
                noise += std::norm(std::complex<double>(work_[bin + gap]));
                ++noise_count;
            }
        }
    }
    return noise_count > 0 ? noise / static_cast<double>(noise_count) : 0.0;
}

}  // namespace ultra::phy
