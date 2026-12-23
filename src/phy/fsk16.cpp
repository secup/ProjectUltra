#include "phy/fsk16.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <complex>
#include <limits>
#include <numbers>

#include "base/units.hpp"
#include "phy/soft_bits.hpp"

namespace ultra::phy {

namespace {

// Each tone's bits (the Gray code's inverse), MSB first.
constexpr std::array<std::size_t, kFsk16Tones> kToneValue = [] {
    std::array<std::size_t, kFsk16Tones> values{};
    for (std::size_t value = 0; value < values.size(); ++value)
        values[value ^ (value >> 1)] = value;
    return values;
}();

// One symbol's tone metrics from its tone energies: each tone's log-likelihood ratio against
// noise alone, e (1/noise - 1/v) + ln I0(2 sqrt(a2 e) / v).
void symbolMetrics(std::span<const double> energies, const RicianLaw& law, double noise,
                   std::span<double> metric) {
    for (std::size_t tone = 0; tone < metric.size(); ++tone) {
        const double e = energies[tone];
        metric[tone] =
            e * (1.0 / noise - 1.0 / law.v) + logBesselI0(2.0 * std::sqrt(law.a2 * e) / law.v);
    }
}

}  // namespace

void fsk16AppendTone(const ToneBank& bank, int tone, double amplitude, std::vector<float>& audio) {
    assert(tone >= 0 && tone < kFsk16Tones);
    const auto bin = bank.bin(static_cast<std::size_t>(tone));
    for (std::size_t n = 0; n < bank.symbol_samples; ++n) {
        const double turns = static_cast<double>((bin * n) % bank.symbol_samples) /
                             static_cast<double>(bank.symbol_samples);
        audio.push_back(static_cast<float>(amplitude * std::cos(2.0 * std::numbers::pi * turns)));
    }
}

void fsk16Modulate(const ToneBank& bank, std::span<const std::uint8_t> bits, double amplitude,
                   std::vector<float>& audio) {
    assert(bits.size() % kFsk16BitsPerSymbol == 0);
    for (std::size_t first = 0; first + kFsk16BitsPerSymbol <= bits.size();
         first += kFsk16BitsPerSymbol) {
        int value = 0;
        for (std::size_t b = 0; b < kFsk16BitsPerSymbol; ++b)
            value = (value << 1) | (bits[first + b] & 1);
        fsk16AppendTone(bank, value ^ (value >> 1), amplitude, audio);
    }
}

Fsk16Demodulator::Fsk16Demodulator(const ToneBank& bank)
    : bank_(bank), fft_(bank.symbol_samples), work_(bank.symbol_samples) {}

FrameQuality Fsk16Demodulator::demodulate(std::span<const dsp::Complex> analytic,
                                          const SymbolGrid& grid, double cfo_hz,
                                          std::span<float> llrs) {
    assert(llrs.size() == kFsk16BitsPerSymbol * grid.count);
    std::ranges::fill(llrs, 0.0f);
    symbols_.reset(kToneValue, kFsk16BitsPerSymbol, grid.count);
    double noise = measure(analytic, grid, cfo_hz);
    // The symbol's total holds its signal bin and 15 bins of noise alone. A symbol with no energy
    // at all was not heard (beyond the span, or digital silence) and is no part of the law.
    double sum = 0.0;
    double sum_squares = 0.0;
    std::size_t heard = 0;
    for (std::size_t k = 0; k < grid.count; ++k) {
        double total = 0.0;
        for (std::size_t tone = 0; tone < kFsk16Tones; ++tone)
            total += energies_[k * kFsk16Tones + tone];
        if (total == 0.0) continue;
        ++heard;
        sum += total;
        sum_squares += total * total;
    }
    const auto count = static_cast<double>(heard);
    const double mean = heard > 0 ? sum / count : 0.0;
    if (mean <= 0.0)
        return {.noise_per_bin = 0.0,
                .signal_per_bin = 0.0,
                .residual_cfo_hz = 0.0,
                .residual_estimate_hz = 0.0,
                .residual_bound_hz = std::numeric_limits<double>::infinity()};
    // The FFT's own rounding is noise too: a noiseless frame still gives finite soft bits.
    const double eps = std::numeric_limits<float>::epsilon();
    noise =
        std::max(noise, eps * eps * std::log2(static_cast<double>(bank_.symbol_samples)) * mean);
    const double noise_bins = kFsk16Tones - 1;
    const EnergyMoments signal_bin{
        .mean = mean - noise_bins * noise,
        .variance = sum_squares / count - mean * mean - noise_bins * noise * noise};
    RicianLaw law{};
    ricianLaws(std::span(&signal_bin, 1), noise, std::span(&law, 1));
    for (std::size_t k = 0; k < grid.count; ++k) {
        symbolMetrics(std::span(energies_).subspan(k * kFsk16Tones, kFsk16Tones), law, noise,
                      std::span(symbols_.metric).subspan(k * kFsk16Tones, kFsk16Tones));
    }
    softBits(symbols_, llrs);
    return {.noise_per_bin = noise,
            .signal_per_bin = law.a2 + law.v - noise,
            .residual_cfo_hz = 0.0,
            .residual_estimate_hz = 0.0,
            .residual_bound_hz = std::numeric_limits<double>::infinity()};
}

// The noise per bin from the heard symbols' tones, 15 of 16 of them noise alone, the 16th mostly
// above them all: the energy at 15/32 of their order is the noise's median, whatever the signal.
double Fsk16Demodulator::noiseOfTones() {
    if (order_.empty()) return 0.0;
    const auto middle = order_.begin() + static_cast<std::ptrdiff_t>(order_.size() * 15 / 32);
    std::ranges::nth_element(order_, middle);
    return *middle / std::numbers::ln2;
}

// A symbol the span does not hold, or not heard, leaves its energies at 0: no evidence either way.
double Fsk16Demodulator::measure(std::span<const dsp::Complex> analytic, const SymbolGrid& grid,
                                 double cfo_hz) {
    energies_.assign(grid.count * kFsk16Tones, 0.0);
    order_.clear();
    double noise = 0.0;
    std::size_t noise_count = 0;
    for (std::size_t k = 0; k < grid.count; ++k) {
        const long long start = std::llround(grid.first + static_cast<double>(k) * grid.stride);
        if (start < 0 || static_cast<std::size_t>(start) + bank_.symbol_samples > analytic.size())
            continue;
        if (!heardSymbol(analytic.subspan(static_cast<std::size_t>(start), bank_.symbol_samples)))
            continue;
        for (std::size_t n = 0; n < bank_.symbol_samples; ++n) {
            const double phase =
                -2.0 * std::numbers::pi * cfo_hz * static_cast<double>(n) / kSampleRateHz;
            work_[n] = analytic[static_cast<std::size_t>(start) + n] *
                       dsp::Complex(static_cast<float>(std::cos(phase)),
                                    static_cast<float>(std::sin(phase)));
        }
        fft_.forward(work_);
        const std::span<double> tones = std::span(energies_).subspan(k * kFsk16Tones, kFsk16Tones);
        for (std::size_t tone = 0; tone < kFsk16Tones; ++tone)
            tones[tone] = std::norm(std::complex<double>(work_[bank_.bin(tone)]));
        if (bank_.noiseOnTones()) order_.insert(order_.end(), tones.begin(), tones.end());
        for (const std::size_t bin : bank_.noise_bins)
            noise += std::norm(std::complex<double>(work_[bin]));
        noise_count += bank_.noise_bins.size();
    }
    if (bank_.noiseOnTones()) return noiseOfTones();
    return noise_count > 0 ? noise / static_cast<double>(noise_count) : 0.0;
}

}  // namespace ultra::phy
