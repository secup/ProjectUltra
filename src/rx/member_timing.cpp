#include "rx/member_timing.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <vector>

#include "base/units.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::rx {

namespace {

// Each block is correlated coherently and the blocks' powers are summed, so the phase may wander
// between blocks: four symbols (85 ms) turn 0.13 cycle at 1.5 Hz, the chirp's CFO error on fading
// (0.8 Hz) plus ITU Moderate's Doppler, a 5 % loss.
constexpr std::size_t kBlockSamples = 4 * phy::kRobustSymbolSamples;

// The power-weighted mean index of the main lobe: the samples around the profile's peak above half
// its power. One path's lobe is symmetric about it; paths closer than the lobe (about 24 samples:
// the robust modulations fill about 2 kHz) merge, and their mean delay is what drifts with the
// clock.
double lobeCentre(const std::vector<double>& power) {
    const auto peak = static_cast<std::size_t>(std::ranges::max_element(power) - power.begin());
    const double half = 0.5 * power[peak];
    std::size_t low = peak;
    while (low > 0 && power[low - 1] > half)
        --low;
    std::size_t high = peak;
    while (high + 1 < power.size() && power[high + 1] > half)
        ++high;
    double weight = 0.0;
    double moment = 0.0;
    for (std::size_t i = low; i <= high; ++i) {
        weight += power[i];
        moment += power[i] * static_cast<double>(i);
    }
    return moment / weight;
}

// One block's correlation with the received span at every lag, by FFT: `received` holds the span
// from lag -reach, `copy` the block's reference times the CFO's phasor; on return `received` holds
// the correlation from lag -reach.
void correlate(const dsp::Fft& fft, std::vector<dsp::Complex>& received,
               std::vector<dsp::Complex>& copy) {
    fft.forward(received);
    fft.forward(copy);
    for (std::size_t k = 0; k < received.size(); ++k)
        received[k] *= std::conj(copy[k]);
    fft.inverse(received);
}

}  // namespace

std::optional<FrameTiming> measureFrame(std::span<const dsp::Complex> analytic,
                                        std::span<const float> reference,
                                        const TimingSearch& search) {
    const auto reach = static_cast<std::size_t>(std::ceil(search.reach));
    const std::size_t window = kBlockSamples + 2 * reach;
    const dsp::Fft fft(std::bit_ceil(window));
    const double ratio = search.stride / static_cast<double>(phy::kRobustSymbolSamples);
    const double omega = 2.0 * std::numbers::pi * search.cfo_hz / kSampleRateHz;
    std::vector<double> profile(2 * reach + 1, 0.0);
    std::vector<dsp::Complex> received(fft.length());
    std::vector<dsp::Complex> copy(fft.length());
    double rounding = 0.0;
    double at = 0.0;
    std::size_t blocks = 0;
    for (std::size_t start = 0; start + kBlockSamples <= reference.size(); start += kBlockSamples) {
        const double expected = search.first + ratio * static_cast<double>(start);
        const double base = std::round(expected) - static_cast<double>(reach);
        if (base < 0.0 || base + static_cast<double>(window) > static_cast<double>(analytic.size()))
            continue;
        const auto from = analytic.begin() + static_cast<std::ptrdiff_t>(base);
        std::fill(std::copy(from, from + static_cast<std::ptrdiff_t>(window), received.begin()),
                  received.end(), dsp::Complex{});
        std::ranges::fill(copy, dsp::Complex{});
        for (std::size_t m = 0; m < kBlockSamples; ++m)
            copy[m] = static_cast<float>(reference[start + m]) *
                      std::polar(1.0F, static_cast<float>(omega * static_cast<double>(m)));
        correlate(fft, received, copy);
        for (std::size_t lag = 0; lag < profile.size(); ++lag)
            profile[lag] += std::norm(std::complex<double>(received[lag]));
        rounding += std::round(expected) - expected;
        at += static_cast<double>(start) + 0.5 * static_cast<double>(kBlockSamples);
        ++blocks;
    }
    if (blocks == 0) return std::nullopt;
    const auto count = static_cast<double>(blocks);
    return FrameTiming{.at = at / count,
                       .lag = lobeCentre(profile) - static_cast<double>(reach) + rounding / count};
}

}  // namespace ultra::rx
