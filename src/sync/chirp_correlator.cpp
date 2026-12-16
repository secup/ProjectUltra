#include "sync/chirp_correlator.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <numbers>
#include <optional>

#include "base/units.hpp"
#include "dsp/kaiser.hpp"

namespace ultra::sync {

namespace {

// The band filter's transition outside the sweep's band, and its rejection.
constexpr double kBandTransitionHz = 100.0;
constexpr double kBandStopbandDb = 60.0;

// A complex band filter passing low_hz..high_hz above 0 Hz only: real audio in, the band's
// analytic signal (at half amplitude) out. Kaiser-windowed, flat to the band's edges.
std::vector<dsp::Complex> bandTaps(const ChirpGeometry& geometry) {
    const double centre_hz = (geometry.low_hz + geometry.high_hz) / 2.0;
    const double cutoff =
        (geometry.high_hz - geometry.low_hz + kBandTransitionHz) / 2.0 / kSampleRateHz;
    auto length = static_cast<std::size_t>(
        std::ceil(dsp::kaiserLengthEstimate(kBandStopbandDb, kBandTransitionHz / kSampleRateHz)));
    length += length % 2 == 0 ? 1 : 0;
    const dsp::KaiserWindow window(dsp::kaiserBeta(kBandStopbandDb));
    const double middle = static_cast<double>(length - 1) / 2.0;
    std::vector<dsp::Complex> taps(length);
    for (std::size_t n = 0; n < length; ++n) {
        const double t = static_cast<double>(n) - middle;
        const double lowpass =
            t == 0.0 ? 2.0 * cutoff
                     : std::sin(2.0 * std::numbers::pi * cutoff * t) / (std::numbers::pi * t);
        // Lowpass weights go negative: std::polar takes no negative magnitude.
        const double angle = 2.0 * std::numbers::pi * centre_hz * t / kSampleRateHz;
        const double weight = lowpass * window(t / middle);
        taps[n] = {static_cast<float>(weight * std::cos(angle)),
                   static_cast<float>(weight * std::sin(angle))};
    }
    return taps;
}

std::vector<dsp::Complex> matchedTaps(const std::vector<dsp::Complex>& sweep) {
    std::vector<dsp::Complex> taps(sweep.rbegin(), sweep.rend());
    for (dsp::Complex& tap : taps)
        tap = std::conj(tap);
    return taps;
}

// The band filter's delay: half its taps (linear phase) and its block.
SampleTime bandDelay(const dsp::FftFir& band) {
    return static_cast<SampleTime>(band.tapCount() / 2) +
           static_cast<SampleTime>(band.blockSamples());
}

// The matched filters' longest block within max_lag: the lag is the sweep, less one, plus the
// matched block and the band's delay.
std::optional<std::size_t> matchedBlockBound(std::size_t sweep, const dsp::FftFir& band,
                                             std::optional<SampleTime> max_lag) {
    if (!max_lag) return std::nullopt;
    const SampleTime room = *max_lag - static_cast<SampleTime>(sweep) + 1 - bandDelay(band);
    return static_cast<std::size_t>(std::max<SampleTime>(room, 1));
}

double energyOf(const std::vector<dsp::Complex>& samples) {
    double energy = 0.0;
    for (const dsp::Complex& sample : samples)
        energy += std::norm(std::complex<double>(sample));
    return energy;
}

}  // namespace

struct ChirpCorrelator::Filters {
    std::vector<dsp::Complex> band;
    std::vector<dsp::Complex> up;
    std::vector<dsp::Complex> down;
};

ChirpCorrelator::ChirpCorrelator(const ChirpGeometry& geometry, std::optional<SampleTime> max_lag)
    : ChirpCorrelator(geometry,
                      Filters{.band = bandTaps(geometry),
                              .up = chirpSweep(geometry, true),
                              .down = chirpSweep(geometry, false)},
                      max_lag) {}

ChirpCorrelator::ChirpCorrelator(const ChirpGeometry& geometry, const Filters& filters,
                                 std::optional<SampleTime> max_lag)
    : band_(filters.band),
      up_(matchedTaps(filters.up), matchedBlockBound(filters.up.size(), band_, max_lag)),
      down_(matchedTaps(filters.down), matchedBlockBound(filters.down.size(), band_, max_lag)),
      sweep_samples_(filters.up.size()),
      template_energy_(energyOf(filters.up)),
      noise_bandwidth_hz_(energyOf(filters.band) * kSampleRateHz),
      time_bandwidth_(geometry.sweep_s * noise_bandwidth_hz_),
      // Every FFT block an output comes from: back two blocks and the sweep.
      energy_ring_(sweep_samples_ + 2 * up_.blockSamples() + 1, 0.0) {
    // The band output at step n is the input's analytic signal at n - (taps - 1) / 2 - block;
    // the matched output at step n reads band outputs n - block - (N - 1) .. n - block.
    const SampleTime band_delay = bandDelay(band_);
    lag_ = static_cast<SampleTime>(sweep_samples_) + static_cast<SampleTime>(up_.blockSamples()) -
           1 + band_delay;
    band_lead_ = lag_ - band_delay;
    // A float FFT convolution of length L errs by about eps^2 log2(L) of its input's energy
    // times the template's. Counted as noise, scaled so that error alone reads S * TB <= 1.
    const auto fft_length = static_cast<double>(up_.tapCount() + up_.blockSamples() - 1);
    const double eps = std::numeric_limits<float>::epsilon();
    arithmetic_floor_ = time_bandwidth_ * eps * eps * std::log2(fft_length);
}

ChirpStatistic ChirpCorrelator::step(float sample, ChirpCorrelations* matched) {
    const dsp::Complex band = band_.step(dsp::Complex(sample, 0.0f));
    const Energies energies = updateEnergies(band);
    const ChirpCorrelations outputs{up_.step(band), down_.step(band)};
    if (matched) *matched = outputs;
    const double up = std::norm(std::complex<double>(outputs.up));
    const double down = std::norm(std::complex<double>(outputs.down));
    const double energy = energies.window + arithmetic_floor_ * energies.span;
    const double scale = energy > 0.0 ? time_bandwidth_ / (energy * template_energy_) : 0.0;
    return {.position = now_++ - lag_,
            .up = up * scale,
            .down = down * scale,
            .band_energy = energies.band};
}

// The energy of the band outputs the matched filters read this step (they trail the band by the
// matched filter's block, so the window enters `block` samples back and leaves N after that), and
// of the whole ring, which spans every FFT block the output comes from.
ChirpCorrelator::Energies ChirpCorrelator::updateEnergies(dsp::Complex band) {
    const std::size_t size = energy_ring_.size();
    const double energy = std::norm(std::complex<double>(band));
    span_sum_ += energy - energy_ring_[energy_head_];
    energy_ring_[energy_head_] = energy;
    const std::size_t entering = (energy_head_ + size - up_.blockSamples()) % size;
    const std::size_t leaving = (entering + size - sweep_samples_) % size;
    window_sum_ += energy_ring_[entering] - energy_ring_[leaving];
    if (++since_recount_ >= sweep_samples_) {
        // Running sums drift by their rounding; recount them once per sweep length.
        window_sum_ = 0.0;
        span_sum_ = 0.0;
        for (std::size_t k = 0; k < size; ++k) {
            const double value = energy_ring_[(entering + size - k) % size];
            span_sum_ += value;
            window_sum_ += k < sweep_samples_ ? value : 0.0;
        }
        since_recount_ = 0;
    }
    energy_head_ = (energy_head_ + 1) % size;
    return {.window = window_sum_, .span = span_sum_, .band = energy};
}

}  // namespace ultra::sync
