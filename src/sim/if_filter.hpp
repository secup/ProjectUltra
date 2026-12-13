#pragma once

// The receiving radio's IF filter, seen from its audio output: a linear-phase band filter on the
// received audio, noise included. A radio states a filter by its -6 dB edges, so low_hz and
// high_hz are the -6 dB points; the response is flat within 10^(-kIfStopbandDb / 20) from
// low_hz + transition_hz / 2 to high_hz - transition_hz / 2 and that far down outside
// low_hz - transition_hz / 2 .. high_hz + transition_hz / 2.

#include <cstddef>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "dsp/fft.hpp"

namespace ultra::sim {

struct IfFilterConfig {
    double low_hz;
    double high_hz;
    double transition_hz =
        100.0;  // flat to 60 dB down: DSP radios 50-150 Hz, crystal filters wider
};

// A radio filter's ultimate rejection: 60-80 dB.
inline constexpr double kIfStopbandDb = 60.0;

// The longest filter designed: the length grows to at most twice the Kaiser estimate, within
// this, so a skirt under ~5 Hz at 48 kHz is refused (no radio's filter is that steep) and the
// response check's FFT (8 times the taps, a power of two) stays at 2^19 points.
inline constexpr std::size_t kMaxIfFilterTaps = 65535;

// Every filter is designed at the receiver's rate, kSampleRateHz (base/units.hpp), the only rate
// the simulated receiver runs at: a filter designed at another rate puts its edges elsewhere
// (1250-1750 Hz designed at 96 kHz passes 625-875 Hz at 48 kHz), so the rate is no parameter.

// A filter the designer can try: finite edges; the lower skirt above 0 Hz, the passband wider than
// one transition and the upper skirt below the Nyquist frequency; and a Kaiser estimate whose
// length limit stays within kMaxIfFilterTaps. Allocates nothing.
bool isValid(const IfFilterConfig& config);

// A designed filter: odd length, symmetric (real) taps whose response keeps the promise above:
// the first odd length from the Kaiser estimate up that does (not a proven global minimum).
// Only design() makes one.
class IfFilter {
   public:
    // The filter, or nothing when the config is not valid or no length up to twice the Kaiser
    // estimate keeps the promise.
    static std::optional<IfFilter> design(const IfFilterConfig& config);

    const IfFilterConfig& config() const { return config_; }
    std::span<const dsp::Complex> taps() const { return taps_; }

   private:
    IfFilter(const IfFilterConfig& config, std::vector<dsp::Complex> taps)
        : config_(config), taps_(std::move(taps)) {}

    IfFilterConfig config_;
    std::vector<dsp::Complex> taps_;
};

// The worst deviation of the taps' response from the promise: |H| - 1 in the passband, |H| in the
// stopbands. Exposed for tests.
double ifFilterWorstError(std::span<const dsp::Complex> taps, const IfFilterConfig& config);

}  // namespace ultra::sim
