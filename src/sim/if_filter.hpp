#pragma once

// The receiving radio's IF filter as heard at its audio output: a linear-phase band filter on the
// received audio, noise included, tilted as the receive chain tilts it (sim/if_tilt.hpp). A
// radio states a filter by its -6 dB edges, so low_hz and high_hz are the -6 dB points. Let T be
// the tilt's gain (ifTiltGain, 1 with no tilt) and e = 10^(-kIfStopbandDb / 20). The response H
// keeps two promises:
// - From low_hz + transition_hz / 2 to high_hz - transition_hz / 2, |H / T - 1| <= e (1 + e) + e.
//   That is the band filter's error times the tilt FIR's gain, plus the tilt FIR's own error;
//   with no tilt the bound is e.
// - Below low_hz - transition_hz / 2 and above high_hz + transition_hz / 2, |H| <= e max T, with
//   max T taken over that flat band.

#include <cstddef>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "dsp/band_filter.hpp"
#include "dsp/fft.hpp"

namespace ultra::sim {

struct IfFilterConfig {
    double low_hz;
    double high_hz;
    // Flat to 60 dB down: DSP radios 50-150 Hz, crystal filters wider.
    double transition_hz = 100.0;
    // The chain's gain at high_hz over low_hz, linear in dB between them (sim/if_tilt.hpp).
    double tilt_db = 0.0;
};

// A radio filter's ultimate rejection: 60-80 dB.
inline constexpr double kIfStopbandDb = 60.0;

// The steepest tilt designed, either way. A receive chain tilts a few dB. Up to 12 dB the tilt
// FIR stays under half the band filter's Kaiser estimate on the 500 Hz, 2.4 kHz and 2.6 kHz
// filters measured, and within it from 200 Hz to 3.2 kHz; the tests prove the design up to this
// bound (tests/sim/test_if_tilt.cpp).
inline constexpr double kMaxIfTiltDb = 12.0;

// The design is dsp's band filter (dsp/band_filter.hpp), designed at the receiver's rate,
// kSampleRateHz, the only rate the simulated receiver runs at. Its rejection is kIfStopbandDb
// plus the tilt FIR's peak outside the band over T's flat-band peak, so the cascade keeps the
// stopband promise.

// The longest band filter designed (dsp::kMaxBandFilterTaps): a skirt under ~5 Hz at 48 kHz is
// refused (no radio's filter is that steep). The tilt FIR adds at most the band filter's Kaiser
// estimate in taps.
inline constexpr std::size_t kMaxIfFilterTaps = dsp::kMaxBandFilterTaps;

// A filter the designer can try (dsp::isValid at kIfStopbandDb): finite edges; the lower skirt
// above 0 Hz, the passband wider than one transition and the upper skirt below the Nyquist
// frequency; a Kaiser estimate whose length limit stays within kMaxIfFilterTaps; and a finite
// tilt within kMaxIfTiltDb. Allocates nothing.
bool isValid(const IfFilterConfig& config);

// A designed filter: odd length, symmetric (real) taps whose response keeps the promise above.
// The band filter is the first odd length from the Kaiser estimate up that keeps its own promise
// (not a proven global minimum), convolved with the tilt FIR. Only design() makes one.
class IfFilter {
   public:
    // The filter, or nothing when the config is not valid, its tilt FIR does not fit
    // (designIfTilt), or no band filter length up to twice the Kaiser estimate keeps the promise.
    static std::optional<IfFilter> design(const IfFilterConfig& config);

    const IfFilterConfig& config() const { return config_; }
    std::span<const dsp::Complex> taps() const { return taps_; }

   private:
    IfFilter(const IfFilterConfig& config, std::vector<dsp::Complex> taps)
        : config_(config), taps_(std::move(taps)) {}

    IfFilterConfig config_;
    std::vector<dsp::Complex> taps_;
};

// The worst deviation of real taps' response from the tilted target, bounded over the continuum
// (dsp/response_bound.hpp; the imaginary parts are ignored): |H / T - 1| in the flat band and |H|
// over max T in the stopbands. The promise bounds it by e (1 + e) + e, or by e with no tilt,
// where it is dsp::bandFilterWorstError's. Exposed for tests.
double ifFilterWorstError(std::span<const dsp::Complex> taps, const IfFilterConfig& config);

}  // namespace ultra::sim
