#pragma once

// One sender's signal on its way to one receiver: gain, Watterson fading and the dial offset
// between the two radios, all on the analytic signal. Every path takes the same analytic filter,
// so every path has the same latency (docs/design/sim.md).

#include <complex>
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "dsp/analytic.hpp"
#include "sim/fading_tap.hpp"
#include "sim/random.hpp"

namespace ultra::sim {

// ITU-R F.1487: two paths of equal mean power, the second delay_s later, each with a Doppler
// frequency spread of spread_hz.
struct FadingProfile {
    double delay_s;
    double spread_hz;
};

inline constexpr FadingProfile kItuGood{.delay_s = 0.0005, .spread_hz = 0.1};
inline constexpr FadingProfile kItuModerate{.delay_s = 0.001, .spread_hz = 0.5};
inline constexpr FadingProfile kItuPoor{.delay_s = 0.002, .spread_hz = 1.0};

struct PathConfig {
    double gain = 1.0;                    // amplitude
    std::optional<FadingProfile> fading;  // none: a single path of constant gain (AWGN)
    double dial_offset_hz = 0.0;          // the receiver hears the sender this far up
};

class Path {
   public:
    Path(const PathConfig& config, const Random& random);

    float step(float input);
    void process(std::span<const float> input, std::span<float> output);

    // Output sample n carries input sample n - latencySamples() on the first path.
    std::size_t latencySamples() const { return analytic_.delaySamples(); }

    // The path's current response to a tone at frequency_hz (above 0): an input cos(w t) leaves
    // as Re{H e^(j w t)}, delayed by latencySamples() and moved up by the dial offset.
    std::complex<double> frequencyResponse(double frequency_hz) const;

   private:
    PathConfig config_;
    dsp::AnalyticFilter analytic_;
    std::vector<FadingTap> taps_;                // two for a fading path, none otherwise
    std::vector<std::complex<double>> delayed_;  // a ring holding the second path's delay
    std::size_t delayed_head_ = 0;
    double offset_phase_ = 0.0;
};

}  // namespace ultra::sim
