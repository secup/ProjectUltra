#pragma once

// One sender's signal on its way to one receiver: gain, Watterson fading and the dial offset
// between the two radios. A path takes the sender's analytic signal (the Transmitter makes it
// once for every path) and gives the receiver real audio; the first path adds no delay.

#include <complex>
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "base/design_channel.hpp"
#include "sim/fading_tap.hpp"
#include "sim/random.hpp"

namespace ultra::sim {

// A fading path's profile: one of base's design channels (base/design_channel.hpp, ITU-R F.1487:
// two paths of equal mean power, the second delay_s later, each with a Doppler frequency spread of
// spread_hz), or any other two-path profile a test states.
using FadingProfile = ItuChannel;

using ultra::kItuGood;
using ultra::kItuModerate;
using ultra::kItuPoor;

struct PathConfig {
    double gain = 1.0;                    // amplitude
    std::optional<FadingProfile> fading;  // none: a single path of constant gain (AWGN)
    double dial_offset_hz = 0.0;          // the receiver hears the sender this far up
};

class Path {
   public:
    Path(const PathConfig& config, const Random& random);

    // One analytic sample in, one real sample out.
    float step(std::complex<double> analytic);
    void process(std::span<const std::complex<double>> analytic, std::span<float> output);

    // The path's current response at frequency_hz (above 0): an analytic input e^(j w n) leaves
    // as Re{H e^(j w n)}, moved up by the dial offset.
    std::complex<double> frequencyResponse(double frequency_hz) const;

   private:
    PathConfig config_;
    std::vector<FadingTap> taps_;                // two for a fading path, none otherwise
    std::vector<std::complex<double>> delayed_;  // a ring holding the second path's delay
    std::size_t delayed_head_ = 0;
    double offset_phase_ = 0.0;
};

}  // namespace ultra::sim
