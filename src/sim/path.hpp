#pragma once

// One sender's signal on its way to one receiver: gain, its slow level changes, Watterson fading
// and the dial offset between the two radios, with its changes. A path takes the sender's analytic
// signal (the Transmitter makes it once for every path) and gives the receiver real audio; the
// first path adds no delay.

#include <complex>
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "base/design_channel.hpp"
#include "sim/dial_profile.hpp"
#include "sim/fading_tap.hpp"
#include "sim/level_profile.hpp"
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
    LevelProfile level{};                 // the gain's slow change over air time (QSB); none: fixed
    std::optional<FadingProfile> fading;  // none: a single path of constant gain (AWGN)
    double dial_offset_hz = 0.0;          // the receiver hears the sender this far up
    DialProfile dial_change{};            // added to dial_offset_hz over air time; none: fixed
};

class Path {
   public:
    Path(const PathConfig& config, const Random& random);

    // One analytic sample in, one real sample out.
    float step(std::complex<double> analytic);
    void process(std::span<const std::complex<double>> analytic, std::span<float> output);

    // The path's current response at frequency_hz (above 0): an analytic input e^(j w n) leaves
    // as Re{H e^(j w n)}, moved up by the dial offset in force (dialOffsetHz).
    std::complex<double> frequencyResponse(double frequency_hz) const;

    // The level profile's gain at the path's current sample, in dB (0 with no profile).
    double levelDb() const { return level_db_; }
    // The dial offset in force: dial_offset_hz plus the dial change at the path's current step.
    double dialOffsetHz() const { return offset_hz_; }

    // The level and the dial change are evaluated every kLevelStepSamples (1 ms) of air time, at
    // whole multiples of it counted from the path's first sample, so any split of the stream gives
    // the same output. A profile's slowest meaningful change (QSB, seconds) moves well under 0.01
    // dB in a step; a dial drifting 0.05 Hz/s moves 5e-5 Hz. The offset's phase runs on unbroken
    // through every change, as a synthesizer's output does.
    static constexpr std::size_t kLevelStepSamples = 48;

   private:
    void updateProfiles();

    PathConfig config_;
    std::size_t sample_ = 0;  // samples stepped since the path's first
    double level_db_ = 0.0;
    double level_gain_ = 1.0;
    double offset_hz_ = 0.0;
    std::vector<FadingTap> taps_;                // two for a fading path, none otherwise
    std::vector<std::complex<double>> delayed_;  // a ring holding the second path's delay
    std::size_t delayed_head_ = 0;
    double offset_phase_ = 0.0;
};

}  // namespace ultra::sim
