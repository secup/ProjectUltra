#pragma once

// The receiving radio and its sound card: the sum of every path that reaches the station, its
// noise floor (added once, whoever is sending), the IF filter, the audio gain the operator set
// and the sound card's full scale. While the station's own transmitter is keyed, the T/R switch
// has the antenna and the radio mutes its audio: the sound card hears zeros.

#include <cstddef>
#include <cstdint>
#include <optional>

#include "dsp/fir.hpp"
#include "sim/if_filter.hpp"
#include "sim/random.hpp"

namespace ultra::sim {

struct ReceiverConfig {
    double noise_sigma = 0.0;                          // real white noise at 48 kHz; see noise.hpp
    std::optional<IfFilter> if_filter = std::nullopt;  // none: the audio passes as it arrives
    double rx_gain_db = 0.0;  // AF, line and card gain, anywhere over tens of dB
};

class Receiver {
   public:
    Receiver(const ReceiverConfig& config, const Random& random);

    // air: the sum of every path reaching this station; keyed: its own transmitter is keyed.
    // Returns the sound card's sample, within its full scale of -1..1.
    float step(float air, bool keyed);
    // The same sample, also returning the actual noise before summing at
    // the antenna. A keyed sample still draws noise on the air clock.
    float step(float air, bool keyed, double& noise);

    // Samples changed by the card's clamp, before resampling.
    std::uint64_t clippedSamples() const { return clipped_samples_; }

    // Output sample n carries air sample n - latencySamples(): the IF filter's delay.
    std::size_t latencySamples() const { return latency_; }

   private:
    ReceiverConfig config_;
    Random noise_;
    std::optional<dsp::FftFir> filter_;
    std::size_t latency_ = 0;
    double gain_;
    std::uint64_t clipped_samples_ = 0;
};

}  // namespace ultra::sim
