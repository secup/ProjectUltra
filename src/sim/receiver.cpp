#include "sim/receiver.hpp"

#include <algorithm>
#include <cmath>
#include <span>

#include "base/units.hpp"

namespace ultra::sim {

Receiver::Receiver(const ReceiverConfig& config, const Random& random)
    : config_(config),
      noise_(random.child("receiver:noise")),
      gain_(amplitudeRatioFromDb(config.rx_gain_db)) {
    if (!config_.if_filter) return;
    const std::span<const dsp::Complex> taps = config_.if_filter->taps();
    filter_.emplace(taps);
    latency_ = taps.size() / 2 + filter_->blockSamples();
}

float Receiver::step(float air, bool keyed) {
    double noise = 0.0;
    return step(air, keyed, noise);
}

float Receiver::step(float air, bool keyed, double& noise) {
    // The noise is drawn on every sample, keyed or not, so its realisation depends on the sample
    // index alone and not on when the station transmits.
    noise = config_.noise_sigma * noise_.gaussian();
    const double antenna = keyed ? 0.0 : static_cast<double>(air) + noise;
    double audio = antenna;
    if (filter_) audio = filter_->step(dsp::Complex(static_cast<float>(antenna), 0.0f)).real();
    if (keyed) return 0.0f;
    const double input = gain_ * audio;
    if (std::abs(input) > 1.0) ++clipped_samples_;
    return static_cast<float>(std::clamp(input, -1.0, 1.0));
}

}  // namespace ultra::sim
