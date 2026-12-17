#include "sim/keying.hpp"

namespace ultra::sim {

Keying::Keying(const KeyingConfig& config)
    : config_(config),
      tx_delay_(samplesFromSeconds(config.tx_delay_s)),
      attack_(samplesFromSeconds(config.vox_attack_s)),
      hang_(samplesFromSeconds(config.vox_hang_s)),
      recovery_(samplesFromSeconds(config.rx_recovery_s)),
      command_line_(static_cast<std::size_t>(samplesFromSeconds(config.command_latency_s)), 0),
      released_at_(-recovery_) {}

bool Keying::delayedPtt(bool ptt) {
    if (command_line_.empty()) return ptt;
    const bool arrived = command_line_[command_head_] != 0;
    command_line_[command_head_] = ptt ? 1 : 0;
    command_head_ = (command_head_ + 1) % command_line_.size();
    return arrived;
}

bool Keying::keyedThisSample(float audio, bool ptt) {
    if (config_.mode == KeyingMode::Ptt) return delayedPtt(ptt);
    if (audio != 0.0f) {
        last_audio_ = now_;
        return true;
    }
    return keyed_ && now_ - last_audio_ <= hang_;
}

KeyState Keying::step(float audio, bool ptt) {
    const bool keyed = keyedThisSample(audio, ptt);
    if (keyed && !keyed_) keyed_at_ = now_;
    if (!keyed && keyed_) released_at_ = now_;
    keyed_ = keyed;
    const SampleTime lead = config_.mode == KeyingMode::Ptt ? tx_delay_ : attack_;
    const KeyState state{.keyed = keyed_,
                         .on_air = keyed_ && now_ - keyed_at_ >= lead,
                         .receiver_deaf = keyed_ || now_ - released_at_ < recovery_};
    ++now_;
    return state;
}

}  // namespace ultra::sim
