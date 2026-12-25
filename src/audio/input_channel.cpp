#include "audio/input_channel.hpp"

namespace ultra::audio {

bool hasInputChannel(std::size_t channel, std::size_t channels, std::string& error) {
    if (channel >= 1 && channel <= channels) return true;
    error = channels == 0
                ? "the sound input does not tell how many channels it has: hear them all together"
                : "the sound input has " + std::to_string(channels) +
                      (channels == 1 ? " channel" : " channels") + ", and channel " +
                      std::to_string(channel) + " was chosen";
    return false;
}

void pickChannel(std::span<const float> interleaved, std::size_t channels, std::size_t channel,
                 std::span<float> picked) {
    std::size_t at = channel - 1;
    for (float& sample : picked) {
        sample = interleaved[at];
        at += channels;
    }
}

std::span<const float> InputChannel::of(std::span<const float> interleaved) {
    if (interleaved.size() != picked_.size() * channels_) return {};
    pickChannel(interleaved, channels_, channel_, picked_);
    return picked_;
}

}  // namespace ultra::audio
