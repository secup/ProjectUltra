#pragma once

// One channel of a sound input with several (docs/design/audio.md, One channel of the input): a
// radio on the left or the right alone is heard without the other side's noise.

#include <cstddef>
#include <span>
#include <string>
#include <vector>

namespace ultra::audio {

// Whether channel `channel`, from 1, is one of the input's `channels`; 0 channels: the input does
// not tell. False, with `error`, when it is not or nobody knows.
bool hasInputChannel(std::size_t channel, std::size_t channels, std::string& error);

// Channel `channel`, from 1 to `channels`, of `interleaved`: a sample of it for each of `picked`.
void pickChannel(std::span<const float> interleaved, std::size_t channels, std::size_t channel,
                 std::span<float> picked);

// Takes the channel out of each period, on the audio thread: it allocates in its constructor alone.
class InputChannel {
   public:
    InputChannel(std::size_t channel, std::size_t channels, std::size_t period_samples)
        : channel_(channel), channels_(channels), picked_(period_samples) {}

    // Its samples until the next call; none of a period of any other length than the configured
    // one, which CardPeriods then counts as bad.
    std::span<const float> of(std::span<const float> interleaved);

   private:
    std::size_t channel_;
    std::size_t channels_;
    std::vector<float> picked_;
};

}  // namespace ultra::audio
