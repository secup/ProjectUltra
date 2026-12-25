#pragma once

// What the station heard and what it sent, for a frontend to show: a copy of the card's audio in a
// queue the card's thread fills and never waits on. A frontend that falls behind misses audio; the
// station does not.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "audio/spsc_queue.hpp"
#include "base/sample_time.hpp"

namespace ultra::app {

// What a block's audio comes after.
enum class After : std::uint8_t {
    TheLastBlock,
    Loss,      // audio between it and the last block is missing
    NewInput,  // the card was opened since: maybe another one, at another level
};

// Whose a block's audio is.
enum class Sound : std::uint8_t {
    Received,
    Sent,      // the station's own, as it gave it to the card
    NotHeard,  // the card's, while the radio transmitted or did not hear yet: nobody's
};

struct HeardBlock {
    std::array<float, 480> samples{};  // full scale is 1
    std::size_t count = 0;             // of them, in use
    Sound sound = Sound::Received;
    After after = After::TheLastBlock;

    std::span<const float> audio() const { return std::span(samples).first(count); }
};

using HeardQueue = audio::SpscQueue<HeardBlock>;

// The card's thread's end of the queue, from the card's opening to its close.
class HeardTap {
   public:
    // `deaf_after`: how long after its own transmission's last sample the card may still carry what
    // the radio could not hear.
    HeardTap(HeardQueue& queue, SampleTime deaf_after) : queue_(queue), deaf_after_(deaf_after) {}

    // One of the card's periods: what it delivered and, as long, what it was given.
    void period(std::span<const float> heard, std::span<const float> played, bool transmitting) {
        if (transmitting) deaf_left_ = deaf_after_;
        while (!heard.empty()) {
            HeardBlock block;
            block.count = std::min(heard.size(), block.samples.size());
            const std::span<const float> own = played.first(block.count);
            if (transmitting || deaf_left_ > 0)
                block.sound = std::ranges::any_of(own, [](float sample) { return sample != 0.0F; })
                                  ? Sound::Sent
                                  : Sound::NotHeard;
            std::ranges::copy(block.sound == Sound::Sent ? own : heard.first(block.count),
                              block.samples.begin());
            block.after = after_;
            if (!transmitting) deaf_left_ -= static_cast<SampleTime>(block.count);
            heard = heard.subspan(block.count);
            played = played.subspan(block.count);
            if (queue_.pushSome(std::span(&block, 1)) != 0)
                after_ = After::TheLastBlock;
            else if (after_ != After::NewInput)  // which the next one still tells
                after_ = After::Loss;
        }
    }

   private:
    HeardQueue& queue_;
    SampleTime deaf_after_;
    SampleTime deaf_left_ = 0;
    After after_ = After::NewInput;
};

}  // namespace ultra::app
