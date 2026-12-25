#pragma once

// What the station heard and what it sent, for a frontend to show: a copy of the card's audio in a
// queue the card's thread fills and never waits on. A frontend that falls behind misses audio; the
// station does not.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "audio/spsc_queue.hpp"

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
    // `longest`: the most samples a period has.
    HeardTap(HeardQueue& queue, std::size_t longest) : queue_(queue), hears_(longest) {}

    // Before the station's own period(): whether the radio could hear when it gave the card each of
    // the period's samples, `hears(i)`.
    template <typename Hears>
    void listen(std::size_t samples, const Hears& hears) {
        for (std::size_t i = 0; i < samples; ++i)
            hears_.at(i) = hears(i) ? 1 : 0;
    }

    // After it: what the card delivered and, as long, what it was given. A block is all of one
    // sound.
    void period(std::span<const float> heard, std::span<const float> played) {
        std::size_t next = 0;
        while (next < heard.size()) {
            HeardBlock block;
            const std::size_t most = std::min(heard.size() - next, block.samples.size());
            const std::span<const float> own = played.subspan(next, most);
            std::span<const float> shown = own;
            if (std::ranges::any_of(own, [](float sample) { return sample != 0.0F; })) {
                block.sound = Sound::Sent;
            } else {
                const auto from = std::span(hears_).subspan(next, most);
                const auto turn = std::ranges::find_if(
                    from, [&from](std::uint8_t hears) { return hears != from.front(); });
                block.sound = from.front() != 0 ? Sound::Received : Sound::NotHeard;
                shown = heard.subspan(next, static_cast<std::size_t>(turn - from.begin()));
            }
            block.count = shown.size();
            std::ranges::copy(shown, block.samples.begin());
            block.after = after_;
            next += block.count;
            if (queue_.pushSome(std::span(&block, 1)) != 0)
                after_ = After::TheLastBlock;
            else if (after_ != After::NewInput)  // which the next one still tells
                after_ = After::Loss;
        }
    }

   private:
    HeardQueue& queue_;
    std::vector<std::uint8_t> hears_;  // the period's samples, 1 each the radio could hear
    After after_ = After::NewInput;
};

}  // namespace ultra::app
