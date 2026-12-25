#pragma once

// What the station heard, for a frontend to show: a copy of the card's audio in a queue the card's
// thread fills and never waits on. A frontend that falls behind misses audio; the station does not.

#include <algorithm>
#include <array>
#include <cstddef>
#include <span>

#include "audio/spsc_queue.hpp"

namespace ultra::app {

struct HeardBlock {
    std::array<float, 480> samples{};  // full scale is 1
    std::size_t count = 0;             // of them, in use
    bool deaf = false;                 // this station transmitted, or its radio did not hear yet
    bool gap = false;                  // audio is missing between the block before and this one

    std::span<const float> audio() const { return std::span(samples).first(count); }
};

using HeardQueue = audio::SpscQueue<HeardBlock>;

// The card's thread's end of the queue.
class HeardTap {
   public:
    explicit HeardTap(HeardQueue& queue) : queue_(queue) {}

    // `hears(i)`: whether the radio could hear when it gave the card heard[i]. A block is all of
    // one kind.
    template <typename Hears>
    void period(std::span<const float> heard, const Hears& hears) {
        std::size_t next = 0;
        while (next < heard.size()) {
            HeardBlock block{.deaf = !hears(next), .gap = gap_};
            const std::size_t most = std::min(heard.size() - next, block.samples.size());
            while (block.count < most && hears(next) != block.deaf)
                block.samples.at(block.count++) = heard[next++];
            gap_ = queue_.pushSome(std::span(&block, 1)) == 0;
        }
    }

   private:
    HeardQueue& queue_;
    bool gap_ = true;  // nothing goes before a station's first audio
};

}  // namespace ultra::app
