#pragma once

// What the station heard, for a frontend to show: a copy of the card's audio in a queue the card's
// thread fills and never waits on. A frontend that falls behind misses audio; the station does not.

#include <algorithm>
#include <array>
#include <cstddef>
#include <span>

#include "audio/spsc_queue.hpp"
#include "base/sample_time.hpp"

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
    // `deaf_after`: how long after its own transmission's last sample the card may still carry what
    // the radio could not hear.
    HeardTap(HeardQueue& queue, SampleTime deaf_after) : queue_(queue), deaf_after_(deaf_after) {}

    void period(std::span<const float> heard, bool transmitting) {
        if (transmitting) deaf_left_ = deaf_after_;
        while (!heard.empty()) {
            HeardBlock block;
            block.count = std::min(heard.size(), block.samples.size());
            std::ranges::copy(heard.first(block.count), block.samples.begin());
            block.deaf = transmitting || deaf_left_ > 0;
            block.gap = gap_;
            if (!transmitting) deaf_left_ -= static_cast<SampleTime>(block.count);
            heard = heard.subspan(block.count);
            gap_ = queue_.pushSome(std::span(&block, 1)) == 0;
        }
    }

   private:
    HeardQueue& queue_;
    SampleTime deaf_after_;
    SampleTime deaf_left_ = 0;
    bool gap_ = true;  // nothing goes before a station's first audio
};

}  // namespace ultra::app
