#pragma once

// When the station keyed its radio and let it go: the card's thread notes it, a frontend's reads it
// in its place among the station's events.

#include <cstddef>
#include <optional>

#include "audio/spsc_queue.hpp"
#include "base/sample_time.hpp"

namespace ultra::app {

struct KeyEdge {
    SampleTime at = 0;  // the start of the card's period, on the station's clock
    bool keyed = false;
};

class KeyEdges {
   public:
    // The card's thread, every period. An edge with no room, 256 behind, is noted once there is.
    void note(SampleTime at, bool keyed) {
        if (keyed != noted_ && edges_.tryPush({.at = at, .keyed = keyed})) noted_ = keyed;
    }
    // The card's thread: as last noted.
    bool keyed() const { return noted_; }

    // The frontend's: the oldest edge not yet taken, if it was no later than `latest`.
    std::optional<KeyEdge> take(SampleTime latest) {
        KeyEdge edge;
        if (!next_ && edges_.tryPop(edge)) next_ = edge;
        if (!next_ || next_->at > latest) return std::nullopt;
        const std::optional<KeyEdge> taken = next_;
        next_.reset();
        return taken;
    }

   private:
    static constexpr std::size_t kBehind = 256;
    audio::SpscQueue<KeyEdge> edges_{kBehind};
    bool noted_ = false;           // the card's thread's
    std::optional<KeyEdge> next_;  // the frontend's: popped, and later than it asked for
};

}  // namespace ultra::app
