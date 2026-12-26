#pragma once

// The holder of an idle turn may start anything at any moment, but the station that said Empty can
// be keying its Disconnect then (docs/design/link.md, Hanging up). So the holder keeps off a frame
// it is receiving, and off the next one of the same key-down until its chirp would show.

#include <optional>

#include "base/band.hpp"
#include "base/sample_time.hpp"

namespace ultra::engine {

// How long after the Empty of its `idle_turns`th turn without content the holder grants again.
SampleTime pollAfter(Band band, int idle_turns);

class IdleListening {
   public:
    // Asked in each control step in which the holder might start something: whether to wait.
    // `chirp`: how long a frame is on the air before it shows. `longest`: that station's one
    // key-down, past which nothing holds the turn, false chirps included.
    bool waits(bool receiving, SampleTime now, SampleTime chirp, SampleTime longest) {
        if (receiving) {
            if (!since_) since_ = now;
            last_ = now;
        }
        if (!since_) return false;
        if (now <= last_ + chirp) return now < *since_ + longest;
        since_.reset();
        return false;
    }

   private:
    std::optional<SampleTime> since_;
    SampleTime last_ = 0;
};

}  // namespace ultra::engine
