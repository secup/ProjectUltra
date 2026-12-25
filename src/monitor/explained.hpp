#pragma once

// The air that needs no further explanation (docs/design/monitor.md, What is not a transmission):
// the frames and bursts read, and the tone ACK behind each burst. A tone ACK or a payload looks
// like a weak chirp to the detector often enough to fill a list.

#include <vector>

#include "base/sample_time.hpp"
#include "rx/rx_event.hpp"

namespace ultra::monitor {

struct AirSpan {
    SampleTime start;
    SampleTime end;
};

// The chirp a frame was looked for behind.
AirSpan chirpOf(const rx::FrameEvidence& evidence);

class Explained {
   public:
    void add(const AirSpan& read) { spans_.push_back({.span = read, .answer = false}); }
    // Where a burst's ACK lies: one that is not read is on the air all the same.
    void expectAnswer(const AirSpan& slot) { spans_.push_back({.span = slot, .answer = true}); }
    // The ACK was read there, and the rest of its slot is anyone's.
    void addAnswer(const AirSpan& ack);
    // Whether what the detector took for `chirp`, no frame behind it, belongs to one of them: it
    // starts in it, or half of it lies there. That half is a whole sweep, and without one there
    // is no detection.
    bool covers(const AirSpan& chirp) const;
    // Nothing that starts before it is told any more.
    void forget(SampleTime before);

   private:
    struct Entry {
        AirSpan span;
        bool answer;  // expected, not read
    };
    std::vector<Entry> spans_;
};

}  // namespace ultra::monitor
