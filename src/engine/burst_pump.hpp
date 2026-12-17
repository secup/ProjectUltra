#pragma once

// A streamed OFDM burst on its way to the card (docs/design/engine.md, Streaming a burst): the
// control step renders the burst's frames one at a time into a tx::BurstStream and hands each
// core it releases to the key-down's audio. Before each render it checks the deadline: if the
// card could reach the end of the released audio before that render and a margin are done, it
// appends the stream's armed stop and closes the audio instead. The stop is precomputed, so
// appending it costs nothing: the card never finds a sample missing.

#include <atomic>
#include <cstddef>
#include <optional>
#include <span>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "tx/burst_stream.hpp"
#include "tx/tx_job.hpp"

namespace ultra::engine {

// The card position the key-down's first sample plays at (at the earliest), its lead-in, the
// render bound of one frame the burst was scheduled at (what each render must leave room for), the
// modelled cost of one (Inline's render clock) and its one stalled frame if any, the margin the
// released audio must outlast each render by (a control step and a period), and the card's period.
// One frame of the burst whose render takes `cost` (RenderStall): modelled Inline, held on the
// card's clock under Threads.
struct FrameStall {
    std::size_t frame;
    SampleTime cost;
};

struct PumpTiming {
    SampleTime audio_start;
    std::size_t lead_in;
    SampleTime frame_bound;
    SampleTime frame_cost;
    std::optional<FrameStall> stall;
    SampleTime margin;
    SampleTime period;
};

class BurstPump {
   public:
    // `audio` (the key-down's, its lead-in already published) outlives the pump: Playout owns it
    // until its report comes back, which is after the pump closed it. `card`, under Threads, is
    // the station's card position (its period's start); null Inline, where the pump models its
    // render time at timing.frame_cost a frame.
    // `stopping`, under Threads, ends a harness's stalled render when the station stops (the card
    // may have stopped with it).
    BurstPump(tx::OfdmJobFeed feed, audio::KeyDownAudio* audio, PumpTiming timing,
              const std::atomic<SampleTime>* card, const std::atomic<bool>* stopping = nullptr);

    // One control step at card position `now` (Threads: at least the card's next period start):
    // renders and releases until the burst is out, stopped, or the step's period is spent (the
    // card, or Inline the modelled render clock, at now + period); the next step goes on from
    // there. The first step's return hands the key-down to Playout with its first cores out.
    void pump(SampleTime now);
    bool done() const { return done_; }
    bool stopped() const { return stopped_; }
    // The longest one frame's render took in this burst, in samples: measured on the card's
    // clock under Threads (to within a period, rounded up), timing.frame_cost Inline. 0 before
    // the first.
    SampleTime slowestRender() const { return slowest_; }

   private:
    // The card position now: the modelled render clock Inline; the card's (a period on, the
    // furthest it can be in its period) under Threads.
    SampleTime position() const;
    void renderNext();
    void end(bool stopped);

    tx::OfdmJobFeed feed_;
    tx::BurstStream stream_;
    audio::KeyDownAudio* audio_;
    PumpTiming timing_;
    const std::atomic<SampleTime>* card_;
    const std::atomic<bool>* stopping_;
    SampleTime modelled_ = 0;
    SampleTime step_end_ = 0;  // this step's time runs out here, on position()'s clock
    SampleTime slowest_ = 0;
    std::size_t rendered_ = 0;
    bool done_ = false;
    bool stopped_ = false;
};

// The earliest card position a streamed burst's frames may start at so that, rendering a frame
// per `frame_bound` from `decision`, every core is released `margin` before the card reaches it:
// core c needs the frames through its end plus `lookahead` (BurstStream::lookahead), or all of
// them. `frame_ends`: where each frame ends in the burst (OfdmJobFeed::frameEnds).
SampleTime streamedFramesReady(SampleTime decision, std::span<const std::size_t> frame_ends,
                               std::size_t lookahead, SampleTime frame_bound, SampleTime margin);

}  // namespace ultra::engine
