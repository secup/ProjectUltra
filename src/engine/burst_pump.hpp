#pragma once

// A streamed OFDM burst on its way to the card (docs/design/engine.md, Streaming a burst): the
// control step renders the burst's frames one at a time into a tx::BurstStream and hands each
// core it releases to the key-down's audio. Before each render it checks the deadline: if the
// card could reach the end of the released audio before that render and a margin are done, it
// appends the stream's armed stop and closes the audio instead. The stop is precomputed, so
// appending it costs nothing. If the callback still runs out, its report ends this pump.
// Until Playout takes the key-down (commit), a head that misses its deadline is reported
// (missedStart) so its owner can move the start (replan).

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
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

// The part of a fully rendered burst left for speculative frames, in card samples.
struct AheadTime {
    SampleTime from;
    SampleTime until;
    SampleTime frame_bound;
};

class BurstPump {
   public:
    // Playout owns `audio` after submission. Return it to the pump via retire() before the
    // report releases the buffer if the pump is still active. `card`, under Threads, is
    // the station's card position (its period's start); null Inline, where the pump models its
    // render time at timing.frame_cost a frame.
    // `stopping`, under Threads, ends a harness's stalled render when the station stops (the card
    // may have stopped with it).
    BurstPump(tx::OfdmJobFeed feed, audio::KeyDownAudio* audio, PumpTiming timing,
              const std::atomic<SampleTime>* card, const std::atomic<bool>* stopping = nullptr);

    // One control step at card position `now` (Threads: at least the card's next period start):
    // renders and releases until the burst is out, stopped, or the step's period is spent (the
    // card, or Inline the modelled render clock, at now + period); the next step goes on from
    // there. The first step renders the head whatever its period, so the key-down goes to Playout
    // with its first cores out and no deadline is left at frame 0 once it is there.
    void pump(SampleTime now);
    // Before commit: the position the head's deadline was missed at, the render not begun. The
    // owner replans the start from it, or commits and pumps again to stop at the lead-in.
    std::optional<SampleTime> missedStart() const { return missed_; }
    // A new start for a burst whose head missed its deadline: the key-down's audio rebuilt for it
    // (its lead-in published) and its timing; nothing rendered yet.
    void replan(audio::KeyDownAudio* audio, SampleTime audio_start);
    // The key-down is Playout's from here: a missed deadline stops the burst.
    void commit() { committed_ = true; }
    // A report for another key-down has no effect. A matching report ends all further appends.
    void retire(const audio::KeyDownReport& report, SampleTime now);
    // No speculation before the last core, after an early stop, or once Playout has finished.
    std::optional<AheadTime> aheadTime(SampleTime now) const;
    bool done() const { return done_; }
    const tx::OfdmJobFeed& feed() const { return feed_; }
    bool stopped() const { return stopped_; }
    // The longest one frame's render took in this burst, in samples: measured on the card's
    // clock under Threads (to within a period, rounded up), timing.frame_cost Inline. 0 before
    // the first. A stop counts what the frame it stopped at had cost so far: the time since the
    // previous render ended (since the decision at the head), a late control thread's included.
    SampleTime slowestRender() const { return slowest_; }

   private:
    // The card position now: the modelled render clock Inline; the card's (a period on, the
    // furthest it can be in its period) under Threads.
    SampleTime position() const;
    enum class Action : std::uint8_t { Render, Yield, Missed, Stop };
    Action nextAction() const;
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
    SampleTime last_end_ = 0;  // position() when the last render ended, or at the decision
    std::optional<SampleTime> missed_;
    std::size_t rendered_ = 0;
    bool committed_ = false;
    bool done_ = false;
    bool stopped_ = false;
};

// The earliest card position a streamed burst's frames may start at so that, rendering a frame
// per `frame_bound` from `decision`, every core is released `margin` before the card reaches it:
// core c needs the frames through its end plus `lookahead` (BurstStream::lookahead), or all of
// them. `frame_ends`: where each frame ends in the burst (OfdmJobFeed::frameEnds).
SampleTime streamedFramesReady(SampleTime decision, std::span<const std::size_t> frame_ends,
                               std::size_t lookahead, SampleTime frame_bound, SampleTime margin);

// What a streamed burst's render may take: a frame's bound, the margin above, and the longest its
// frames' start may wait from the decision (renderAllowance).
struct RenderRoom {
    SampleTime frame_bound = 0;
    SampleTime margin = 0;
    SampleTime allowance = 0;
};
// Whether an OFDM burst of `members` behind `anchor` can start within `room`, no frame rendered
// ahead. The Short anchor plays 0.82 s less while the first members render, so a station whose
// render the Full one covers may not fit it.
bool rendersInTime(const phy::OfdmShape& member, std::size_t members, sync::ChirpLength anchor,
                   const RenderRoom& room);

}  // namespace ultra::engine
