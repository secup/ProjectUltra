#pragma once

// One length function and one window rule for a call's data (docs/design/engine.md, The data
// path): SenderTurns, rx's burst expectations, RungCommander and rate all read a rung's burst from
// here, so a rung's ends and windows agree on both stations by construction.

#include <cstddef>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "link/turns.hpp"
#include "phy/ofdm.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "tx/ack_tx.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

// The longest burst a sender renders: 19 s (912,000 samples), v1's continuous key-down bound,
// kept until measured (docs/design/link.md, Window). The nominal rendered burst that sets the
// window, protocol geometry the same at both ends: not a bound on the PA's on-time, which a
// station's lead (a render wait's tone) lengthens and the duty meter reads against the operator's
// rating (engine.md, Duty).
inline constexpr SampleTime kMaxBurstSamples = 912'000;

// The longest wall span of one key-down a peer can take: its lead (a VOX attack, a render wait),
// which the answer envelope bounds (wire::kMaxAnswerLateness), then the longest burst. A timer that
// waits on the peer in wall time counts this, not kMaxBurstSamples.
inline constexpr SampleTime kMaxKeyDownSpanSamples = wire::kMaxAnswerLateness + kMaxBurstSamples;

// Every function below reads a rung on the call's band (session::DataSetup::band): an OFDM rung
// on phy::ofdmOf(band), a robust one after its band's chirp. The robust modems are wideband only
// so far: a robust rung is read on Band::Wide only (engine.md, The 500 Hz call).

// Whether a call on `band` carries data at `rung`: every rung wideband; at 500 Hz the OFDM rungs
// (the narrow robust family is not built).
bool bandCarries(Band band, RungCode rung);

// A data block's bytes at `rung` (wire's sealed block, header and CRC included): rx::kDataInfoBits
// on every robust rung, rx::ofdmDataShape's code on an OFDM rung. A frame cut for one rung goes as
// it is at any rung with the same block.
std::size_t dataBlockBytes(Band band, RungCode rung);

// A burst of `members` data frames at `rung` as rendered, on the sender's clock: robust, one
// chirp, every member, peak control's tail (tx::robustBurstSamples of rx::robustDataShape); OFDM,
// tx::ofdmBurstLayout's total (the band filter's precursor, the anchor unless not `anchored`, the
// members, its tail). Unanchored, an OFDM burst is that much shorter (S7, link.md, The anchor);
// every window and reservation sizes the anchored burst.
SampleTime dataBurstSamples(Band band, RungCode rung, std::size_t members, bool anchored);
inline SampleTime dataBurstSamples(Band band, RungCode rung, std::size_t members) {
    return dataBurstSamples(band, rung, members, true);
}

// A burst of `members` at `rung` from its chirp's first sample to its rendered end: what a
// receiver that heard the chirp keys the ACK from. A robust burst starts with its chirp; an OFDM
// burst's precursor (tx::OfdmBurstLayout::lead) comes before it. Without `members`, a full burst
// (a tail burst's descriptor announces fewer, link.md, The tail).
SampleTime chirpToEndSamples(Band band, RungCode rung, std::size_t members);
SampleTime chirpToEndSamples(Band band, RungCode rung);

// The members a heard burst's decoded descriptor announced; none from any other head (a lost
// descriptor's burst is read and answered as a full one, link.md, The tail).
std::optional<std::size_t> announcedMembers(const rx::RxEvent& head);

// A heard burst's chirp-to-end in the receiver's samples: chirpToEndSamples at its `members`,
// converted once with the clock ratio rx measured at its chirp and rounded to the nearest sample
// (Codex on f81feaf5: nominal was off 160 samples on a full burst at 200 ppm).
SampleTime heardChirpToEnd(Band band, RungCode rung, std::size_t members, double clock_ratio);

// Where a heard burst's anchor starts, or would have: rx's evidence.start is its chirp's first
// sample, or for a burst found by its structure (no anchor) its descriptor's. Less the anchor it
// went without, at the burst's clock ratio, the anchored burst's length gives its end (link.md,
// The anchor).
SampleTime anchorStart(const rx::FrameEvidence& evidence, Band band);

// Where the next burst's descriptor may start if it comes without its anchor: the reply window of
// the ACK this station sent, ending at `ack_end` (link::replyWindow, at this station's
// `deaf_after`), past the band filter's lead, in stream samples (`input_latency` after the air).
rx::ReplyWindow chirplessWindow(Band band, SampleTime ack_end, SampleTime deaf_after,
                                SampleTime input_latency);

// link's window at `rung`: the largest W <= link::kMaxWindow whose burst stays within
// kMaxBurstSamples, the same at both ends (it reads no station's keying). A rung the band carries
// fits one member, so the window is at least 1.
std::size_t dataWindow(Band band, RungCode rung);

// A call's window at `rung`: dataWindow, an OFDM rung's capped at `ofdm_cap` when a measurement
// sets one (session::DataSetup::ofdm_window_cap; both stations of the call set the same).
std::size_t callWindow(Band band, RungCode rung, std::optional<std::size_t> ofdm_cap);

// The fewest slots a tail burst at `rung` may carry, in a call whose window there is `window`
// (link::TailCosts::floor; link.md, The tail): 5 on the wideband OFDM rungs, whose receiver's
// last verdict meets its answer's deadline from five members (rx.md: four slots missed it by
// 6,311 samples, five left 54,745); the window elsewhere, so no other burst shortens (a robust
// burst has no descriptor to announce its count; the 500 Hz geometry's floor is not yet
// measured). Never above the window.
std::size_t tailFloor(Band band, RungCode rung, std::size_t window);
inline constexpr std::size_t kWideOfdmTailFloor = 5;

// The answerer prices exactly the frame cuts, tail floor and air the caller will use.
link::SenderRungs senderRungs(Band band, RungCode first, std::optional<std::size_t> ofdm_cap);

// A full burst at `rung`: dataBurstSamples at dataWindow.
SampleTime fullBurstSamples(Band band, RungCode rung);

// The receiver's expectation of a burst at a robust `rung`: its data shape and window.
rx::BurstExpectation burstExpectation(Band band, RungCode rung);

// How many of `candidates` frames to render ahead while a burst of `air` samples is on the air,
// at `frame_render_bound` per frame (StationSettings): the head first, then members, all done
// before the burst ends (its ACK window is asked for at its end, and the control step renders
// until the render worker exists). 0, no head either, when not even the head and one member fit.
std::size_t framesRenderedAhead(SampleTime air, SampleTime frame_render_bound,
                                std::size_t candidates);

// The ACK shape a burst with no proven rung is answered in: its sender is on `highest` (the
// commander's highest named rung) or a rung below. Only when every such rung shares one ACK shape
// and one chirp-to-end (of a full burst in the call's window, callWindow at `ofdm_cap`) does the
// reply key from the sender's true end in the length it listens for; nullptr otherwise, and the
// burst goes unanswered (link.md, The reply must fit).
const tx::AckShape* unprovenAckShape(Band band, RungCode highest,
                                     std::optional<std::size_t> ofdm_cap = std::nullopt);

// A turn at `rung`: the burst, then the later of two waits that overlap (Codex on
// v2-engine-data): the ACK sender ready for the next burst (the data sender's deaf-after and the
// guard, the rendered ACK, its own deaf-after and the guard), and the data sender's decision (an
// ACK's sync may start anywhere in its window, so the decision waits for the latest one's end;
// rx's decision lag, a few ms, is left out). Deaf-afters as announced: `sender` the data sender's,
// `acker` the ACK sender's. The burst is the call's window's (callWindow at `ofdm_cap`).
SampleTime turnSamples(Band band, RungCode rung, SampleTime sender_deaf_after,
                       SampleTime acker_deaf_after,
                       std::optional<std::size_t> ofdm_cap = std::nullopt);
// A rung's full rate, every rung's on one scale (rate.md, The crossing and the connect pick): the
// stream bytes a full burst carries (the call's window of frames, callWindow at `ofdm_cap`, each
// its block's capacity) over one turn, in file bytes per second. Both rate controllers and the
// short call's pick read it, so a robust and an OFDM rung compare without a conversion.
double fullRate(Band band, RungCode rung, SampleTime sender_deaf_after, SampleTime acker_deaf_after,
                std::optional<std::size_t> ofdm_cap = std::nullopt);

}  // namespace ultra::engine
