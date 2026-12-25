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
#include "rate/ofdm_controller.hpp"
#include "rate/ofdm_reducer.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "wire/reply_timing.hpp"
#include "wire/station.hpp"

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

// Link lost (docs/design/link.md): 180 s, v1's bound, with nothing of the call from the peer.
inline constexpr SampleTime kLinkLostSamples = samplesFromMs(180'000);

// Every function below reads a rung on the call's band (session::DataSetup::band): an OFDM rung
// on phy::ofdmOf(band), a robust one on its band's modem after its band's chirp. The band must
// carry it (base's carries; engine.md, The 500 Hz call).

// Every robust frame a station on `band` may hear behind a chirp: the control frames, the short
// call's frames and a data frame on each robust rung the band carries.
std::vector<rx::RobustShape> stationShapes(Band band);

// A data block's bytes at `rung` (wire's sealed block, header and CRC included): rx::kDataInfoBits
// on every robust rung, rx::ofdmDataShape's code on an OFDM rung. A frame cut for one rung goes as
// it is at any rung with the same block.
std::size_t dataBlockBytes(Band band, RungCode rung);

// A burst of `members` data frames at `rung` as rendered, on the sender's clock: robust, one
// chirp, every member, peak control's tail (tx::robustBurstSamples of rx::robustDataShape); OFDM,
// tx::ofdmBurstLayout's total (the band filter's precursor, the anchor unless not `anchored`, the
// members, its tail). Unanchored, an OFDM burst is that much shorter (S7, link.md, The anchor);
// `chirp` is its chirp's length (an OFDM burst's anchor, a robust burst's head): the length the
// job rendered (tx::TxJob::chirp). Every window and reservation sizes the Full anchored burst, the
// longest.
SampleTime dataBurstSamples(Band band, RungCode rung, std::size_t members, bool anchored,
                            sync::ChirpLength chirp = sync::ChirpLength::Full);
inline SampleTime dataBurstSamples(Band band, RungCode rung, std::size_t members) {
    return dataBurstSamples(band, rung, members, true);
}

// A burst of `members` at `rung` from its chirp's first sample to its rendered end: what a
// receiver that heard the chirp keys the ACK from. A robust burst starts with its chirp; an OFDM
// burst's precursor (tx::OfdmBurstLayout::lead) comes before it. `chirp`: the length rx found
// (FrameEvidence::chirp_length). Without `members`, a full burst behind the Full chirp (a tail
// burst's descriptor announces fewer, link.md, The tail).
SampleTime chirpToEndSamples(Band band, RungCode rung, std::size_t members,
                             sync::ChirpLength chirp = sync::ChirpLength::Full);
SampleTime chirpToEndSamples(Band band, RungCode rung);

// The members a heard burst's decoded descriptor announced; none from any other head (a lost
// descriptor's burst is read and answered as a full one, link.md, The tail).
std::optional<std::size_t> announcedMembers(const rx::RxEvent& head);

// A heard burst's chirp-to-end in the receiver's samples: chirpToEndSamples at its `members`,
// converted once with the clock ratio rx measured at its chirp and rounded to the nearest sample
// (nominal was off 160 samples on a full burst at 200 ppm).
SampleTime heardChirpToEnd(Band band, RungCode rung, std::size_t members, double clock_ratio,
                           sync::ChirpLength chirp = sync::ChirpLength::Full);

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

// The fewest slots of a tail of `due` frames behind `chirp`, bounded by dataWindow (link.md, The
// tail). On wideband OFDM one last frame goes at least twice behind the Full chirp: alone it would
// end before the chirp's report can reach a full-call-only station, whose reads then miss the
// answer's deadline at the slowest supported costs. The Short chirp's report comes well inside the
// frame, which goes alone. At 500 Hz a member outlasts either report, so a tail takes as few slots
// as it has frames. A robust burst fills the window: it has no descriptor to announce the count.
std::size_t tailFloor(Band band, RungCode rung, std::size_t due, sync::ChirpLength chirp);
inline constexpr std::size_t kWideOfdmTailFloor = 5;
inline constexpr std::size_t kWideOfdmLastFrameFloor = 2;

// The most slots an OFDM burst of the call's announced stream takes, the same at both ends
// (link.md, The tail): dataWindow, or fewer where `payload_bytes` (DataSetup's) need fewer
// at the lowest OFDM rung, whose members carry the least, the tail's floor included. One number for
// every OFDM rung, so neither a rung change nor a retry needs more. No announced size, a saturated
// one, a robust rung or the 500 Hz band keeps dataWindow.
std::size_t streamWindow(Band band, RungCode rung, std::size_t payload_bytes);

// The answerer prices exactly the frame cuts, tail floor and air the caller will use.
link::SenderRungs senderRungs(Band band, RungCode first);

// A full burst at `rung`: dataBurstSamples at dataWindow.
SampleTime fullBurstSamples(Band band, RungCode rung);

// The receiver's expectation of a burst at a robust `rung`: its data shape and window.
rx::BurstExpectation burstExpectation(Band band, RungCode rung);
// The same at an OFDM `rung`, headed by a descriptor to `to` in `order`; the sender, its key, a
// reply window and a shorter window (streamWindow) are the caller's to add.
rx::OfdmBurstExpectation ofdmBurstExpectation(Band band, RungCode rung, sync::ChirpOrder order,
                                              wire::StationHash to,
                                              const rate::OfdmReducer* reducer);

// How many of `candidates` frames to render ahead in the remaining `air` samples of a burst,
// at `frame_render_bound` per frame. Budget the head first. Return zero and skip the head
// too if there is no room for a member before control needs to open the ACK window.
std::size_t framesRenderedAhead(SampleTime air, SampleTime frame_render_bound,
                                std::size_t candidates);

// Without proof of the sender's rung, answer only if `highest` and every possible lower
// rung share both an ACK shape and the same full burst duration from the chirp. Otherwise
// return nullptr and leave the burst unanswered (link.md, The reply must fit).
const tx::AckShape* unprovenAckShape(Band band, RungCode highest);

// A turn at `rung`: the burst, then the later of two waits that overlap: the ACK sender ready for
// the next burst (the data sender's deaf-after and the guard, the rendered ACK, its own deaf-after
// and the guard), and the data sender's decision (an ACK's sync may start anywhere in its window,
// so the decision waits for the latest one's end; rx's decision lag, a few ms, is left out).
// Deaf-afters as announced: `sender` the data sender's, `acker` the ACK sender's. The burst fills
// the rung's window.
SampleTime turnSamples(Band band, RungCode rung, SampleTime sender_deaf_after,
                       SampleTime acker_deaf_after);
// A turn whose ACK the sender missed, from its burst's end: the sender keeps the bound for an ACK
// it could not read, one started at the window's latest whose sender is deaf past its end
// (link::afterLatestAnswer, SenderTurns::missed), then sends the full burst again behind the Full
// anchor. What a lost first burst costs the call (session::CallSettings::first_burst_retry).
SampleTime missedTurnSamples(Band band, RungCode rung, SampleTime sender_deaf_after,
                             SampleTime acker_deaf_after);
// What a grant at `rung` reserves for its answer (link::grantSpan): the longest first burst and ACK
// at that rung or any slower one, which a retry may drop to.
link::GrantTiming grantTiming(Band band, RungCode rung, SampleTime granter_deaf_after,
                              SampleTime grantee_deaf_after);
// The stream bytes in one member at `rung`.
double frameBytes(Band band, RungCode rung);
// The stream bytes in a full window divided by the turn duration in seconds. Both rate
// controllers and the connect pick compare robust and OFDM rungs on this scale
// (rate.md, The crossing and the connect pick).
double fullRate(Band band, RungCode rung, SampleTime sender_deaf_after,
                SampleTime acker_deaf_after);

// The policy a station's OFDM rung commands run on (StationSettings::ofdm_rate). A change re-cuts
// only unacknowledged bytes, so it loses at most the one member in flight: its cost is one member's
// share of a full burst, about 1.5 s on every wideband rung and 8.7 s at 500 Hz (two members share
// a chirp there), the same up, down and after a failed climb. The horizon is 60 s, about three
// wideband turns. The choice is the largest predicted service with a cost/horizon hysteresis: about
// 3 % wideband, nearly free of the horizon, and 14 % at 500 Hz. No climb bound: a climb needs a
// positive mean surplus, as a drop does. A value is replaced by its own measurement only where
// calls depend on it (rate.md, Evidence required for S5).
rate::OfdmRatePolicy ofdmRatePolicy(Band band);

}  // namespace ultra::engine
