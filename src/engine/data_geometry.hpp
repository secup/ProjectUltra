#pragma once

// One length function and one window rule for a call's data (docs/design/engine.md, The data
// path): SenderTurns, rx's burst expectations, RungCommander and rate all read a rung's burst from
// here, so a rung's ends and windows agree on both stations by construction.

#include <cstddef>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "link/turns.hpp"
#include "phy/ofdm.hpp"
#include "rx/robust_receiver.hpp"
#include "tx/ack_tx.hpp"

namespace ultra::engine {

// The longest burst a sender keys: 19 s (912,000 samples), v1's continuous key-down bound, kept
// as the PA duty limit until measured (docs/design/link.md, Window).
inline constexpr SampleTime kMaxBurstSamples = 912'000;

// The band a call's data runs on, and its OFDM geometry: wideband until the data path takes the
// call's band (engine.md, The 500 Hz call; StationSettings refuses any other until then).
inline constexpr Band kDataBand = Band::Wide;
inline constexpr const phy::OfdmGeometry& kDataOfdmGeometry = phy::ofdmOf(kDataBand);

// A data block's bytes at `rung` (wire's sealed block, header and CRC included): rx::kDataInfoBits
// on every robust rung, rx::ofdmDataShape's code on an OFDM rung. A frame cut for one rung goes as
// it is at any rung with the same block.
std::size_t dataBlockBytes(RungCode rung);

// A burst of `members` data frames at `rung` as rendered, on the sender's clock: robust, one
// chirp, every member, peak control's tail (tx::robustBurstSamples of rx::robustDataShape); OFDM,
// tx::ofdmBurstLayout's total (the band filter's precursor, the anchor, the members, its tail).
SampleTime dataBurstSamples(RungCode rung, std::size_t members);

// A full burst at `rung` from its chirp's first sample to its rendered end: what a receiver that
// heard the chirp keys the ACK from. A robust burst starts with its chirp; an OFDM burst's
// precursor (tx::OfdmBurstLayout::lead) comes before it.
SampleTime chirpToEndSamples(RungCode rung);

// link's window at `rung`: the largest W <= link::kMaxWindow whose burst stays within
// kMaxBurstSamples (at least 1).
std::size_t dataWindow(RungCode rung);

// A full burst at `rung`: dataBurstSamples at dataWindow.
SampleTime fullBurstSamples(RungCode rung);

// The receiver's expectation of a burst at a robust `rung`: its data shape and window.
rx::BurstExpectation burstExpectation(RungCode rung);

// How many of `candidates` frames to render ahead while a burst of `air` samples is on the air,
// at `frame_render_bound` per frame (StationSettings): the head first, then members, all done
// before the burst ends (its ACK window is asked for at its end, and the control step renders
// until the render worker exists). 0, no head either, when not even the head and one member fit.
std::size_t framesRenderedAhead(SampleTime air, SampleTime frame_render_bound,
                                std::size_t candidates);

// The ACK shape a burst with no proven rung is answered in: its sender is on `highest` (the
// commander's highest named rung) or a rung below. Only when every such rung shares one ACK shape
// and one chirp-to-end does the reply key from the sender's true end in the length it listens
// for; nullptr otherwise, and the burst goes unanswered (link.md, The reply must fit).
const tx::AckShape* unprovenAckShape(RungCode highest);

// A turn at `rung`: the burst, then the later of two waits that overlap (Codex on
// v2-engine-data): the ACK sender ready for the next burst (the data sender's deaf-after and the
// guard, the rendered ACK, its own deaf-after and the guard), and the data sender's decision (an
// ACK's sync may start anywhere in its window, so the decision waits for the latest one's end;
// rx's decision lag, a few ms, is left out). Deaf-afters as announced: `sender` the data sender's,
// `acker` the ACK sender's.
SampleTime turnSamples(RungCode rung, SampleTime sender_deaf_after, SampleTime acker_deaf_after);
// A rung's full rate, every rung's on one scale (rate.md, The crossing and the connect pick): the
// stream bytes a full burst carries (its window of frames, each its block's capacity) over one
// turn, in file bytes per second. Both rate controllers and the short call's pick read it, so a
// robust and an OFDM rung compare without a conversion.
double fullRate(RungCode rung, SampleTime sender_deaf_after, SampleTime acker_deaf_after);

}  // namespace ultra::engine
