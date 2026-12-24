#pragma once

// The first DATA rung on a full or short call (docs/design/rate.md, The connect pick).
// The answerer uses the chirp of Connect or ShortConnect because spread's own carrier SNR
// saturates. Mapping the chirp's reading to each rung's carrier curve gives the odds for
// that rung. The controllers refine the choice once DATA arrives.

#include <optional>

#include "base/rung.hpp"
#include "rate/frame_sends.hpp"
#include "rate/ladder_rate.hpp"

namespace ultra::rate {

// The rung of most expected goodput (full_rate over the sends a frame takes, frame_sends.hpp) on
// the request's chirp channel SNR (rx's FrameEvidence::channel_snr_db at the spread control frame),
// over every rung with a carrier curve and a chirp shift on `band`; the most robust when none does
// better. nullopt without a reading (not a finite number). Session handles that fallback.
std::optional<RungCode> connectPick(Band band, double connect_chirp_snr_db,
                                    const LadderRate& full_rate);

// One member's decode odds at `rung` on the same reading: its carrier curve at the request's chirp
// channel SNR carried onto the rung's scale, the odds connectPick weighs. nullopt without a
// reading, or for a rung without a carrier curve or chirp shift. A payload that fits one burst is
// picked on these against the burst it needs (rate.md, The connect pick).
std::optional<double> connectOdds(Band band, double connect_chirp_snr_db, RungCode rung);

// The sends a frame takes at `rung` on the same reading, its failed copies joined: what
// connectPick divides the rung's rate by. nullopt as connectOdds'.
std::optional<FrameSends> connectSends(Band band, double connect_chirp_snr_db, RungCode rung);

}  // namespace ultra::rate
