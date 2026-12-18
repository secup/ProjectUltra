#pragma once

// The data rung a long call's answer names (docs/design/rate.md, The crossing and the connect
// pick). The Connect is the answerer's one reading of the channel before the first burst: its
// chirp's channel SNR (spread's own carrier SNR saturates with the channel's), carried onto each
// rung's scale and read on its carrier curve, gives every rung's odds. The pick is the
// controllers' rule, most expected goodput; one reading is one look, and the controllers climb and
// drop from there.

#include <optional>

#include "base/rung.hpp"
#include "rate/ladder_rate.hpp"

namespace ultra::rate {

// The rung of most expected goodput (full_rate times its odds) on the Connect's chirp channel SNR
// (rx's FrameEvidence::channel_snr_db at the spread control frame), over every rung with a carrier
// curve and a chirp shift; the most robust when none does better. nullopt without a reading (not a
// finite number): the call's configured rung then stands.
std::optional<RungCode> connectPick(double connect_chirp_snr_db, const LadderRate& full_rate);

// One member's decode odds at `rung` on the same reading: its carrier curve at the Connect's chirp
// channel SNR carried onto the rung's scale, the odds connectPick weighs. nullopt without a
// reading, or for a rung without a carrier curve or chirp shift. A payload that fits one burst is
// picked on these against the burst it needs (rate.md, The connect pick).
std::optional<double> connectOdds(double connect_chirp_snr_db, RungCode rung);

}  // namespace ultra::rate
