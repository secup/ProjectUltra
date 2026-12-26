#pragma once

// How long after a robust frame's last symbol its receiver has its event: stated once, for the
// receiver and for a station that must judge its settings before it has one (engine's answer
// envelope).

#include <span>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "phy/robust.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx {

// A lock error's bound in its spreads: a two-sided 0.27 % normal tail, the convention the drift
// model's significance and the residual CFO's take.
inline constexpr double kLockSigmas = 3.0;

// The analytic filter's delay, one decision step, and a sample for the fractional start.
SampleTime receiverDecisionLag();

// The widest spans rx gives a read of `burst`'s members on `band`: every one at its bound (the
// full chirp's, or either length's when it finds short ones), the clocks the steepest pair, the
// timing span grown over the whole burst.
phy::RobustFrameRead widestRead(Band band, const BurstExpectation& burst, bool finds_short);

// The longest a frame of any of `bursts` takes from its last symbol to its event, at any place in
// its burst: receiverDecisionLag and its own reader's tail, behind either chirp length. Stream
// samples only; the wait behind a control frame still being read, or for a longer shape once every
// one tried has been refused, is not in it.
SampleTime frameDecisionLag(Band band, std::span<const BurstExpectation> bursts);

// How long a frame is on the air, at most, before RobustReceiver::frameUnderWay tells of it.
SampleTime chirpShownAfter(Band band);

}  // namespace ultra::rx
