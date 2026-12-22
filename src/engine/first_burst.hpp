#pragma once

// A call opened by its caller's DATA (session.md, A first burst): what it is worth to each end, and
// how its header opens.

#include <cstddef>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "rate/first_burst.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

// The rung a first burst of `bytes` of stream takes, at most `cap` (session.md, A first burst):
// the slowest of those that need the fewest members, so `cap` where one burst cannot hold them.
RungCode firstBurstRung(Band band, RungCode cap, std::size_t bytes);
// What a first burst is worth (rate::firstBurstCap), from the caller's and the callee's
// deaf-afters: frames 3 and 4 with their turns saved, a member, and what one unanswered costs
// (missedTurnSamples at the slowest OFDM rung: every rung's members last the same).
rate::FirstBurstTimes firstBurstTimes(Band band, SampleTime caller_deaf_after,
                                      SampleTime callee_deaf_after);

// Opens a CallBurst to `called` at a rung up to `cap`: a call request, sealed as a Connect is,
// whose claimed sender and seq give its members' key.
rx::FirstContact firstBurstOpener(Band band, RungCode cap, const wire::CalledStation& called);

}  // namespace ultra::engine
