#pragma once

// A call opened by its caller's DATA (session.md, A first burst): what it is worth to each end, and
// how its header opens.

#include <cstddef>
#include <optional>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "link/turns.hpp"
#include "rate/first_burst.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "session/call_settings.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

// The rung a first burst of `bytes` of stream takes, at most `cap` (session.md, A first burst):
// the slowest of those that need the fewest members, so `cap` where one burst cannot hold them.
RungCode firstBurstRung(Band band, RungCode cap, std::size_t bytes);
// What a first burst is worth (rate::firstBurstCap), from the caller's and the callee's
// deaf-afters: frames 3 and 4 with their turns saved, a member, and what one unanswered costs: the
// wait for its answer and its resend of `members` behind the Full chirp (at the slowest OFDM rung:
// every rung's members last the same). The callee, who names the cap before it knows the length,
// prices a lone frame's.
rate::FirstBurstTimes firstBurstTimes(Band band, SampleTime caller_deaf_after,
                                      SampleTime callee_deaf_after,
                                      std::size_t members = kWideOfdmLastFrameFloor);
// The caller's choice under the offer: firstBurstRung's, or none. A lone frame's price is the
// cap's own. A longer burst costs more unanswered, so the caller checks it at its own length and
// its own reading, which can only lower the rung or decline.
std::optional<RungCode> chosenFirstBurst(Band band, const session::FirstBurstOffer& offer,
                                         SampleTime caller_deaf_after);

// Whether the Connect that replaces a first burst sent at `rung` is read before the callee's late
// answer to it is due, `late_by` after an answer timed from the burst's own end. Both stations may
// be as late as the protocol allows: the caller in keying the Connect, the callee in reading it.
bool connectBeatsLateAnswer(Band band, RungCode rung, const link::PeerTiming& timing,
                            SampleTime late_by);

// Opens a CallBurst to `called` at a rung up to `cap`: a call request, sealed as a Connect is,
// whose claimed sender and seq give its members' key.
rx::FirstContact firstBurstOpener(Band band, RungCode cap, const wire::CalledStation& called);

}  // namespace ultra::engine
