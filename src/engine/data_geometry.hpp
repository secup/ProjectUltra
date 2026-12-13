#pragma once

// One length function and one window rule for a call's data (docs/design/engine.md, The data
// path): SenderTurns, rx's burst expectations, RungCommander and rate all read a rung's burst from
// here, so a rung's ends and windows agree on both stations by construction.

#include <cstddef>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "link/turns.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::engine {

// The longest burst a sender keys: 19 s (912,000 samples), v1's continuous key-down bound, kept
// as the PA duty limit until measured (docs/design/link.md, Window).
inline constexpr SampleTime kMaxBurstSamples = 912'000;

// The robust data rungs a call may run, slowest first: the catalog's non-OFDM entries.
std::vector<RungCode> robustDataRungs();

// A burst of `members` data frames at `rung` on the air, on the sender's clock: one chirp, every
// member, peak control's tail (tx::robustBurstSamples of rx::robustDataShape).
SampleTime dataBurstSamples(RungCode rung, std::size_t members);

// link's window at `rung`: the largest W <= link::kMaxWindow whose burst stays within
// kMaxBurstSamples (at least 1).
std::size_t dataWindow(RungCode rung);

// A full burst at `rung`: dataBurstSamples at dataWindow.
SampleTime fullBurstSamples(RungCode rung);

// The receiver's expectation of a burst at `rung`: its data shape and window.
rx::BurstExpectation burstExpectation(RungCode rung);

// rate's FullRate: a full burst's payload bits over one turn, in bits per second. A turn is the
// burst, then the later of two waits that overlap (Codex on v2-engine-data): the ACK sender ready
// for the next burst (the data sender's deaf-after and the guard, the rendered ACK, its own
// deaf-after and the guard), and the data sender's decision (an ACK's sync may start anywhere in
// its window, so the decision waits for the latest one's end; rx's decision lag, a few ms, is
// left out). Deaf-afters as announced: `sender` the data sender's, `acker` the ACK sender's.
SampleTime turnSamples(RungCode rung, SampleTime sender_deaf_after, SampleTime acker_deaf_after);
double fullRateBps(RungCode rung, SampleTime sender_deaf_after, SampleTime acker_deaf_after);

}  // namespace ultra::engine
