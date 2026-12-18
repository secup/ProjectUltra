#pragma once

// The call's CFO across bursts (docs/design/sync.md, Structure acquisition and the CFO tracker):
// what a chirpless burst is searched and read at. A chirp sets an uncertified prior; frames whose
// CRC passed certify; a refused frame changes nothing; nothing resets the value to 0 Hz (SPEC,
// CFO tracking and CFO state). One per call and direction.

#include <optional>
#include <span>

#include "base/sample_time.hpp"

namespace ultra::sync {

// How fast a dial may drift, Hz/s: a 0.5 ppm TCXO's warm-up at 30 MHz (15 Hz over 600 s) with a
// margin of two. The rig's own logs measure it before alpha.
inline constexpr double kDialDriftHzPerS = 0.05;

struct CfoPrior {
    double hz;        // the sender's signal arrives this far up
    double bound_hz;  // how far the truth may lie from it now
    bool certified;   // a CRC passed at (or near) it
};

// One accepted frame's CFO: the CFO its decode was read at, and its LTS reading's sigma (NaN
// when the reading had none).
struct CfoReading {
    double read_hz;
    double sigma_hz;
};

class CfoTracker {
   public:
    // A chirp of the peer at `at`: an uncertified prior at its reading, bounded by its phantom
    // bound. It replaces whatever the tracker held: a chirp is the sender's evidence that it
    // stood here now.
    void chirp(double cfo_hz, double phantom_bound_hz, SampleTime at);
    // A burst's frames whose CRC passed, read at `at`: the value becomes their sigma^-2 weighted
    // mean and is certified. Frames without a sigma add nothing; with none, the tracker holds.
    void accepted(std::span<const CfoReading> reads, SampleTime at);
    // The prior for a burst at `at`: none before any chirp. The bound grows with the drift
    // allowance since the last update.
    std::optional<CfoPrior> prior(SampleTime at) const;

   private:
    std::optional<CfoPrior> held_;
    SampleTime since_ = 0;
};

}  // namespace ultra::sync
