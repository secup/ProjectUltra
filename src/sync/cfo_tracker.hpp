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

// The largest prior error the chirpless cost study read bursts at (its 0 and 4 Hz arms, sync.md,
// Structure acquisition and the CFO tracker): its verdict holds only for a burst whose window
// opens with the tracker's bound within it, so no burst is sent chirpless past it.
inline constexpr double kChirplessPriorBoundHz = 4.0;

struct CfoPrior {
    double hz;        // the sender's signal arrives this far up
    double bound_hz;  // how far the truth may lie from it now
    bool certified;   // a CRC passed at (or near) it
};

// One accepted frame's CFO: the grid its decode was read at (its CRC passed there), what its own
// LTS measured (the grid its reader started from plus the residual it read), and that reading's
// sigma (NaN when the reading had none).
struct CfoReading {
    double read_hz;
    double measured_hz;
    double sigma_hz;
};

// What frames whose CRC passed certify together: the read grid nearest their measured mean, within
// its distance from that mean plus three of the mean's sigmas. None when no frame had a reading.
std::optional<CfoPrior> certifiedBy(std::span<const CfoReading> reads);

// How far the sender may lie from the grid `read_hz` an accepted frame was read at: within `own_hz`
// of it by the frame's own measurement (+inf: none), and within `prior_bound_hz` of the prior's
// centre `prior_hz`, which is that much further from a grid the read moved off the centre.
constexpr double boundAtGrid(double read_hz, double own_hz, double prior_hz,
                             double prior_bound_hz) {
    const double moved = read_hz > prior_hz ? read_hz - prior_hz : prior_hz - read_hz;
    return own_hz < prior_bound_hz + moved ? own_hz : prior_bound_hz + moved;
}

class CfoTracker {
   public:
    // A chirp of the peer at `at`: an uncertified prior at its reading, bounded by its phantom
    // bound. It replaces whatever the tracker held: a chirp is the sender's evidence that it
    // stood here now.
    void chirp(double cfo_hz, double phantom_bound_hz, SampleTime at);
    // A burst's frames whose CRC passed, read at `at`, certify: the value is the read grid nearest
    // what they measured (their sigma^-2 weighted mean), so it is always a grid a CRC passed at
    // and never walks on the readings' noise; the bound is that grid's distance from the mean
    // plus three of the mean's sigmas. A common offset (every frame read at a grid 3 Hz off) is a
    // bias no number of frames averages away: it stays in the bound (Codex on #360). Frames
    // without a reading add nothing; with none, the tracker holds.
    void accepted(std::span<const CfoReading> reads, SampleTime at);
    // The prior for a burst at `at`: none before any chirp. The bound grows with the drift
    // allowance since the last update.
    std::optional<CfoPrior> prior(SampleTime at) const;

   private:
    std::optional<CfoPrior> held_;
    SampleTime since_ = 0;
};

}  // namespace ultra::sync
