#pragma once

#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "base/band.hpp"
#include "sweep_common/options.hpp"
#include "transfer_sweep/run.hpp"

namespace ultra::sweep {

// The calls' band: the stations' default, the only one validStationSettings accepts until a 500 Hz
// call is built (engine.md). Every geometry the sweep reads is this band's.
inline constexpr Band kCallBand = Band::Wide;

// Five calls minimum per SPEC cell. Keep the reserved block in rate.md
// untouched even if a requested range would span it or wrap around.
constexpr bool validCallSeeds(std::uint64_t first, std::uint64_t count) {
    if (count < 5 || count - 1 > std::numeric_limits<std::uint64_t>::max() - first) return false;
    return first > 55400 || first + (count - 1) < 54201;
}

// Why a command line is refused, for the operator (exit 2).
struct Refusal {
    std::string reason;
};

struct Plan {
    TransferCell cell;                // what every cell shares; each adds its own (cells.hpp)
    std::vector<TransferCell> cells;  // the grid, in the order of its rows and files
    std::string fading_name = "awgn";
    std::uint64_t seeds = 5;
    std::uint64_t first_seed = 1;
    std::uint64_t jobs = 1;
    std::uint64_t required = 0;
    std::string arm;
    std::filesystem::path output;
    bool timeline = false;  // --timeline 1: each call's records too, <row>-<seed>.csv
    bool readings = false;  // --readings 1: what every OFDM member read, readings.csv
    std::string label;      // the study's cell name (--cell), written to --outcomes
    std::string outcomes;   // the study's outcome file (study.hpp), none if empty
};

// With --arm, evaluate whole wideband calls: hold runs no receiver commands (the first rung, and
// the sender's own recovery), commands runs the receiver's controller on the provisional
// policy (provisionalOfdmPolicy). Without --arm, every whole-call option is refused.
std::optional<Refusal> configureCalls(Plan& plan, const Options& options);

// S5a's policy before any campaign has measured one (rate.md, Evidence required for S5: the
// A/B before the calibration). A change re-cuts only unacknowledged
// bytes, so it loses at most the one member in flight: C is one member's airtime (53 symbols on
// every wideband rung, about 1.5 s), the
// same up, down and after a failed climb. H is 60 s, about three 21 s turns; with C that small the
// choice is the largest predicted service with a C/H (about 3 %) hysteresis, nearly free of H.
// No climb bound: a climb needs a positive mean surplus, as a drop does. Each is replaced by its
// measurement only where the A/B shows the outcome depends on it.
rate::OfdmRatePolicy provisionalOfdmPolicy();
int measureCalls(const Plan& plan);

}  // namespace ultra::sweep
