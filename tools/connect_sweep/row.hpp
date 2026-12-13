#pragma once

// One row of the sweep: one cell's runs over its seeds, judged by one predicate, and the strict
// reading of the command line (docs/design/tools.md, connect_sweep).

#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "base/sample_time.hpp"
#include "connect_sweep/run.hpp"

namespace ultra::sweep {

// When a station's card position `at` was on the air, in seconds from the start: a card whose
// clock runs `clock_ppm` fast plays position k at air sample k / (1 + clock_ppm * 1e-6).
double airSeconds(SampleTime at, double clock_ppm);

// The only success: both ends Connected at the end, each exactly once, by the timeout.
bool passed(const RunResult& run, double timeout_s);

struct RowSummary {
    int passed = 0;
    int runs = 0;
    std::vector<double> connect_s;  // the passed runs' connect times, sorted
    double attempts_mean = 0.0;     // A's key-downs over every run, passed or not
    int attempts_max = 0;
    std::vector<std::uint64_t> failed_seeds;
    // Seeds whose truth is short: an end without one reading per frame it found, or a passed run
    // in which an end heard nothing (a call connects only on frames both ends heard).
    std::vector<std::uint64_t> uncovered_seeds;
    bool every_seed = false;  // one run per seed, at least one
    TruthSummary truth;       // every run's heard frames against their paths' truth
};

// Every frame each end found has its reading, and a passed run's ends each heard one.
bool covered(const RunResult& run, double timeout_s);

// `seeds[i]` is the seed of `runs[i]`; `bounds` judge the truth of every frame heard.
RowSummary summarize(std::span<const RunResult> runs, std::span<const std::uint64_t> seeds,
                     double timeout_s, const TruthBounds& bounds);

// What a row must show. A smoke check proves the call connects and its readings exist, are valid
// and within their bounds. The sign-off also claims the SNR reading: on fading that takes 20
// frames (kMinFadingFrames), which one seed's call (2-6 frames) never gives, so the claim is the
// command's, never every row's.
struct Gate {
    std::uint64_t required = 0;  // seeds that must pass
    bool snr_judged = false;     // the row's SNR must have been judged
};

// The row meets the gate: at least `gate.required` seeds passed; every seed ran with its truth
// covered; the truth valid and within its bounds; its SNR judged when the gate claims it.
bool meets(const RowSummary& row, const Gate& gate);

using Options = std::map<std::string, std::string>;

// `--key value` pairs, each key one the tool knows, at most once; none if anything else.
std::optional<Options> parseOptions(std::span<const std::string> args);
// The whole text as a finite number, or an unsigned integer; none otherwise.
std::optional<double> parseNumber(const std::string& text);
std::optional<std::uint64_t> parseCount(const std::string& text);
// A comma list of numbers, at least one; none if any item does not parse.
std::optional<std::vector<double>> parseNumbers(const std::string& list);

// The checks of the row logic and the parsing; failures to stderr. Returns how many failed.
int selfTest();

}  // namespace ultra::sweep
