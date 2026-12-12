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
    TruthSummary truth;  // every run's heard frames against their paths' truth
};

// `seeds[i]` is the seed of `runs[i]`; `bounds` judge the truth of every frame heard.
RowSummary summarize(std::span<const RunResult> runs, std::span<const std::uint64_t> seeds,
                     double timeout_s, const TruthBounds& bounds);

// The row meets the gate: at least `required` seeds passed, and the truth within its bounds.
bool meets(const RowSummary& row, std::uint64_t required);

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
