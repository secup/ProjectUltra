#pragma once

// The final limit's machinery (envelope_limit.cpp, envelope_runs.cpp): shared by the whole-signal
// limit (limitEnvelope) and the join pass (limitJoins), not part of tx's interface.

#include <cstddef>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::tx::detail {

// The analytic signal of real audio at the sample rate (zero-padded; DC and the negative
// frequencies out).
std::vector<dsp::Complex> analyticAtRate(std::span<const float> audio);

// The envelope's peak between samples, read near the largest; with `skip` (as long as z), of the
// samples it leaves.
double localPeakOf(std::span<const dsp::Complex> z, const std::vector<bool>& skip = {});

// The band filter's analytic taps (2 K - 1 for K taps): a correction through them is its filtered
// form and that form's analytic signal at once.
std::vector<dsp::Complex> analyticTaps(std::span<const float> taps);

// d = the analytic taps on the sparse correction c (nonzero at `at`), in c's own time.
void correctionThrough(std::span<const dsp::Complex> htaps, std::span<const float> c,
                       std::span<const std::size_t> at, std::vector<dsp::Complex>& d);

std::vector<bool> referenceMask(std::size_t samples, std::span<const SampleSpan> references);

// One stretch the runs limit: its audio and that audio's analytic signal (the whole signal's, cut
// to the stretch: the transform is linear, so a stretch's own would differ only by its edges),
// its reference samples, and how many samples at each end take no correction. With every
// correction at least the taps' half from either end, the stretch holds all of its corrections'
// effect. `at_source`: the references are never corrected, and their excess over the level lowers
// the data's run level instead (the join pass: a join's excess in a member's LTS is the previous
// member's spill, so it is cut there).
struct RunInput {
    std::span<const float> original;
    std::span<const dsp::Complex> analytic;
    std::span<const dsp::Complex> htaps;
    const std::vector<bool>& reference;
    std::size_t fixed_before;
    std::size_t fixed_after;
    double level;
    bool at_source = false;
};

// The runs' outcome (its reference_cut_db unset: the caller's references' power sets it) and the
// kept run's energy cut from the references.
struct RunResult {
    LimitOutcome outcome;
    double reference_cut_energy;
};

// limitEnvelope's runs on one stretch; `audio` (as long as it) takes the kept run.
RunResult limitRuns(const RunInput& in, std::span<float> audio);

}  // namespace ultra::tx::detail
