#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <optional>

#include "tx/envelope_detail.hpp"

// The final limit's runs (envelope_detail.hpp): limitEnvelope's on the whole signal, limitJoins' on
// each join's stretch.

namespace ultra::tx::detail {

std::vector<bool> referenceMask(std::size_t samples, std::span<const SampleSpan> references) {
    std::vector<bool> reference(samples, false);
    for (const SampleSpan& span : references) {
        assert(span.start + span.length <= samples);
        std::fill_n(reference.begin() + static_cast<std::ptrdiff_t>(span.start), span.length, true);
    }
    return reference;
}

namespace {

// A run's levels: the limit's own, the data's run level and the references', with the references'
// previous level and the PEP ratio it gave (0 before the second run).
struct RunLevels {
    double level;
    double data;
    double reference;
    double last_reference = 0.0;
    double last_reference_ratio = 0.0;
    bool at_source = false;
};

// The references' next run level, after a run left their PEP `ratio` times the level. Their cut
// covers a few samples at a time (the junction's, inside the filter's main lobe of ~2 fs / B
// samples), so the ratio step, which suits the data's wide cut, lowers that peak only by a
// fraction of the step: the ratio falls monotonically with the level, and the secant through the
// last two runs solves for the level that gives 1. Never less than the ratio step, never under 0.
void nextReferenceLevel(RunLevels& levels, double ratio) {
    const double step = levels.reference / ratio;
    double next = step;
    const double moved = levels.last_reference - levels.reference;
    const double fell = levels.last_reference_ratio - ratio;
    if (moved > 0.0 && fell > 0.0)
        next = std::min(step, levels.reference - (ratio - 1.0) * moved / fell);
    levels.last_reference = levels.reference;
    levels.last_reference_ratio = ratio;
    levels.reference = std::max(0.0, next);
}

// What the limiter may do to a sample: a data sample, a reference sample under the level (never
// corrected), one found over it (cut to the references' run level), or one at a stretch's end
// (never corrected: its correction's effect would reach past the stretch).
enum class Sample : std::uint8_t { Data, Reference, ReferenceOver, Fixed };

// The reference samples over the level: their own envelope, or (from a run's output) their
// envelope plus the spill of the corrections around them. Once over, a sample stays cut. True
// when it marked one.
bool markOver(std::span<const dsp::Complex> z, double level, std::vector<Sample>& kind) {
    bool marked = false;
    for (std::size_t n = 0; n < z.size(); ++n) {
        if (kind[n] == Sample::Reference && std::abs(z[n]) > level) {
            kind[n] = Sample::ReferenceOver;
            marked = true;
        }
    }
    return marked;
}

// Each sample's kind, the references over the level in `analytic` marked, the stretch's ends fixed
// (and every reference, cut at the source).
std::vector<Sample> sampleKinds(const RunInput& in) {
    std::vector<Sample> kind(in.reference.size());
    std::transform(in.reference.begin(), in.reference.end(), kind.begin(),
                   [](bool r) { return r ? Sample::Reference : Sample::Data; });
    (void)markOver(in.analytic, in.level, kind);
    if (in.at_source)
        std::replace_if(
            kind.begin(), kind.end(),
            [](Sample k) { return k == Sample::Reference || k == Sample::ReferenceOver; },
            Sample::Fixed);
    std::fill_n(kind.begin(), in.fixed_before, Sample::Fixed);
    std::fill_n(kind.end() - static_cast<std::ptrdiff_t>(in.fixed_after), in.fixed_after,
                Sample::Fixed);
    return kind;
}

// The run's sparse correction: every data sample over the data's run level, and every reference
// sample over the level itself, brought to its run level.
void runCorrection(std::span<const dsp::Complex> analytic, const std::vector<Sample>& kind,
                   RunLevels levels, std::vector<float>& correction, std::vector<std::size_t>& at) {
    std::fill(correction.begin(), correction.end(), 0.0F);
    at.clear();
    for (std::size_t n = 0; n < analytic.size(); ++n) {
        if (kind[n] == Sample::Reference || kind[n] == Sample::Fixed) continue;
        const std::optional<float> cut =
            sampleCorrection(analytic[n], kind[n] == Sample::Data ? levels.data : levels.reference);
        if (!cut) continue;
        correction[n] = *cut;
        at.push_back(n);
    }
}

// The kept run's cut on the references: the samples (into `outcome`) and their energy.
double noteReferenceCut(const std::vector<bool>& reference, std::span<const float> correction,
                        std::span<const std::size_t> at, LimitOutcome& outcome) {
    outcome.reference_samples_cut = 0;
    double cut = 0.0;
    for (const std::size_t n : at) {
        if (!reference[n]) continue;
        ++outcome.reference_samples_cut;
        cut += static_cast<double>(correction[n]) * correction[n];
    }
    return cut;
}

// A run's PEPs over the level: the data's and the references'.
struct RunRatios {
    double data;
    double reference;
};

// After a run that left `ratios`: the next run's levels and marks, and whether it is worth running.
// Not once both reach the level; nor when nothing moved, since a run reads only the input, the
// marks and the two levels: the next would repeat this one (the references' level at its floor,
// the data's within the tolerance), and so would every run after it.
bool nextRun(RunRatios ratios, std::span<const dsp::Complex> run_analytic, double level,
             RunLevels& levels, std::vector<Sample>& kind) {
    const double data_level = levels.data;
    const double reference_level = levels.reference;
    // Cut at the source, the references' excess is the data's to remove: their own samples hold.
    const double data_ratio =
        levels.at_source ? std::max(ratios.data, ratios.reference) : ratios.data;
    if (data_ratio > 1.0 + kLimitTolerance) levels.data /= data_ratio;
    if (ratios.reference > 1.0 + kLimitTolerance) nextReferenceLevel(levels, ratios.reference);
    if (ratios.data <= 1.0 + kLimitTolerance && ratios.reference <= 1.0 + kLimitTolerance)
        return false;
    const bool marked = markOver(run_analytic, level, kind);
    return marked || levels.data != data_level || levels.reference != reference_level;
}

}  // namespace

RunResult limitRuns(const RunInput& in, std::span<float> audio) {
    const std::size_t size = in.original.size();
    assert(in.analytic.size() == size && in.reference.size() == size && audio.size() == size);
    assert(in.fixed_before + in.fixed_after <= size);
    std::vector<bool> data(size);
    std::transform(in.reference.begin(), in.reference.end(), data.begin(),
                   [](bool r) { return !r; });
    const bool any_reference =
        std::find(in.reference.begin(), in.reference.end(), true) != in.reference.end();
    // The run's output, its limited form through the band filter, is the in-band input plus the
    // correction through it (to the passband ripple). Each run level falls by its own samples'
    // regrowth: the data's by the data's, the references' (over the level only) by theirs.
    std::vector<float> correction(size);
    std::vector<std::size_t> at;
    std::vector<dsp::Complex> through;
    std::vector<dsp::Complex> run_analytic(size);
    RunLevels levels{.level = in.level, .data = in.level, .reference = in.level};
    levels.at_source = in.at_source;
    std::vector<Sample> kind = sampleKinds(in);
    RunResult result{.outcome = {.runs = 0,
                                 .reached = false,
                                 .peak_over_level = 0.0,
                                 .reference_samples_cut = 0,
                                 .reference_cut_db = -std::numeric_limits<double>::infinity()},
                     .reference_cut_energy = 0.0};
    double kept = std::numeric_limits<double>::infinity();
    for (int run = 1; run <= kLimitRuns; ++run) {
        runCorrection(in.analytic, kind, levels, correction, at);
        correctionThrough(in.htaps, correction, at, through);
        for (std::size_t n = 0; n < size; ++n)
            run_analytic[n] = in.analytic[n] + through[n];
        const double data_ratio = localPeakOf(run_analytic, in.reference) / in.level;
        const double reference_ratio =
            any_reference ? localPeakOf(run_analytic, data) / in.level : 0.0;
        result.outcome.runs = run;
        // Kept: the run with the lowest PEP so far, the whole stretch's (what the radio sees).
        if (std::max(data_ratio, reference_ratio) < kept) {
            kept = std::max(data_ratio, reference_ratio);
            for (std::size_t n = 0; n < size; ++n)
                audio[n] = in.original[n] + through[n].real();
            result.outcome.peak_over_level = kept;
            result.reference_cut_energy =
                noteReferenceCut(in.reference, correction, at, result.outcome);
        }
        if (!nextRun({.data = data_ratio, .reference = reference_ratio}, run_analytic, in.level,
                     levels, kind))
            break;
    }
    result.outcome.reached = result.outcome.peak_over_level <= 1.0 + kLimitTolerance;
    return result;
}

}  // namespace ultra::tx::detail
