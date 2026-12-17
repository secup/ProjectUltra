#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "tx/envelope_detail.hpp"
#include "tx/ofdm_air.hpp"

// The join pass (ofdm_air.hpp, limitJoins): each join's stretch limited on its own local read,
// so a stream can run it join by join as the burst's members arrive (burst_stream.hpp).

namespace ultra::tx {

namespace detail {

std::vector<Stretch> joinStretches(std::size_t samples, std::span<const SampleSpan> joins,
                                   std::size_t reach) {
    std::vector<Stretch> out;
    out.reserve(joins.size());
    for (const SampleSpan& join : joins) {
        assert(join.start + join.length <= samples);
        const std::size_t first = join.start - std::min(join.start, reach);
        const std::size_t last = std::min(samples, join.start + join.length + reach);
        const Stretch s{.start = first - std::min(first, reach),
                        .correctable_start = first,
                        .correctable_end = last,
                        .end = std::min(samples, last + reach)};
        if (!out.empty() && s.start < out.back().end) {
            assert(s.start >= out.back().start);
            out.back().correctable_end = s.correctable_end;
            out.back().end = s.end;
            continue;
        }
        out.push_back(s);
    }
    return out;
}

StretchResult limitStretch(const JoinInput& join, const Stretch& s, std::vector<float>& audio) {
    const std::span<const float> original = join.original;
    const std::vector<bool>& reference = join.reference;
    const std::span<const dsp::Complex> htaps = join.htaps;
    const double level = join.level;
    const std::size_t length = s.end - s.start;
    const std::vector<bool> stretch_reference(
        reference.begin() + static_cast<std::ptrdiff_t>(s.start),
        reference.begin() + static_cast<std::ptrdiff_t>(s.end));
    const std::vector<dsp::Complex> analytic = detail::localAnalytic(original, s.start, length);
    const std::span<float> stretch = std::span<float>(audio).subspan(s.start, length);
    StretchResult out{.runs = detail::limitRuns({.original = original.subspan(s.start, length),
                                                 .analytic = analytic,
                                                 .htaps = htaps,
                                                 .reference = stretch_reference,
                                                 .fixed_before = s.correctable_start - s.start,
                                                 .fixed_after = s.end - s.correctable_end,
                                                 .level = level},
                                                stretch),
                      .phase = {}};
    out.phase = detail::correctPhase({.htaps = htaps,
                                      .reference = stretch_reference,
                                      .fixed_before = s.correctable_start - s.start,
                                      .fixed_after = s.end - s.correctable_end,
                                      .level = level},
                                     stretch, out.runs.analytic);
    return out;
}

}  // namespace detail

LimitOutcome limitJoins(std::vector<float>& audio, double level, std::span<const float> taps,
                        std::span<const SampleSpan> references, std::span<const SampleSpan> joins) {
    assert(std::isfinite(level) && level > 0.0);
    if (taps.empty()) return detail::bandless(audio, level);
    const std::vector<bool> reference = detail::referenceMask(audio.size(), references);
    const std::vector<float> original = audio;
    const std::vector<dsp::Complex> htaps = detail::analyticTaps(taps);
    const std::size_t reach = (htaps.size() - 1) / 2;
    LimitOutcome outcome{.runs = 0,
                         .reached = false,
                         .peak_over_level = 0.0,
                         .reference_samples_cut = 0,
                         .reference_cut_db = -std::numeric_limits<double>::infinity()};
    double cut = 0.0;
    bool refused = false;
    // Outside the stretches the audio is the members' own: its PEP is read once, on its input.
    std::vector<bool> inside(audio.size(), false);
    for (const detail::Stretch& s : detail::joinStretches(audio.size(), joins, reach)) {
        std::fill(inside.begin() + static_cast<std::ptrdiff_t>(s.start),
                  inside.begin() + static_cast<std::ptrdiff_t>(s.end), true);
        const detail::StretchResult r = detail::limitStretch(
            {.original = original, .reference = reference, .htaps = htaps, .level = level}, s,
            audio);
        refused = refused || r.phase.refused;
        outcome.runs = std::max(outcome.runs, r.runs.outcome.runs);
        outcome.phase_corrections += r.phase.corrections;
        outcome.peak_over_level = std::max(outcome.peak_over_level, r.phase.peak_over_level);
        outcome.reference_samples_cut += r.runs.outcome.reference_samples_cut;
        cut += r.runs.reference_cut_energy;
    }
    outcome.peak_over_level =
        std::max(outcome.peak_over_level, detail::gapsPeak(original, inside) / level);
    outcome.reached = !refused && outcome.peak_over_level <= 1.0 + kLimitTolerance;
    outcome.reference_cut_db = detail::cutDb(cut, detail::referencePower(original, reference));
    return outcome;
}

}  // namespace ultra::tx
