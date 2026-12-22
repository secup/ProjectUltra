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

std::size_t stretchEdge(std::size_t samples) {
    return std::min(samples / 2, static_cast<std::size_t>(kInterpolationHalf));
}

namespace {

// The samples a read of a stretch's PEP skips (stretchEdge at a join; none for a whole signal,
// whose ends are silence).
std::vector<bool> edges(std::size_t samples, bool join) {
    std::vector<bool> skip(samples, false);
    if (!join) return skip;
    const std::size_t edge = stretchEdge(samples);
    std::fill_n(skip.begin(), edge, true);
    std::fill_n(skip.rbegin(), edge, true);
    return skip;
}

// One pulse: the band's analytic taps centred on sample `at`, times `gain`.
struct Pulse {
    std::size_t at;
    dsp::Complex gain;
};

// A pulse for each of the envelope's local maxima over `target` where a correction may stand: the
// gain that brings that sample onto the target at its own phase. A reference is cut only where it
// is over the level, and to the level, whatever the data's target. Peaks closer than the pulse's
// main lobe (~2 fs / B) overlap; what that leaves or overdoes is the next run's.
void findPulses(const RunInput& in, std::span<const dsp::Complex> analytic, double target,
                std::vector<Pulse>& pulses) {
    pulses.clear();
    const dsp::Complex centre = in.htaps[(in.htaps.size() - 1) / 2];
    const std::size_t first = std::max<std::size_t>(in.fixed_before, 1);
    const std::size_t last = analytic.size() - std::max<std::size_t>(in.fixed_after, 1);
    for (std::size_t n = first; n < last; ++n) {
        const double magnitude = std::abs(analytic[n]);
        const double limit = in.reference[n] ? in.level : target;
        if (magnitude <= limit || magnitude < std::abs(analytic[n - 1]) ||
            magnitude <= std::abs(analytic[n + 1]))
            continue;
        pulses.push_back(
            {.at = n, .gain = analytic[n] * static_cast<float>(limit / magnitude - 1.0) / centre});
    }
}

// The runs' work: the audio so far, its analytic signal and what the references took directly.
struct Working {
    std::vector<float> audio;
    std::vector<dsp::Complex> analytic;
    std::vector<bool> reference_cut;
    double reference_energy = 0.0;
};

void addPulses(const RunInput& in, std::span<const Pulse> pulses, Working& now) {
    const std::size_t half = (in.htaps.size() - 1) / 2;
    for (const Pulse& pulse : pulses) {
        const std::size_t first = pulse.at >= half ? pulse.at - half : 0;
        const std::size_t last = std::min(now.audio.size(), pulse.at + half + 1);
        for (std::size_t n = first; n < last; ++n) {
            const dsp::Complex d = pulse.gain * in.htaps[n + half - pulse.at];
            now.analytic[n] += d;
            now.audio[n] += d.real();
        }
        if (in.reference[pulse.at]) {
            const float cut = (pulse.gain * in.htaps[half]).real();
            now.reference_cut[pulse.at] = true;
            now.reference_energy += static_cast<double>(cut) * static_cast<double>(cut);
        }
    }
}

// The run with the lowest PEP so far is kept (the whole stretch's PEP is what the radio sees).
void keepRun(const Working& now, double peak_over_level, std::span<float> audio,
             RunResult& result) {
    std::copy(now.audio.begin(), now.audio.end(), audio.begin());
    result.analytic = now.analytic;
    result.outcome.peak_over_level = peak_over_level;
    result.outcome.reference_samples_cut = static_cast<std::size_t>(
        std::count(now.reference_cut.begin(), now.reference_cut.end(), true));
    result.reference_cut_energy = now.reference_energy;
}

}  // namespace

RunResult limitRuns(const RunInput& in, std::span<float> audio) {
    const std::size_t size = in.original.size();
    assert(in.analytic.size() == size && in.reference.size() == size && audio.size() == size);
    assert(in.fixed_before + in.fixed_after <= size && size > 1);
    const std::vector<bool> skip = edges(size, in.fixed_before + in.fixed_after > 0);
    Working now{.audio = {in.original.begin(), in.original.end()},
                .analytic = {in.analytic.begin(), in.analytic.end()},
                .reference_cut = std::vector<bool>(size, false)};
    std::vector<Pulse> pulses;
    RunResult result{};
    result.outcome.reference_cut_db = -std::numeric_limits<double>::infinity();
    double target = in.level;
    double kept = std::numeric_limits<double>::infinity();
    for (int run = 0;; ++run) {
        const double peak = localPeakOf(now.analytic, skip) / in.level;
        result.outcome.runs = run;
        if (peak < kept) {
            kept = peak;
            keepRun(now, peak, audio, result);
        }
        if (kept <= 1.0 + kLimitTolerance || run == kLimitRuns) break;
        findPulses(in, now.analytic, target, pulses);
        if (pulses.empty()) {
            // Only a peak between samples is left over the level: aim under it by that much.
            target /= peak;
            findPulses(in, now.analytic, target, pulses);
            if (pulses.empty()) break;
        }
        addPulses(in, pulses, now);
    }
    result.outcome.reached = kept <= 1.0 + kLimitTolerance;
    return result;
}

}  // namespace ultra::tx::detail
