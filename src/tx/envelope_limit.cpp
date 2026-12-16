#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <numbers>

#include "dsp/fft.hpp"
#include "tx/envelope_detail.hpp"
#include "tx/ofdm_air.hpp"

// The local peak read and the final limit (ofdm_air.hpp), apart from the frame's assembly; the
// oversampled envelope reads are envelope_read.cpp's, the runs envelope_runs.cpp's.

namespace ultra::tx {

namespace detail {

namespace {

// The local peak reads interpolate between the samples at the envelope reads' oversampling.
constexpr std::size_t kOversample = kEnvelopeOversample;

}  // namespace

// The analytic signal of real audio at the sample rate: one transform pair (zero-padded; DC and the
// negative frequencies out).
template <typename T>
std::vector<std::complex<T>> analyticAtRate(std::span<const float> audio) {
    std::size_t length = 1;
    while (length < audio.size() + 64)
        length *= 2;
    std::vector<std::complex<T>> z(length);
    std::copy(audio.begin(), audio.end(), z.begin());
    const dsp::BasicFft<T> fft(length);
    fft.forward(z);
    z[0] = {};
    for (std::size_t k = 1; k < length; ++k)
        z[k] = k < length / 2 ? T{2} * z[k] : std::complex<T>{};
    fft.inverse(z);
    z.resize(audio.size());
    return z;
}

template std::vector<std::complex<float>> analyticAtRate<float>(std::span<const float>);
template std::vector<std::complex<double>> analyticAtRate<double>(std::span<const float>);

// The local peak read (limitEnvelope's runs): the analytic envelope's largest value, kOversample
// times oversampled, read only near the samples within kPeakDip of the largest sample. Between two
// samples a band-limited envelope rises at most 1 - cos(pi B / fs) of a component over the higher
// one (B under 3 kHz: 1.9 %, so 3 % misses none; test_ofdm_air checks it against the transform).
// The intersample values come from a Kaiser-windowed sinc of kInterpolationHalf taps a side on the
// complex analytic signal (at 16 times its bandwidth's Nyquist).
namespace {

constexpr double kPeakDip = 0.03;
constexpr double kInterpolationBeta = 8.0;

double besselI0(double x) {
    double sum = 1.0;
    double term = 1.0;
    for (int k = 1; k < 64; ++k) {
        term *= (x / (2.0 * k)) * (x / (2.0 * k));
        sum += term;
        if (term < 1e-17 * sum) break;
    }
    return sum;
}

// The interpolation taps for fractions 1/kOversample .. (kOversample-1)/kOversample.
const std::vector<std::vector<double>>& interpolationTaps() {
    static const std::vector<std::vector<double>> taps = [] {
        std::vector<std::vector<double>> out;
        for (std::size_t f = 1; f < kOversample; ++f) {
            const double fraction = static_cast<double>(f) / static_cast<double>(kOversample);
            std::vector<double> row;
            for (std::ptrdiff_t m = -kInterpolationHalf + 1; m <= kInterpolationHalf; ++m) {
                const double x = static_cast<double>(m) - fraction;
                const double sinc = std::sin(std::numbers::pi * x) / (std::numbers::pi * x);
                const double r = x / static_cast<double>(kInterpolationHalf);
                const double window =
                    besselI0(kInterpolationBeta * std::sqrt(std::max(0.0, 1.0 - r * r))) /
                    besselI0(kInterpolationBeta);
                row.push_back(sinc * window);
            }
            out.push_back(std::move(row));
        }
        return out;
    }();
    return taps;
}

// The analytic signal between samples base and base + 1, at one fraction's interpolation taps.
template <typename T>
double interpolatedMagnitude(std::span<const std::complex<T>> z, std::ptrdiff_t base,
                             const std::vector<double>& row) {
    const auto size = static_cast<std::ptrdiff_t>(z.size());
    std::complex<double> value{};
    for (std::size_t t = 0; t < row.size(); ++t) {
        const std::ptrdiff_t at = base + static_cast<std::ptrdiff_t>(t) - kInterpolationHalf + 1;
        if (at < 0 || at >= size) continue;
        value += row[t] * std::complex<double>(z[static_cast<std::size_t>(at)]);
    }
    return std::abs(value);
}

}  // namespace

// With `skip` (as long as z), the peak of the samples it leaves: their envelope between them and
// their neighbours, read through every sample.
double localPeakOf(std::span<const dsp::Complex> z, const std::vector<bool>& skip) {
    return localPeakRead(z, skip).peak;
}

namespace {

template <typename T>
PeakRead peakRead(std::span<const std::complex<T>> z, const std::vector<bool>& skip) {
    const auto skipped = [&](std::ptrdiff_t n) {
        return !skip.empty() && skip[static_cast<std::size_t>(n)];
    };
    double largest = 0.0;
    for (std::size_t n = 0; n < z.size(); ++n)
        if (!skipped(static_cast<std::ptrdiff_t>(n)))
            largest = std::max(largest, static_cast<double>(std::abs(z[n])));
    const double floor = largest * (1.0 - kPeakDip);
    const auto& taps = interpolationTaps();
    const auto size = static_cast<std::ptrdiff_t>(z.size());
    PeakRead read{.peak = largest, .at = 0};
    for (std::ptrdiff_t n = 0; n < size; ++n) {
        const double magnitude = std::abs(z[static_cast<std::size_t>(n)]);
        if (skipped(n) || magnitude < floor) continue;
        double here = magnitude;
        // The fractions after sample n and after n - 1, the two intervals around it.
        for (const std::ptrdiff_t base : {n - 1, n}) {
            if (base < 0 || base + 1 >= size) continue;
            for (const std::vector<double>& row : taps)
                here = std::max(here, interpolatedMagnitude<T>(z, base, row));
        }
        if (here > read.peak || (here == read.peak && magnitude > std::abs(z[read.at]))) {
            read.peak = here;
            read.at = static_cast<std::size_t>(n);
        }
    }
    return read;
}

}  // namespace

PeakRead localPeakRead(std::span<const std::complex<float>> z, const std::vector<bool>& skip) {
    return peakRead(z, skip);
}

PeakRead localPeakRead(std::span<const std::complex<double>> z, const std::vector<bool>& skip) {
    return peakRead(z, skip);
}

namespace {

double localPeak(std::span<const float> audio) {
    return localPeakOf(analyticAtRate(audio));
}

}  // namespace

// The band filter's analytic taps: h + j H{h}, 2 K - 1 long for K taps, centred on h's centre (the
// Hilbert part rings past h's ends; a band filter with no DC or Nyquist response keeps it under
// its stopband within K samples). A real signal's correction c through h, h * c, is then the real
// part of these taps on c, and its analytic signal the whole: one convolution gives both.
std::vector<dsp::Complex> analyticTaps(std::span<const float> taps) {
    const std::size_t k = taps.size();
    assert(k > 0);
    std::vector<float> padded(4 * k, 0.0F);
    std::copy(taps.begin(), taps.end(), padded.begin() + static_cast<std::ptrdiff_t>(3 * k / 2));
    const std::vector<dsp::Complex> z = analyticAtRate(padded);
    const std::size_t centre = 3 * k / 2 + (k - 1) / 2;
    return {z.begin() + static_cast<std::ptrdiff_t>(centre - (k - 1)),
            z.begin() + static_cast<std::ptrdiff_t>(centre + k)};
}

// d = the analytic taps on the sparse correction c (its nonzero samples at `at`), in c's own
// time: directly where it is sparse, through the transform where it is not.
void correctionThrough(std::span<const dsp::Complex> htaps, std::span<const float> c,
                       std::span<const std::size_t> at, std::vector<dsp::Complex>& d) {
    const std::size_t n = c.size();
    d.assign(n, dsp::Complex{});
    const std::size_t half = (htaps.size() - 1) / 2;
    const double direct = static_cast<double>(at.size()) * static_cast<double>(htaps.size());
    const double transform = 6.0 * static_cast<double>(n) * std::log2(static_cast<double>(n) + 2.0);
    if (direct <= transform) {
        for (const std::size_t m : at) {
            const float value = c[m];
            const std::size_t first = m >= half ? m - half : 0;
            const std::size_t last = std::min(n, m + half + 1);
            for (std::size_t j = first; j < last; ++j)
                d[j] += value * htaps[j + half - m];
        }
        return;
    }
    std::size_t length = 1;
    while (length < n + htaps.size())
        length *= 2;
    std::vector<dsp::Complex> a(length);
    std::vector<dsp::Complex> b(length);
    std::copy(c.begin(), c.end(), a.begin());
    std::copy(htaps.begin(), htaps.end(), b.begin());
    const dsp::Fft fft(length);
    fft.forward(a);
    fft.forward(b);
    for (std::size_t k = 0; k < length; ++k)
        a[k] *= b[k];
    fft.inverse(a);
    std::copy(a.begin() + static_cast<std::ptrdiff_t>(half),
              a.begin() + static_cast<std::ptrdiff_t>(half + n), d.begin());
}

}  // namespace detail

double localEnvelopePeak(std::span<const float> audio) {
    return detail::localPeak(audio);
}

std::optional<float> sampleCorrection(std::complex<float> z, double target) {
    const double magnitude = std::abs(z);
    if (magnitude <= target) return std::nullopt;
    return static_cast<float>(static_cast<double>(z.real()) * (target / magnitude - 1.0));
}

namespace {

// No taps, no band: the limit's correction is the band filter's, so without one there is none to
// make. The audio stays as it is and the outcome reports its PEP (Codex: the taps' analytic form
// has no centre without taps).
LimitOutcome bandless(std::span<const float> audio, double level) {
    const double ratio = detail::localPeak(audio) / level;
    return {.runs = 0,
            .reached = ratio <= 1.0 + kLimitTolerance,
            .peak_over_level = ratio,
            .reference_samples_cut = 0,
            .reference_cut_db = -std::numeric_limits<double>::infinity()};
}

// The references' power: the reference cut's scale.
double referencePower(std::span<const float> audio, const std::vector<bool>& reference) {
    double power = 0.0;
    for (std::size_t n = 0; n < audio.size(); ++n)
        power += reference[n] ? static_cast<double>(audio[n]) * audio[n] : 0.0;
    return power;
}

double cutDb(double cut, double power) {
    return power > 0.0 && cut > 0.0 ? 10.0 * std::log10(cut / power)
                                    : -std::numeric_limits<double>::infinity();
}

// The stretches the join pass limits, in order: each join widened on both sides by the taps' reach
// (correctable: a cut there regrows the envelope that far), then by it again (fixed: where those
// corrections' effect ends). Stretches that would overlap merge.
struct Stretch {
    std::size_t start;
    std::size_t correctable_start;
    std::size_t correctable_end;
    std::size_t end;
};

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

}  // namespace

LimitOutcome limitEnvelope(std::vector<float>& audio, double level, std::span<const float> taps,
                           std::span<const SampleSpan> references) {
    assert(std::isfinite(level) && level > 0.0);
    if (taps.empty()) return bandless(audio, level);
    const std::vector<bool> reference = detail::referenceMask(audio.size(), references);
    const std::vector<float> original = audio;
    const std::vector<dsp::Complex> analytic = detail::analyticAtRate(original);
    const std::vector<dsp::Complex> htaps = detail::analyticTaps(taps);
    detail::RunResult result = detail::limitRuns({.original = original,
                                                  .analytic = analytic,
                                                  .htaps = htaps,
                                                  .reference = reference,
                                                  .fixed_before = 0,
                                                  .fixed_after = 0,
                                                  .level = level},
                                                 audio);
    result.outcome.reference_cut_db =
        cutDb(result.reference_cut_energy, referencePower(original, reference));
    return result.outcome;
}

namespace {

// One join's stretch: limitEnvelope's runs on its local read, then the phase correction on what
// they left; `audio` takes both.
struct StretchResult {
    detail::RunResult runs;
    detail::PhaseResult phase;
};

// What every stretch of one join pass shares: the burst before the pass, its reference mask, the
// band's analytic taps and the level.
struct JoinInput {
    std::span<const float> original;
    const std::vector<bool>& reference;
    std::span<const dsp::Complex> htaps;
    double level;
};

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

}  // namespace

LimitOutcome limitJoins(std::vector<float>& audio, double level, std::span<const float> taps,
                        std::span<const SampleSpan> references, std::span<const SampleSpan> joins) {
    assert(std::isfinite(level) && level > 0.0);
    if (taps.empty()) return bandless(audio, level);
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
    for (const Stretch& s : joinStretches(audio.size(), joins, reach)) {
        std::fill(inside.begin() + static_cast<std::ptrdiff_t>(s.start),
                  inside.begin() + static_cast<std::ptrdiff_t>(s.end), true);
        const StretchResult r = limitStretch(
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
    outcome.reference_cut_db = cutDb(cut, referencePower(original, reference));
    return outcome;
}

}  // namespace ultra::tx
