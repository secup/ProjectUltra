#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <numbers>

#include "dsp/fft.hpp"
#include "tx/ofdm_air.hpp"

// The envelope reads and the final limit (ofdm_air.hpp), apart from the frame's assembly.

namespace ultra::tx {

namespace {

constexpr std::size_t kOversample = 4;

}  // namespace

namespace {

// The analytic signal of real audio, kOversample times oversampled, over the whole zero-padded
// transform (its last samples hold the audio's wrap).
std::vector<dsp::Complex> analyticOversampled(std::span<const float> audio) {
    std::size_t length = 1;
    while (length < audio.size() + 64)
        length *= 2;
    std::vector<dsp::Complex> z(length);
    std::copy(audio.begin(), audio.end(), z.begin());
    dsp::Fft(length).forward(z);
    const dsp::Fft fine(length * kOversample);
    std::vector<dsp::Complex> spectrum(fine.length());
    for (std::size_t k = 1; k < length / 2; ++k)
        spectrum[k] = 2.0F * static_cast<float>(kOversample) * z[k];
    fine.inverse(spectrum);
    return spectrum;
}

}  // namespace

std::vector<double> envelope(std::span<const float> audio) {
    static_assert(kEnvelopeOversample == kOversample);
    const std::vector<dsp::Complex> analytic = analyticOversampled(audio);
    std::vector<double> out(audio.size() * kOversample);
    for (std::size_t i = 0; i < out.size(); ++i)
        out[i] = static_cast<double>(std::abs(analytic[i]));
    return out;
}

double envelopePeak(std::span<const float> audio) {
    double largest = 0.0;
    for (const dsp::Complex& s : analyticOversampled(audio))
        largest = std::max(largest, static_cast<double>(std::abs(s)));
    return largest;
}

namespace {

// The analytic signal of real audio at the sample rate: one transform pair (zero-padded; DC and the
// negative frequencies out).
std::vector<dsp::Complex> analyticAtRate(std::span<const float> audio) {
    std::size_t length = 1;
    while (length < audio.size() + 64)
        length *= 2;
    std::vector<dsp::Complex> z(length);
    std::copy(audio.begin(), audio.end(), z.begin());
    const dsp::Fft fft(length);
    fft.forward(z);
    z[0] = {};
    for (std::size_t k = 1; k < length; ++k)
        z[k] = k < length / 2 ? 2.0F * z[k] : dsp::Complex{};
    fft.inverse(z);
    z.resize(audio.size());
    return z;
}

// The local peak read (limitEnvelope's runs): the analytic envelope's largest value, kOversample
// times oversampled, read only near the samples within kPeakDip of the largest sample. Between two
// samples a band-limited envelope rises at most 1 - cos(pi B / fs) of a component over the higher
// one (B under 3 kHz: 1.9 %, so 3 % misses none; test_ofdm_air checks it against the transform).
// The intersample values come from a Kaiser-windowed sinc of kInterpolationHalf taps a side on the
// complex analytic signal (at 16 times its bandwidth's Nyquist).
constexpr double kPeakDip = 0.03;
constexpr std::ptrdiff_t kInterpolationHalf = 16;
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
double interpolatedMagnitude(std::span<const dsp::Complex> z, std::ptrdiff_t base,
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

// With `skip` (as long as z), the peak of the samples it leaves: their envelope between them and
// their neighbours, read through every sample.
double localPeakOf(std::span<const dsp::Complex> z, const std::vector<bool>& skip = {}) {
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
    double peak = largest;
    for (std::ptrdiff_t n = 0; n < size; ++n) {
        if (skipped(n) || static_cast<double>(std::abs(z[static_cast<std::size_t>(n)])) < floor)
            continue;
        // The fractions after sample n and after n - 1, the two intervals around it.
        for (const std::ptrdiff_t base : {n - 1, n}) {
            if (base < 0 || base + 1 >= size) continue;
            for (const std::vector<double>& row : taps)
                peak = std::max(peak, interpolatedMagnitude(z, base, row));
        }
    }
    return peak;
}

double localPeak(std::span<const float> audio) {
    return localPeakOf(analyticAtRate(audio));
}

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

}  // namespace

double localEnvelopePeak(std::span<const float> audio) {
    return localPeak(audio);
}

double dataEnvelopeRms(std::span<const float> filtered, std::size_t data_start,
                       std::size_t data_samples) {
    assert(data_samples > 0 && data_start + data_samples <= filtered.size());
    const std::vector<double> magnitude = envelope(filtered);
    double power = 0.0;
    const std::size_t first = data_start * kEnvelopeOversample;
    const std::size_t last = (data_start + data_samples) * kEnvelopeOversample;
    for (std::size_t i = first; i < last; ++i)
        power += magnitude[i] * magnitude[i];
    return std::sqrt(power / static_cast<double>(last - first));
}

namespace {

std::vector<bool> referenceMask(std::size_t samples, std::span<const SampleSpan> references) {
    std::vector<bool> reference(samples, false);
    for (const SampleSpan& span : references) {
        assert(span.start + span.length <= samples);
        std::fill_n(reference.begin() + static_cast<std::ptrdiff_t>(span.start), span.length, true);
    }
    return reference;
}

// A run's levels: the limit's own, the data's run level and the references', with the references'
// previous level and the PEP ratio it gave (0 before the second run).
struct RunLevels {
    double level;
    double data;
    double reference;
    double last_reference = 0.0;
    double last_reference_ratio = 0.0;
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
// corrected), or one found over it (cut to the references' run level).
enum class Sample : std::uint8_t { Data, Reference, ReferenceOver };

// The reference samples over the level: their own envelope, or (from a run's output) their
// envelope plus the spill of the corrections around them. Once over, a sample stays cut.
void markOver(std::span<const dsp::Complex> z, double level, std::vector<Sample>& kind) {
    for (std::size_t n = 0; n < z.size(); ++n)
        if (kind[n] == Sample::Reference && std::abs(z[n]) > level) kind[n] = Sample::ReferenceOver;
}

// Each sample's kind, the references over the level in `analytic` marked.
std::vector<Sample> sampleKinds(const std::vector<bool>& reference,
                                std::span<const dsp::Complex> analytic, double level) {
    std::vector<Sample> kind(reference.size());
    std::transform(reference.begin(), reference.end(), kind.begin(),
                   [](bool r) { return r ? Sample::Reference : Sample::Data; });
    markOver(analytic, level, kind);
    return kind;
}

// No taps, no band: the limit's correction is the band filter's, so without one there is none to
// make. The audio stays as it is and the outcome reports its PEP (Codex: the taps' analytic form
// has no centre without taps).
LimitOutcome bandless(std::span<const float> audio, double level) {
    const double ratio = localPeak(audio) / level;
    return {.runs = 0,
            .reached = ratio <= 1.0 + kLimitTolerance,
            .peak_over_level = ratio,
            .reference_samples_cut = 0,
            .reference_cut_db = -std::numeric_limits<double>::infinity()};
}

// The run's sparse correction: every data sample over the data's run level, and every reference
// sample over the level itself, brought to its run level.
void runCorrection(std::span<const dsp::Complex> analytic, const std::vector<Sample>& kind,
                   RunLevels levels, std::vector<float>& correction, std::vector<std::size_t>& at) {
    std::fill(correction.begin(), correction.end(), 0.0F);
    at.clear();
    for (std::size_t n = 0; n < analytic.size(); ++n) {
        if (kind[n] == Sample::Reference) continue;
        // A sample already at or under its target needs no cut (Codex on cb5a98ca: a reference
        // marked over by a run's spill can sit under it in the input, where the cut would push it
        // out, and at 0 divide by zero); the spill itself falls as the data's cuts do.
        const double magnitude = std::abs(analytic[n]);
        const double target = kind[n] == Sample::Data ? levels.data : levels.reference;
        if (magnitude <= target) continue;
        correction[n] = static_cast<float>(static_cast<double>(analytic[n].real()) *
                                           (target / magnitude - 1.0));
        at.push_back(n);
    }
}

// The kept run's cut on the references: the samples and their energy over the references'.
void noteReferenceCut(std::span<const float> original, const std::vector<bool>& reference,
                      std::span<const float> correction, std::span<const std::size_t> at,
                      LimitOutcome& outcome) {
    outcome.reference_samples_cut = 0;
    double cut = 0.0;
    for (const std::size_t n : at) {
        if (!reference[n]) continue;
        ++outcome.reference_samples_cut;
        cut += static_cast<double>(correction[n]) * correction[n];
    }
    double power = 0.0;
    for (std::size_t n = 0; n < original.size(); ++n)
        power += reference[n] ? static_cast<double>(original[n]) * original[n] : 0.0;
    outcome.reference_cut_db = power > 0.0 && cut > 0.0 ? 10.0 * std::log10(cut / power)
                                                        : -std::numeric_limits<double>::infinity();
}

}  // namespace

LimitOutcome limitEnvelope(std::vector<float>& audio, double level, std::span<const float> taps,
                           std::span<const SampleSpan> references) {
    assert(std::isfinite(level) && level > 0.0);
    if (taps.empty()) return bandless(audio, level);
    const std::vector<bool> reference = referenceMask(audio.size(), references);
    std::vector<bool> data(reference.size());
    std::transform(reference.begin(), reference.end(), data.begin(), [](bool r) { return !r; });
    const std::vector<float> original = audio;
    const std::vector<dsp::Complex> analytic = analyticAtRate(original);
    const std::vector<dsp::Complex> htaps = analyticTaps(taps);
    // The run's output, its limited form through the band filter, is the in-band input plus the
    // correction through it (to the passband ripple). Each run level falls by its own samples'
    // regrowth: the data's by the data's, the references' (over the level only) by theirs.
    std::vector<float> correction(audio.size());
    std::vector<std::size_t> at;
    std::vector<dsp::Complex> through;
    std::vector<dsp::Complex> run_analytic(audio.size());
    RunLevels levels{.level = level, .data = level, .reference = level};
    std::vector<Sample> kind = sampleKinds(reference, analytic, level);
    LimitOutcome outcome{.runs = 0,
                         .reached = false,
                         .peak_over_level = 0.0,
                         .reference_samples_cut = 0,
                         .reference_cut_db = -std::numeric_limits<double>::infinity()};
    double kept = std::numeric_limits<double>::infinity();
    for (int run = 1; run <= kLimitRuns; ++run) {
        runCorrection(analytic, kind, levels, correction, at);
        correctionThrough(htaps, correction, at, through);
        for (std::size_t n = 0; n < original.size(); ++n)
            run_analytic[n] = analytic[n] + through[n];
        const double data_ratio = localPeakOf(run_analytic, reference) / level;
        const double reference_ratio =
            references.empty() ? 0.0 : localPeakOf(run_analytic, data) / level;
        outcome.runs = run;
        // Kept: the run with the lowest PEP so far, the whole signal's (what the radio sees).
        if (std::max(data_ratio, reference_ratio) < kept) {
            kept = std::max(data_ratio, reference_ratio);
            for (std::size_t n = 0; n < original.size(); ++n)
                audio[n] = original[n] + through[n].real();
            outcome.peak_over_level = kept;
            noteReferenceCut(original, reference, correction, at, outcome);
        }
        if (data_ratio > 1.0 + kLimitTolerance) levels.data /= data_ratio;
        if (reference_ratio > 1.0 + kLimitTolerance) nextReferenceLevel(levels, reference_ratio);
        if (data_ratio <= 1.0 + kLimitTolerance && reference_ratio <= 1.0 + kLimitTolerance) break;
        markOver(run_analytic, level, kind);
    }
    outcome.reached = outcome.peak_over_level <= 1.0 + kLimitTolerance;
    return outcome;
}

}  // namespace ultra::tx
