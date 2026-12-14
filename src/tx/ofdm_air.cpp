#include "tx/ofdm_air.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <numbers>

#include "dsp/fft.hpp"
#include "tx/band_filter.hpp"

namespace ultra::tx {

namespace {

constexpr double kModulateRms = 0.1;  // phy's level before G; only ratios survive
constexpr std::size_t kOversample = 4;

}  // namespace

const sync::ChirpGeometry& ofdmChirp(const phy::OfdmGeometry& geometry) {
    return geometry == phy::kNarrowOfdm ? sync::kNarrowChirp : sync::kWideChirp;
}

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

double localPeakOf(std::span<const dsp::Complex> z) {
    double largest = 0.0;
    for (const dsp::Complex& s : z)
        largest = std::max(largest, static_cast<double>(std::abs(s)));
    const double floor = largest * (1.0 - kPeakDip);
    const auto& taps = interpolationTaps();
    const auto size = static_cast<std::ptrdiff_t>(z.size());
    double peak = largest;
    for (std::ptrdiff_t n = 0; n < size; ++n) {
        if (static_cast<double>(std::abs(z[static_cast<std::size_t>(n)])) < floor) continue;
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

// The level of a final limit: `ratio` times the RMS of the filtered frame's data envelope.
double limitLevel(std::span<const float> filtered, std::size_t data_start, std::size_t data_samples,
                  double ratio) {
    return ratio * dataEnvelopeRms(filtered, data_start, data_samples);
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

LimitOutcome limitEnvelope(std::vector<float>& audio, double level, std::span<const float> taps) {
    assert(std::isfinite(level) && level > 0.0);
    const std::vector<float> original = audio;
    const std::vector<dsp::Complex> analytic = analyticAtRate(original);
    const std::vector<dsp::Complex> htaps = analyticTaps(taps);
    // The input is in band, so the run's output, its limited form through the band filter, is the
    // input plus the limiter's correction through it (to the filter's passband ripple): only the
    // correction, nonzero where the envelope exceeds the run's level, is filtered.
    std::vector<float> correction(audio.size());
    std::vector<std::size_t> at;
    std::vector<dsp::Complex> through;
    std::vector<dsp::Complex> run_analytic(audio.size());
    double run_level = level;
    LimitOutcome outcome{.runs = 0, .reached = false, .peak_over_level = 0.0};
    for (int run = 1; run <= kLimitRuns; ++run) {
        std::fill(correction.begin(), correction.end(), 0.0F);
        at.clear();
        for (std::size_t n = 0; n < original.size(); ++n) {
            const double magnitude = std::abs(analytic[n]);
            if (magnitude <= run_level) continue;
            correction[n] = static_cast<float>(static_cast<double>(analytic[n].real()) *
                                               (run_level / magnitude - 1.0));
            at.push_back(n);
        }
        correctionThrough(htaps, correction, at, through);
        for (std::size_t n = 0; n < original.size(); ++n)
            run_analytic[n] = analytic[n] + through[n];
        const double ratio = localPeakOf(run_analytic) / level;
        outcome.runs = run;
        // Kept: the run with the lowest PEP so far (the last, as the level only falls).
        if (run == 1 || ratio < outcome.peak_over_level) {
            for (std::size_t n = 0; n < original.size(); ++n)
                audio[n] = original[n] + through[n].real();
            outcome.peak_over_level = ratio;
        }
        if (ratio <= 1.0 + kLimitTolerance) {
            outcome.reached = true;
            break;
        }
        run_level *= 1.0 / ratio;
    }
    return outcome;
}

OfdmFrameOnAir ofdmFrameOnAir(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
                              const OfdmAirSettings& settings) {
    const double peak = settings.peak;
    const std::span<const float> taps = settings.taps;
    std::vector<float> frame;
    phy::ofdmModulate(tables, air, kModulateRms, frame);
    const std::vector<float> controlled = controlOfdmPeaks(tables, frame, settings.control);
    BandFiltered filtered = filterBand(controlled, taps);
    if (settings.final_limit > 0.0) {
        const std::size_t lts = phy::kLtsSymbols * phy::symbolSamples(tables.shape.geometry);
        limitEnvelope(filtered.samples,
                      limitLevel(filtered.samples, filtered.lead + lts, controlled.size() - lts,
                                 settings.final_limit),
                      taps);
    }
    const double measured = envelopePeak(filtered.samples);
    assert(std::isfinite(peak) && peak > 0.0 && std::isfinite(measured) && measured > 0.0);
    const double gain = peak / measured;
    for (float& s : filtered.samples)
        s = static_cast<float>(s * gain);
    return {.samples = std::move(filtered.samples),
            .frame_start = filtered.lead,
            .frame_samples = controlled.size()};
}

OfdmKeyDown ofdmKeyDown(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
                        sync::ChirpOrder order, const OfdmAirSettings& settings) {
    const double peak = settings.peak;
    const std::span<const float> taps = settings.taps;
    std::vector<float> frame;
    phy::ofdmModulate(tables, air, kModulateRms, frame);
    const std::vector<float> controlled = controlOfdmPeaks(tables, frame, settings.control);
    // The chirp's plateau at the filtered frame's peak (with a final limit, its level), so one G
    // puts both at the PEP.
    const BandFiltered frame_alone = filterBand(controlled, taps);
    const std::size_t lts = phy::kLtsSymbols * phy::symbolSamples(tables.shape.geometry);
    const double frame_peak = settings.final_limit > 0.0
                                  ? limitLevel(frame_alone.samples, frame_alone.lead + lts,
                                               controlled.size() - lts, settings.final_limit)
                                  : envelopePeak(frame_alone.samples);
    std::vector<float> job = sync::dualChirp(ofdmChirp(tables.shape.geometry), frame_peak, order);
    assert(std::isfinite(frame_peak) && frame_peak > 0.0);
    const std::size_t chirp_samples = job.size();
    job.insert(job.end(), controlled.begin(), controlled.end());
    BandFiltered filtered = filterBand(job, taps);
    if (settings.final_limit > 0.0) limitEnvelope(filtered.samples, frame_peak, taps);
    const double measured = envelopePeak(filtered.samples);
    assert(std::isfinite(peak) && peak > 0.0 && std::isfinite(measured) && measured > 0.0);
    const double gain = peak / measured;
    for (float& s : filtered.samples)
        s = static_cast<float>(s * gain);
    return {.samples = std::move(filtered.samples),
            .chirp_start = filtered.lead,
            .frame_start = filtered.lead + chirp_samples,
            .frame_samples = controlled.size(),
            .chirp_amplitude = frame_peak * gain / peak};
}

OfdmMembers assembleMembers(std::span<const OfdmFrameOnAir> members, double peak,
                            std::span<const float> taps) {
    assert(!members.empty() && std::isfinite(peak) && peak > 0.0);
    OfdmMembers out{.samples = {}, .frame_starts = {}, .join = {}};
    // Member k's frame starts where member k-1's ends; its precursor lies on the previous one's
    // last samples, and its tail on the next one's first.
    const std::size_t lead = members.front().frame_start;
    std::size_t at = lead;
    for (const OfdmFrameOnAir& member : members) {
        assert(member.frame_start <= at);
        const std::size_t first = at - member.frame_start;
        if (out.samples.size() < first + member.samples.size())
            out.samples.resize(first + member.samples.size(), 0.0F);
        for (std::size_t n = 0; n < member.samples.size(); ++n)
            out.samples[first + n] += member.samples[n];
        out.frame_starts.push_back(at);
        at += member.frame_samples;
    }
    out.join = limitEnvelope(out.samples, peak, taps);
    return out;
}

}  // namespace ultra::tx
