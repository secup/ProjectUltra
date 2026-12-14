#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/fft.hpp"
#include "ofdm_awgn_thresholds.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_peak.hpp"

// The final limit's references (ofdm_air.hpp, limitEnvelope): the chirp and each LTS pair, never
// corrected below the PEP, and what the limit still does to the LTS's reading.

namespace ultra::tx {

namespace {

// A Hann-tapered burst of in-band tones over `span`, added to `audio`: its envelope peaks at
// `peak`.
void addBurst(std::vector<float>& audio, SampleSpan span, double peak, std::uint64_t seed) {
    constexpr int kTones = 24;
    std::vector<float> alone(audio.size(), 0.0F);
    std::uint64_t state = seed;
    for (int t = 0; t < kTones; ++t) {
        const double hz = 600.0 + 1800.0 * static_cast<double>(t) / kTones;
        const double phase =
            2.0 * std::numbers::pi * static_cast<double>(splitmix64Next(state) >> 11U) * 0x1.0p-53;
        for (std::size_t n = 0; n < span.length; ++n)
            alone[span.start + n] += static_cast<float>(std::sin(
                2.0 * std::numbers::pi * hz * static_cast<double>(n) / kSampleRateHz + phase));
    }
    for (std::size_t n = 0; n < span.length; ++n)
        alone[span.start + n] *= static_cast<float>(
            0.5 - 0.5 * std::cos(2.0 * std::numbers::pi * static_cast<double>(n) /
                                 static_cast<double>(span.length - 1)));
    const double scale = peak / envelopePeak(alone);
    for (std::size_t n = 0; n < audio.size(); ++n)
        audio[n] += static_cast<float>(scale * alone[n]);
}

// The largest change over `span`: a reference no correction reaches keeps its samples to the
// filtered correction's transform residue (float rounding, ~1e-8 of the level).
double spanChange(const std::vector<float>& a, const std::vector<float>& b, SampleSpan span) {
    double largest = 0.0;
    for (std::size_t n = span.start; n < span.start + span.length; ++n)
        largest = std::max(largest, static_cast<double>(std::abs(a[n] - b[n])));
    return largest;
}

}  // namespace

// The limiter never corrects a reference below the level (ofdm_air.hpp, limitEnvelope): a
// reference under it, far from data that needs several runs (each lowering the data's level under
// the reference's peak), comes out exactly as it went in; unprotected, those runs cut it. A
// reference over the level is cut to it, and the outcome counts the samples (Mac, Codex's
// counterexample on #201).
ULTRA_TEST(theLimiterNeverCorrectsAReferenceBelowTheLevel) {
    const std::optional<std::vector<float>> taps =
        bandFilterTaps(ofdmBand(phy::kWideOfdm, sync::ofdmChirp(phy::kWideOfdm)));
    CHECK(taps.has_value());
    if (!taps) return;
    constexpr std::size_t kLength = 48000;
    constexpr SampleSpan kReference{.start = 4000, .length = 8000};
    constexpr SampleSpan kData{.start = 30000, .length = 8000};
    std::vector<float> audio(kLength, 0.0F);
    addBurst(audio, kReference, 0.95, 0x726566);  // "ref"
    addBurst(audio, kData, 3.0, 0x64617461);      // "data"
    const std::vector<float> before = audio;
    const std::array<SampleSpan, 1> references{kReference};
    const LimitOutcome outcome = limitEnvelope(audio, 1.0, *taps, references);
    std::printf(
        "a reference at 0.95 of the level beside data at 3: %d runs, %zu reference "
        "samples cut\n",
        outcome.runs, outcome.reference_samples_cut);
    CHECK(outcome.runs >= 2);
    CHECK(outcome.reached);
    CHECK(outcome.reference_samples_cut == 0);
    std::vector<float> open = before;
    CHECK(limitEnvelope(open, 1.0, *taps).reached);
    const double kept_change = spanChange(audio, before, kReference);
    const double open_change = spanChange(open, before, kReference);
    std::printf("the reference changed by %.2e protected, %.2e unprotected\n", kept_change,
                open_change);
    CHECK(kept_change <= 1e-6);
    CHECK(open_change > 1e-3);
    // Over the level, a reference is cut to it.
    std::vector<float> loud(kLength, 0.0F);
    addBurst(loud, kReference, 1.5, 0x726566);
    const LimitOutcome cut = limitEnvelope(loud, 1.0, *taps, references);
    CHECK(cut.reached);
    CHECK(cut.reference_samples_cut > 0);
    CHECK(std::isfinite(cut.reference_cut_db));
}

// The direct correction decision (sampleCorrection, before the filter; Codex on 86bd21f4): a sample
// at or under its target, as a reference marked over by a run's spill can be, gets no cut, in
// either sign, at 0 and at the target itself; one over it is brought exactly to it.
ULTRA_TEST(aCorrectionNeverPushesASampleOut) {
    for (const float under : {0.99F, -0.99F, 0.0F, 1.0F})
        CHECK(!sampleCorrection({under, 0.0F}, 1.0).has_value());
    CHECK(!sampleCorrection({0.6F, 0.8F}, 1.0).has_value());  // |z| = 1 off the real axis
    for (const float over : {1.25F, -1.25F}) {
        const std::optional<float> cut = sampleCorrection({over, 0.0F}, 1.0);
        CHECK(cut.has_value());
        if (cut) CHECK_NEAR(*cut, over > 0.0F ? -0.25 : 0.25, 1e-6);
    }
    const std::optional<float> rotated = sampleCorrection({0.9F, 1.2F}, 1.0);  // |z| = 1.5
    CHECK(rotated.has_value());
    if (rotated) CHECK_NEAR(*rotated, 0.9 * (1.0 / 1.5 - 1.0), 1e-6);
}

// The whole limit on a quiet reference (a tone at 0.05 of the level) running into data at 4 times
// it: it reaches the PEP and every sample stays finite. The envelope check below holds for any
// output within the tolerance, so it cannot see a wrong sign (aCorrectionNeverPushesASampleOut
// does); it catches an overshoot the run's local peak missed.
ULTRA_TEST(aSpillMarkedReferenceIsNeverPushedOut) {
    const std::optional<std::vector<float>> taps =
        bandFilterTaps(ofdmBand(phy::kWideOfdm, sync::ofdmChirp(phy::kWideOfdm)));
    CHECK(taps.has_value());
    if (!taps) return;
    constexpr std::size_t kLength = 24000;
    constexpr std::size_t kBoundary = 12000;
    std::vector<float> raw(kLength, 0.0F);
    for (std::size_t n = 0; n < kLength; ++n)
        raw[n] = static_cast<float>(
            (n < kBoundary ? 0.05 : 4.0) *
            std::sin(2.0 * std::numbers::pi * 1500.0 * static_cast<double>(n) / kSampleRateHz));
    BandFiltered audio = filterBand(raw, *taps);
    const SampleSpan span{.start = audio.lead + 4000, .length = kBoundary - 4000};
    const std::vector<float> before = audio.samples;
    const std::array<SampleSpan, 1> references{span};
    const LimitOutcome outcome = limitEnvelope(audio.samples, 1.0, *taps, references);
    const std::vector<double> in = envelope(before);
    const std::vector<double> out = envelope(audio.samples);
    double worst = 0.0;  // the largest rise over max(input, level), oversampled envelope
    for (std::size_t i = span.start * kEnvelopeOversample;
         i < (span.start + span.length) * kEnvelopeOversample; ++i)
        worst = std::max(worst, out[i] - std::max(in[i], 1.0));
    std::printf(
        "a spill-marked quiet reference: %d runs, PEP %.4f, %zu reference samples cut, "
        "largest rise over max(input, level) %.4f\n",
        outcome.runs, outcome.peak_over_level, outcome.reference_samples_cut, worst);
    CHECK(std::all_of(audio.samples.begin(), audio.samples.end(),
                      [](float x) { return std::isfinite(x); }));
    CHECK(outcome.reached);
    CHECK(worst <= kLimitTolerance);
}

// Codex on 1c5d18a3: a final limit with no taps (no band filter) leaves the audio and reports its
// PEP, on a frame, a key-down and a one-member burst, at a level the audio passes and one it never
// reaches; never the taps' analytic form, which has no centre without taps.
ULTRA_TEST(aFinalLimitWithoutTapsLeavesTheAudio) {
    const BuiltFrame built = builtFrame(phy::kWideOfdm, Modulation::Qam16);
    for (const double limit : {1.2, 50.0}) {
        const OfdmAirSettings settings{
            .peak = 0.5, .control = kClip, .taps = {}, .final_limit = limit};
        OfdmAirSettings unlimited = settings;
        unlimited.final_limit = 0.0;
        const OfdmFrameOnAir frame = ofdmFrameOnAir(built.tables, built.air, settings);
        CHECK(frame.samples == ofdmFrameOnAir(built.tables, built.air, unlimited).samples);
        const OfdmKeyDown key_down =
            ofdmKeyDown(built.tables, built.air, sync::ChirpOrder::UpDown, settings);
        CHECK(!key_down.samples.empty());
        CHECK_NEAR(envelopePeak(key_down.samples), 0.5, 1e-6);
        const std::array<OfdmFrameOnAir, 1> members{frame};
        const OfdmMembers burst = assembleMembers(members, 0.5, {});
        CHECK(burst.samples == frame.samples);
        CHECK(burst.join.runs == 0);
    }
    std::vector<float> tone(4800);
    for (std::size_t n = 0; n < tone.size(); ++n)
        tone[n] = static_cast<float>(
            std::sin(2.0 * std::numbers::pi * 1000.0 * static_cast<double>(n) / kSampleRateHz));
    const std::vector<float> before = tone;
    const LimitOutcome under = limitEnvelope(tone, 0.5, {});
    CHECK(tone == before);
    CHECK(!under.reached);
    CHECK(under.peak_over_level > 1.9);
    CHECK(limitEnvelope(tone, 2.0, {}).reached);
}

namespace {

using Cells = std::vector<std::complex<double>>;

// One symbol's active cells, read where the receiver's FFT reads them.
Cells cellsOf(const phy::OfdmGeometry& g, const std::vector<float>& audio, std::size_t lead,
              std::size_t symbol) {
    const auto z = symbolCells(g, std::span<const float>(audio).subspan(lead), symbol);
    Cells out(g.carriers);
    for (std::size_t c = 0; c < g.carriers; ++c)
        out[c] = {z[c].real(), z[c].imag()};
    return out;
}

// The noise meter's clean ratio of sums on the LTS pair, sum(|z0|^2 + |z1|^2) / sum |z0 - z1|^2.
double meterDb(const phy::OfdmGeometry& g, const std::vector<float>& audio, std::size_t lead) {
    const Cells z0 = cellsOf(g, audio, lead, 0);
    const Cells z1 = cellsOf(g, audio, lead, 1);
    double sum = 0.0;
    double difference = 0.0;
    for (std::size_t c = 0; c < g.carriers; ++c) {
        sum += std::norm(z0[c]) + std::norm(z1[c]);
        difference += std::norm(z0[c] - z1[c]);
    }
    return dbFromPowerRatio(sum / difference);
}

// D: the data cells' gain on a rendering against the ideal frame, sum(Y conj U) / sum |U|^2.
std::complex<double> dataGain(const phy::OfdmTables& tables, const std::vector<float>& audio,
                              std::size_t lead, const std::vector<float>& ideal) {
    const phy::OfdmGeometry& g = tables.shape.geometry;
    std::complex<double> cross{};
    double power = 0.0;
    for (std::size_t d = 0; d < phy::dataSymbols(tables.shape); ++d) {
        const Cells y = cellsOf(g, audio, lead, phy::kLtsSymbols + d);
        const Cells u = cellsOf(g, ideal, 0, phy::kLtsSymbols + d);
        for (std::size_t c = 0; c < g.carriers; ++c) {
            if (tables.roles[d * g.carriers + c] < 0) continue;
            cross += y[c] * std::conj(u[c]);
            power += std::norm(u[c]);
        }
    }
    return cross / power;
}

// The LTS's error against the ideal LTS X at the data's gain D (Codex), each relative to
// |D|^2 ||X||^2, amplitude: E per symbol and for the pair's mean M, and M's split (Mac) into its
// scalar part, c = <M, X> / ||X||^2 against D, and the shape no common gain removes:
// E^2 = |c - D|^2 ||X||^2 + ||M - c X||^2, the residual orthogonal to X.
struct LtsError {
    double symbol;  // the worse symbol's
    double mean;
    double gain;
    double shape;
};

LtsError ltsError(const phy::OfdmGeometry& g, const std::vector<float>& limited, std::size_t lead,
                  const std::vector<float>& ideal, std::complex<double> d) {
    const Cells x = cellsOf(g, ideal, 0, 0);  // both LTS symbols are one
    const std::array<Cells, 2> m{cellsOf(g, limited, lead, 0), cellsOf(g, limited, lead, 1)};
    std::array<double, 3> error{};  // symbol 0, symbol 1, the mean
    double ideal_power = 0.0;
    std::complex<double> projection{};
    for (std::size_t c = 0; c < g.carriers; ++c) {
        const std::complex<double> mean = 0.5 * (m[0][c] + m[1][c]);
        error[0] += std::norm(m[0][c] - d * x[c]);
        error[1] += std::norm(m[1][c] - d * x[c]);
        error[2] += std::norm(mean - d * x[c]);
        projection += mean * std::conj(x[c]);
        ideal_power += std::norm(x[c]);
    }
    const double scale = std::norm(d) * ideal_power;
    const double gain_part = std::norm(projection / ideal_power - d) * ideal_power;
    return {.symbol = std::sqrt(std::max(error[0], error[1]) / scale),
            .mean = std::sqrt(error[2] / scale),
            .gain = std::sqrt(gain_part / scale),
            .shape = std::sqrt(std::max(0.0, error[2] - gain_part) / scale)};
}

// The final limit's effect on one design-length frame's LTS pair, at the receiver's window: the
// meter's clean ratio of sums P/Q on the limited pair and its cost against the unlimited one, the
// LTS's error against the data's gain (P/Q cancels a common-mode change, Codex: the limit lowers
// the data's coherent gain, its Bussgang gain, and not the LTS's), and the junction's cut.
struct LtsReading {
    double meter_db;
    double meter_cost_db;
    LtsError error;
    double data_gain_db;  // 20 log10 |D| against the unlimited frame's
    std::size_t junction_cut;
};

LtsReading ltsReading(const BuiltFrame& built, std::span<const std::uint8_t> air, Pair pair,
                      std::span<const float> taps) {
    const phy::OfdmGeometry& g = built.tables.shape.geometry;
    std::vector<float> ideal;
    phy::ofdmModulate(built.tables, air, 0.1, ideal);
    const BandFiltered unlimited = filterBand(
        controlOfdmPeaks(
            built.tables, ideal,
            {.clip_ratio = pair.clip_ratio, .iterations = kClipPasses, .unit_data_gain = true}),
        taps);
    const std::size_t lead = unlimited.lead;
    const std::size_t lts = phy::kLtsSymbols * phy::symbolSamples(g);
    std::vector<float> limited = unlimited.samples;
    const std::array<SampleSpan, 1> references{{{.start = lead, .length = lts}}};
    const LimitOutcome outcome = limitEnvelope(
        limited, pair.limit * dataEnvelopeRms(limited, lead + lts, ideal.size() - lts), taps,
        references);
    const std::complex<double> d = dataGain(built.tables, limited, lead, ideal);
    const double limited_meter = meterDb(g, limited, lead);
    return {.meter_db = limited_meter,
            .meter_cost_db = meterDb(g, unlimited.samples, lead) - limited_meter,
            .error = ltsError(g, limited, lead, ideal, d),
            .data_gain_db =
                20.0 * std::log10(std::abs(d) /
                                  std::abs(dataGain(built.tables, unlimited.samples, lead, ideal))),
            .junction_cut = outcome.reference_samples_cut};
}

LtsReading worseOf(const LtsReading& a, const LtsReading& b) {
    return {.meter_db = std::min(a.meter_db, b.meter_db),
            .meter_cost_db = std::max(a.meter_cost_db, b.meter_cost_db),
            .error = {.symbol = std::max(a.error.symbol, b.error.symbol),
                      .mean = std::max(a.error.mean, b.error.mean),
                      .gain = std::max(a.error.gain, b.error.gain),
                      .shape = std::max(a.error.shape, b.error.shape)},
            .data_gain_db = std::min(a.data_gain_db, b.data_gain_db),
            .junction_cut = std::max(a.junction_cut, b.junction_cut)};
}

// The worst LtsReading over every OFDM rung at its held (C, L), on four design-length frames a rung
// (kFrameDataCells, the rung's own shape): Codex's matched-prefix air, the short fixture's 300
// bytes ("lts") then a second SplitMix64 stream, so the numbers pair with Codex's. A debug or
// sanitizer build reads the first frame of every rung.
LtsReading worstLtsReading(const phy::OfdmGeometry& g, std::span<const float> taps) {
    constexpr std::size_t kShortBytes = 300;
    const int frames = test::kMeasuringBuild ? 4 : 1;
    LtsReading worst{.meter_db = 1e9,
                     .meter_cost_db = 0.0,
                     .error = {.symbol = 0.0, .mean = 0.0, .gain = 0.0, .shape = 0.0},
                     .data_gain_db = 0.0,
                     .junction_cut = 0};
    for (const Rung& rung : kRungs) {
        const std::optional<OfdmClip> held = ofdmClip(g, rung.code);
        const std::optional<BuiltFrame> built = designFrame(g, rung.code);
        if (!held || !built) continue;
        std::uint64_t state = 0x6C7473;              // "lts"
        std::uint64_t tail = 0x6C74735F7461696CULL;  // "lts_tail"
        for (int seed = 0; seed < frames; ++seed) {
            std::vector<std::uint8_t> air = seededAir(kShortBytes, state);
            const std::vector<std::uint8_t> extra =
                seededAir(built->air.size() - kShortBytes, tail);
            air.insert(air.end(), extra.begin(), extra.end());
            worst = worseOf(
                worst, ltsReading(*built, air,
                                  {.clip_ratio = held->clip_ratio, .limit = held->limit}, taps));
        }
    }
    return worst;
}

}  // namespace

// The LTS pair after the final limit, which never corrects it below the PEP. What the band filter
// spills into it of the data's correction (3607 taps wideband at the 50 Hz transition, longer than
// a symbol) and the junction's cut are bounded on the noise meter's clean ratio of sums P/Q,
// sum(|z0|^2 + |z1|^2) / sum |z0 - z1|^2 (phy::readLts: the pair's difference is the noise, their
// sum the channel), at the consumer's margin (Mac): worst over every OFDM rung at its held (C, L)
// and four design-length frames (kFrameDataCells), at least the densest rung's AWGN 10 % point
// plus kLeakMarginDb, so the floor moves the meter's reading by no more than 0.4 dB at the highest
// SNR it serves. A common-mode change cancels in P/Q (Codex): the LTS's error against the data's
// own gain D, E, its gain and shape parts, are printed beside it, a diagnostic and not yet a gate
// (Mac). The clip rule's need model assumes the receiver equalizes at D (rx's gain tracking: the
// gain part is what a per-frame common gain removes); Codex's estimate-response check through the
// receiver's LTS + pilot fusion verifies it (tx.md, The clip ratio).
ULTRA_TEST(theFinalLimitLeavesTheLtsReading) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps =
            bandFilterTaps(ofdmBand(g, sync::ofdmChirp(g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        const LtsReading worst = worstLtsReading(g, *taps);
        const double required =
            test::awgnThresholdDb(g, test::kDensestOfdmRung, true).value_or(0.0) +
            test::kLeakMarginDb;
        std::printf(
            "fft %zu: LTS pair at 2592 cells, the meter's clean ratio %.1f dB worst (the "
            "limit costs it at most %.3f dB; required %.1f dB); %zu junction samples cut "
            "at most\n",
            g.fft_size, worst.meter_db, worst.meter_cost_db, required, worst.junction_cut);
        std::printf(
            "fft %zu: against the data's gain D (at worst %.2f dB under the unlimited "
            "frame's): E %.2f %% worst symbol, %.2f %% the pair's mean = gain %.2f %% + "
            "shape %.2f %% (worst each; diagnostic)\n",
            g.fft_size, worst.data_gain_db, 100.0 * worst.error.symbol, 100.0 * worst.error.mean,
            100.0 * worst.error.gain, 100.0 * worst.error.shape);
        CHECK(worst.meter_db >= required);
    }
}

}  // namespace ultra::tx
