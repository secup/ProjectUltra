#include <algorithm>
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
#include "dsp/analytic.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_level.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

// tx.md, built exactly before the filter: the LTS pair untouched, every data symbol's CP its
// body's end, sample for sample, on both geometries.
ULTRA_TEST(peakControlLeavesTheLtsAndKeepsEveryCpCyclic) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const BuiltFrame frame = builtFrame(g, Modulation::Qam16);
        const std::vector<float> out = controlOfdmPeaks(frame.tables, frame.samples, kClip);
        CHECK(out.size() == frame.samples.size());
        const std::size_t symbol = phy::symbolSamples(g);
        bool lts_same = true;
        for (std::size_t n = 0; n < phy::kLtsSymbols * symbol; ++n)
            lts_same = lts_same && out[n] == frame.samples[n];
        CHECK(lts_same);
        bool cyclic = true;
        bool changed = false;
        for (std::size_t s = phy::kLtsSymbols; s * symbol < out.size(); ++s) {
            const std::size_t start = s * symbol;
            for (std::size_t n = 0; n < g.cp_samples; ++n)
                cyclic = cyclic && out[start + n] == out[start + g.fft_size + n];
            changed = changed || out[start + g.cp_samples] != frame.samples[start + g.cp_samples];
        }
        CHECK(cyclic);
        CHECK(changed);  // the clip acted, so the checks above are not of an untouched frame
    }
}

// One data symbol of `out` against phy's: its cells' projection on what was sent is 1 (one gain per
// symbol: tx.md).
namespace {

void checkSymbolGain(const BuiltFrame& frame, const std::vector<float>& out, std::size_t d) {
    const phy::OfdmGeometry& g = frame.tables.shape.geometry;
    const auto x = symbolCells(g, frame.samples, phy::kLtsSymbols + d);
    const auto y = symbolCells(g, out, phy::kLtsSymbols + d);
    std::complex<double> cross;
    double power = 0.0;
    for (std::size_t c = 0; c < g.carriers; ++c) {
        const std::complex<double> xc(x[c].real(), x[c].imag());
        cross += std::complex<double>(y[c].real(), y[c].imag()) * std::conj(xc);
        power += std::norm(xc);
    }
    CHECK(std::abs(cross / power - 1.0) < 1e-4);
}

}  // namespace

// The pilots are clipped with the data, and rx reads the data's gain on them: over a frame the
// pilots' coherent gain is the data's, so an estimate made on one equalizes the other.
ULTRA_TEST(peakControlRestoresEachSymbolsGainAndMovesPilotsAsData) {
    const BuiltFrame frame = builtFrame(phy::kWideOfdm, Modulation::Qpsk);
    const std::vector<float> out = controlOfdmPeaks(frame.tables, frame.samples, kClip);
    for (std::size_t d = 0, symbols = phy::dataSymbols(frame.tables.shape); d < symbols; ++d)
        checkSymbolGain(frame, out, d);
    const phy::OfdmGeometry& g = frame.tables.shape.geometry;
    std::complex<double> cross;
    double power = 0.0;
    for (std::size_t d = 0, symbols = phy::dataSymbols(frame.tables.shape); d < symbols; ++d) {
        const auto x = symbolCells(g, frame.samples, phy::kLtsSymbols + d);
        const auto y = symbolCells(g, out, phy::kLtsSymbols + d);
        for (std::size_t c = 0; c < g.carriers; ++c) {
            if (frame.tables.roles[d * g.carriers + c] != phy::kPilotCell) continue;
            const std::complex<double> xc(x[c].real(), x[c].imag());
            cross += std::complex<double>(y[c].real(), y[c].imag()) * std::conj(xc);
            power += std::norm(xc);
        }
    }
    CHECK(power > 0.0);
    std::printf("pilots' coherent gain %.5f\n", std::abs(cross / power));
    CHECK(std::abs(cross / power - 1.0) < 0.02);
}

// The key-down's analytic peak is the PEP, across both joins; the chirp's plateau sits there too,
// within the filter's ripple.
ULTRA_TEST(aKeyDownPeaksAtThePepWithItsChirp) {
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const BuiltFrame frame = builtFrame(g, Modulation::Qam16);
    const std::optional<std::vector<float>> taps = bandFilterTaps(ofdmBand(g, sync::ofdmChirp(g)));
    CHECK(taps.has_value());
    if (!taps) return;
    constexpr double kPep = 0.5;
    for (const sync::ChirpOrder order : {sync::ChirpOrder::UpDown, sync::ChirpOrder::DownUp}) {
        const OfdmKeyDown key_down = ofdmKeyDown(frame.tables, frame.air, order,
                                                 {.peak = kPep, .control = kClip, .taps = *taps});
        CHECK_NEAR(envelopePeak(key_down.samples), kPep, 1e-6);
        CHECK(key_down.frame_start > key_down.chirp_start);
        CHECK(key_down.frame_samples == frame.samples.size());
        CHECK_NEAR(key_down.chirp_amplitude, 1.0, 0.01);
    }
}

// Codex on e094c995: no pass is no change, bit for bit, so `changed` above means the clip acted.
ULTRA_TEST(zeroPassesReturnTheFrameExactly) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const BuiltFrame frame = builtFrame(g, Modulation::Qam16);
        const OfdmPeakControl off{.clip_ratio = 1.4, .iterations = 0, .unit_gain = true};
        CHECK(controlOfdmPeaks(frame.tables, frame.samples, off) == frame.samples);
    }
}

namespace {

// A stretch of real audio: `length` samples from `from`.
struct Stretch {
    const std::vector<float>* audio;
    std::size_t from;
    std::size_t length;
};

// The normalised correlation of stretch a against b shifted by `lag` samples.
double correlation(const Stretch& a, const Stretch& b, std::ptrdiff_t lag) {
    double ab = 0.0;
    double aa = 0.0;
    double bb = 0.0;
    for (std::size_t n = 0; n < a.length; ++n) {
        const auto x = static_cast<double>((*a.audio)[a.from + n]);
        const auto y = static_cast<double>(
            (*b.audio)[static_cast<std::size_t>(static_cast<std::ptrdiff_t>(b.from + n) + lag)]);
        ab += x * y;
        aa += x * x;
        bb += y * y;
    }
    return ab / std::sqrt(aa * bb);
}

// The key-down's analytic signal as rx makes it (its filter, rx/robust_receiver.cpp), and the
// filter's delay: the first sweep starts at chirp_start + delay.
struct Heard {
    std::vector<dsp::Complex> analytic;
    std::size_t delay;
};

Heard heard(const std::vector<float>& audio) {
    dsp::AnalyticFilter filter({.transition_hz = 100.0, .stopband_db = 60.0}, kSampleRateHz);
    std::vector<float> padded(audio);
    padded.resize(audio.size() + filter.delaySamples());
    Heard out{.analytic = std::vector<dsp::Complex>(padded.size()), .delay = filter.delaySamples()};
    filter.process(padded, out.analytic);
    return out;
}

// The chirp as sync measures it, at its true place through rx's analytic filter, against the
// plateau tx reports and against the PEP itself.
// `under_db`: how far under its constant a final limit may leave it (the limit's PEP tolerance: the
// limited job's PEP may sit up to kLimitTolerance over the level, and G then lowers the chirp).
void checkChirpLevel(const phy::OfdmGeometry& g, sync::ChirpOrder order,
                     const OfdmKeyDown& key_down, const Heard& rx, double under_db = 0.0) {
    constexpr double kPep = 0.5;
    // Its power at
    // the plateau the metadata reports, within the two filters' ripple (0.1 % each in
    // amplitude: 0.4 % in power).
    const double plateau = key_down.chirp_amplitude * kPep;
    const double power =
        sync::chirpPower(rx.analytic,
                         {.start = static_cast<double>(key_down.chirp_start + rx.delay),
                          .cfo_hz = 0.0,
                          .order = order},
                         sync::ofdmChirp(g), 0.0);
    CHECK_NEAR(power / (plateau * plateau), 1.0, 4e-3);
    // Codex on 862073ab: the chirp's level against the PEP itself, not only against the reported
    // plateau. The chirp sets the key-down's peak (its own filtered overshoot where each sweep
    // ramps), so its plateau sits a per-geometry constant under the PEP, whatever the payload. In
    // dB, TX alone (the reported plateau, from the 4x reading) and through rx's analytic filter
    // (sync's meter) apart.
    const double tx_db = 20.0 * std::log10(key_down.chirp_amplitude);
    const double heard_db = 10.0 * std::log10(power / (kPep * kPep));
    // Deterministic, no noise: -0.0075 dB wideband, -0.227 dB at 500 Hz, where the band stops at
    // the sweep's ends and the filtered sweep overshoots 2.6 % at its ramps (-0.107 dB, 1.2 %, at
    // the 100 Hz transition before the band rule took 50 Hz). The channel SNR reads that much low
    // there, uncorrected (SPEC, One SNR scale; tx.md, sync.md): widening the band for the ramps
    // broke the adjacent-channel mask (test_ofdm_mask.cpp).
    const double expected_db = g == phy::kNarrowOfdm ? -0.227 : -0.0075;
    CHECK_NEAR(tx_db, expected_db - under_db / 2.0, 0.005 + under_db / 2.0);
    CHECK_NEAR(heard_db, expected_db - under_db / 2.0, 0.005 + under_db / 2.0);
}

void checkLayout(const phy::OfdmGeometry& g, sync::ChirpOrder order,
                 const std::vector<float>& taps) {
    constexpr double kPep = 0.5;
    const BuiltFrame frame = builtFrame(g, Modulation::Qam16);
    const OfdmAirSettings settings{.peak = kPep, .control = kClip, .taps = taps};
    const OfdmKeyDown key_down = ofdmKeyDown(frame.tables, frame.air, order, settings);
    // Exact metadata: the filter's half length, then 1.2 s (2.2 s at 500 Hz) of chirp, its gap
    // after each sweep included, then the frame, then the filter's tail.
    const std::size_t half = taps.size() / 2;
    const std::size_t chirp = g == phy::kNarrowOfdm ? 105600 : 57600;
    CHECK(sync::dualChirp(sync::ofdmChirp(g), 1.0, order).size() == chirp);
    CHECK(key_down.chirp_start == half);
    CHECK(key_down.frame_start == half + chirp);
    CHECK(key_down.frame_samples == frame.samples.size());
    CHECK(key_down.samples.size() == key_down.frame_start + key_down.frame_samples + half);
    // The waveform where the metadata says: the frame alone on the air, the same frame, matches
    // the key-down's frame sample for sample (the chirp's tail ~60 dB down aside) and not a
    // sample either side.
    const OfdmFrameOnAir alone = ofdmFrameOnAir(frame.tables, frame.air, settings);
    const std::size_t length = key_down.frame_samples - 2;
    const Stretch on_key_down{&key_down.samples, key_down.frame_start + 1, length};
    const Stretch on_its_own{&alone.samples, alone.frame_start + 1, length};
    CHECK(correlation(on_key_down, on_its_own, 0) > 0.99999);
    CHECK(correlation(on_key_down, on_its_own, -1) < 0.999);
    CHECK(correlation(on_key_down, on_its_own, 1) < 0.999);
    const Heard rx = heard(key_down.samples);
    checkChirpLevel(g, order, key_down, rx);
    // The PEP read independently: rx's analytic envelope at the sample rate, never above the
    // 4-times-oversampled reading G was set from, and within the sample grid's loss of it.
    double largest = 0.0;
    for (const dsp::Complex& z : rx.analytic)
        largest = std::max(largest, static_cast<double>(std::abs(z)));
    CHECK(largest <= kPep * (1.0 + 2e-3));
    CHECK(largest >= kPep * 0.97);
}

// Whether this build reads `order` at `rung`: a measuring build reads both orders, a debug or
// sanitizer one alternates them by rung (odd rungs DownUp).
bool readsOrder(RungCode rung, sync::ChirpOrder order) {
    return test::kMeasuringBuild || (order == sync::ChirpOrder::DownUp) == (rung.value % 2 == 1);
}

}  // namespace

// Codex on 1c5d18a3: the chirp under the final limit, every OFDM rung at its held (C, L) (its own
// payload, single- and multi-run limits among them), both geometries and orders, keeps the level
// the filter alone gives it: the limit never cuts it, and tx places it by its filtered crest. A
// debug or sanitizer build reads each rung in one order, alternating, so both orders and every
// held (C, L) still run.
ULTRA_TEST(theFinalLimitLeavesTheChirpsLevel) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps =
            bandFilterTaps(ofdmBand(g, sync::ofdmChirp(g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        for (const Rung& rung : kRungs) {
            const std::optional<OfdmClip> held = ofdmClip(g, rung.code);
            const std::optional<BuiltFrame> frame = designFrame(g, rung.code);
            if (!held || !frame) continue;
            std::vector<std::uint8_t> air(frame->air.size());
            std::uint64_t state = 0x6368697270ULL + rung.code.value;  // "chirp"
            for (std::uint8_t& byte : air)
                byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56U);
            for (const sync::ChirpOrder order :
                 {sync::ChirpOrder::UpDown, sync::ChirpOrder::DownUp}) {
                if (!readsOrder(rung.code, order)) continue;
                const OfdmKeyDown key_down =
                    ofdmKeyDown(frame->tables, air, order,
                                {.peak = 0.5,
                                 .control = {.clip_ratio = held->clip_ratio,
                                             .iterations = kClipPasses,
                                             .unit_gain = true},
                                 .taps = *taps,
                                 .final_limit = held->limit});
                checkChirpLevel(g, order, key_down, heard(key_down.samples),
                                20.0 * std::log10(1.0 + kLimitTolerance));
            }
        }
    }
}

// Codex on e094c995: where the chirp and the frame lie, checked exactly in the metadata and on the
// waveform, and the chirp's level as sync reads it; both geometries, both orders.
ULTRA_TEST(aKeyDownLaysOutItsChirpAndFrameExactly) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps =
            bandFilterTaps(ofdmBand(g, sync::ofdmChirp(g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        for (const sync::ChirpOrder order : {sync::ChirpOrder::UpDown, sync::ChirpOrder::DownUp})
            checkLayout(g, order, *taps);
    }
}

}  // namespace ultra::tx
