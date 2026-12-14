#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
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

namespace ultra::tx {

namespace {

// How far the limiter's local peak read may sit from the transform's on the same samples
// (theLocalPeakReadMatchesTheTransform: 1.34e-5 wideband, 3.27e-5 at 500 Hz, measured).
constexpr double kPeakReadTolerance = 1e-3;

// The limiter's reported PEP ratio against the transform's reading of the very samples it
// returned: a limiter that reports success on audio it then mis-wrote fails here (Codex, f6d110b0).
void reportedMatchesTheAudio(double reported, double measured) {
    CHECK(std::isfinite(reported) && reported > 0.0);
    CHECK(std::isfinite(measured) && measured > 0.0);
    if (measured > 0.0) CHECK(std::abs(reported / measured - 1.0) <= kPeakReadTolerance);
}

// Every clip ratio at the grid's lowest limit (limitOnce raises it to the frame's lowest candidate,
// the first grid limit clearing its LTS peak): the hardest the limiter works on a pair the clip
// rule may pick.

std::vector<Pair> hardestPairs() {
    std::vector<Pair> out;
    out.reserve(kClipRatios.size());
    for (const double c : kClipRatios)
        out.push_back({.clip_ratio = c, .limit = kLimitRatios.front()});
    return out;
}

OfdmAirSettings airSettings(double peak, Pair pair, std::span<const float> taps) {
    return {.peak = peak,
            .control = {.clip_ratio = pair.clip_ratio,
                        .iterations = kClipPasses,
                        .unit_data_gain = true},
            .taps = taps,
            .final_limit = pair.limit};
}

// One frame limited at one pair: what the limiter did to it.
struct LimitReading {
    bool reached;
    int runs;
    double peak;      // over the level, as the limiter read it to stop (its local peak read)
    double air_peak;  // over the level, the transform's (printed:
                      // theLocalPeakReadMatchesTheTransform bounds the two reads' gap)
    double mask_dbc;
    double sdr_loss_db;
    std::size_t junction_cut;  // LTS samples cut to the level (where the data's head lifts them)
};

LimitReading limitOnce(const BuiltFrame& built, std::span<const float> reference, Pair pair,
                       std::span<const float> taps) {
    const phy::OfdmGeometry& g = built.tables.shape.geometry;
    const std::size_t lts = phy::kLtsSymbols * phy::symbolSamples(g);
    const std::vector<float> controlled = controlOfdmPeaks(
        built.tables, reference,
        {.clip_ratio = pair.clip_ratio, .iterations = kClipPasses, .unit_data_gain = true});
    BandFiltered frame = filterBand(controlled, taps);
    const double rms = dataEnvelopeRms(frame.samples, frame.lead + lts, controlled.size() - lts);
    // A limit under the LTS's own peak is no candidate (the clip rule's screen): the lowest that
    // clears it.
    const double lts_peak = ltsAlonePeak(controlled, lts, taps) / rms;
    double limit = pair.limit;
    for (const double candidate : kLimitRatios)
        if (limit < lts_peak && candidate >= lts_peak) limit = candidate;
    const double level = limit * rms;
    const auto sdr = [&](std::span<const float> audio) {
        const DataCellPowers p = dataCellPowers(built.tables, audio.subspan(frame.lead), reference);
        return 10.0 * std::log10(p.coherent / (p.total - p.coherent));
    };
    const double before = sdr(frame.samples);
    const std::array<SampleSpan, 1> references{{{.start = frame.lead, .length = lts}}};
    const LimitOutcome outcome = limitEnvelope(frame.samples, level, taps, references);
    reportedMatchesTheAudio(outcome.peak_over_level, envelopePeak(frame.samples) / level);
    return {.reached = outcome.reached,
            .runs = outcome.runs,
            .peak = outcome.peak_over_level,
            .air_peak = envelopePeak(frame.samples) / level,
            .mask_dbc = adjacentChannelDbc(frame.samples, g),
            .sdr_loss_db = before - sdr(frame.samples),
            .junction_cut = outcome.reference_samples_cut};
}

// The worst of many LimitReadings; each must have reached its level within kLimitTolerance, by
// the limiter's own stopping rule and read (envelope_limit.cpp: peak_over_level <= 1 + tolerance).
struct WorstLimit {
    int runs = 0;
    double peak = 0.0;
    double air_peak = 0.0;
    double mask_dbc = -200.0;
    double sdr_loss_db = 0.0;
    int junctions = 0;  // frames whose LTS was cut at the junction

    void add(const LimitReading& r) {
        CHECK(r.reached);
        CHECK(r.runs < kLimitRuns);
        CHECK(r.peak <= 1.0 + kLimitTolerance);
        junctions += r.junction_cut > 0 ? 1 : 0;
        runs = std::max(runs, r.runs);
        peak = std::max(peak, r.peak);
        air_peak = std::max(air_peak, r.air_peak);
        mask_dbc = std::max(mask_dbc, r.mask_dbc);
        sdr_loss_db = std::max(sdr_loss_db, r.sdr_loss_db);
    }
};

// The worst relative gap between the local peak read and the transform's on one payload's
// key-downs, a hard and a gentle clip, limited and not.
double localPeakError(const BuiltFrame& built, std::span<const std::uint8_t> air,
                      std::span<const float> taps) {
    double worst = 0.0;
    for (const double c : {1.2, 3.0}) {
        for (const double limit : {0.0, 1.8}) {
            const OfdmKeyDown key_down =
                ofdmKeyDown(built.tables, air, sync::ChirpOrder::UpDown,
                            airSettings(0.5, {.clip_ratio = c, .limit = limit}, taps));
            const double full = envelopePeak(key_down.samples);
            worst = std::max(worst, std::abs(localEnvelopePeak(key_down.samples) / full - 1.0));
        }
    }
    return worst;
}

// Members rendered and limited alone at one pair, and their plain overlap-added sum (no join
// pass), as assembleMembers lays them out.
struct Members {
    std::vector<OfdmFrameOnAir> frames;
    std::vector<float> summed;
};

Members renderMembers(const BuiltFrame& built, Pair pair, std::span<const float> taps,
                      std::size_t count, double peak) {
    Members out;
    std::uint64_t state = 0x6A6F696E;  // "join"
    for (std::size_t k = 0; k < count; ++k)
        out.frames.push_back(ofdmFrameOnAir(built.tables, seededAir(built.air.size(), state),
                                            airSettings(peak, pair, taps)));
    std::size_t at = out.frames.front().frame_start;
    for (const OfdmFrameOnAir& member : out.frames) {
        const std::size_t first = at - member.frame_start;
        out.summed.resize(std::max(out.summed.size(), first + member.samples.size()), 0.0F);
        for (std::size_t n = 0; n < member.samples.size(); ++n)
            out.summed[first + n] += member.samples[n];
        at += member.frame_samples;
    }
    return out;
}

// A burst of `count` members at one pair, joined: its PEP over the level before and after the
// join pass, and its neighbours. The join must reach and keep every member and every sample.
struct JoinReading {
    double before;
    double after;
    double mask_dbc;
};

JoinReading joinOnce(const BuiltFrame& built, Pair pair, std::span<const float> taps,
                     std::size_t count, double peak) {
    const Members members = renderMembers(built, pair, taps, count, peak);
    const OfdmMembers burst = assembleMembers(members.frames, peak, taps);
    CHECK(burst.join.reached);
    CHECK(burst.frame_starts.size() == count);
    CHECK(burst.samples.size() == members.summed.size());
    reportedMatchesTheAudio(burst.join.peak_over_level, envelopePeak(burst.samples) / peak);
    return {.before = envelopePeak(members.summed) / peak,
            .after = envelopePeak(burst.samples) / peak,
            .mask_dbc = adjacentChannelDbc(burst.samples, built.tables.shape.geometry)};
}

}  // namespace

// The final limit (ofdm_air.hpp, limitEnvelope), on seeded frames of every modulation, at every
// clip ratio's lowest candidate limit (the hardest the limiter works), both geometries: every one
// reaches its level within kLimitTolerance in fewer than kLimitRuns runs. The worst frame's mask is
// the tail diagnostic, printed, not bounded: these pairs are no picks (no row of either table holds
// L 1.0), and the requirement is the held picks' power average (test_mask_ensemble.cpp; wide L 1.0
// reads -46.7 dBc on one frame at T 100). The junction case (Mac): frames whose data head lifts
// the LTS's last samples over the level, a cut of a few samples inside the filter's main lobe
// that the ratio step lowered only 1.016 -> 1.011 over all 16 runs; the references' secant step
// reaches it. At CP 128 and wide T 100 no wideband frame here is cut; the 500 Hz sweep is (QAM32
// seed 1 at C 1.2: 17 samples), and is required to be, so the secant path stays exercised. Its
// in-band cost is printed, not bounded: the rule prices it (ClipEffect is read after the limit).
// A debug or sanitizer build limits seed 1 alone: every modulation and pair, the junction case too.
ULTRA_TEST(theFinalLimitHoldsThePepInsideTheBand) {
    const std::uint64_t seeds = test::kMeasuringBuild ? 3 : 1;
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps =
            bandFilterTaps(ofdmBand(g, sync::ofdmChirp(g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        WorstLimit worst;
        for (const Modulation m : {Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16,
                                   Modulation::Qam32, Modulation::Qam64}) {
            const BuiltFrame built = builtFrame(g, m);
            for (std::uint64_t seed = 1; seed <= seeds; ++seed) {
                std::uint64_t state = seed;
                std::vector<float> reference;
                phy::ofdmModulate(built.tables, seededAir(built.air.size(), state), 0.1, reference);
                for (const Pair& pair : hardestPairs())
                    worst.add(limitOnce(built, reference, pair, *taps));
            }
        }
        std::printf(
            "fft %zu: runs at most %d, PEP at most %.4f x the level (%.4f on the transform), "
            "frame alone %.1f dBc (tail), SDR loss at most %.2f dB, %d frames cut at the "
            "junction\n",
            g.fft_size, worst.runs, worst.peak, worst.air_peak, worst.mask_dbc, worst.sdr_loss_db,
            worst.junctions);
        if (g == phy::kNarrowOfdm) CHECK(worst.junctions > 0);
    }
}

// The local peak read limitEnvelope's runs use (localEnvelopePeak) against the full transform's
// (envelopePeak), on seeded key-downs of every modulation, a hard and a gentle clip, limited and
// not, both geometries: never more than 1e-3 apart, relative. Measured: printed. A debug or
// sanitizer build reads seed 1 alone.
ULTRA_TEST(theLocalPeakReadMatchesTheTransform) {
    const std::uint64_t seeds = test::kMeasuringBuild ? 2 : 1;
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps =
            bandFilterTaps(ofdmBand(g, sync::ofdmChirp(g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        double worst = 0.0;
        for (const Modulation m : {Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16,
                                   Modulation::Qam32, Modulation::Qam64}) {
            const BuiltFrame built = builtFrame(g, m);
            for (std::uint64_t seed = 1; seed <= seeds; ++seed) {
                std::uint64_t state = seed;
                worst = std::max(worst,
                                 localPeakError(built, seededAir(built.air.size(), state), *taps));
            }
        }
        std::printf("fft %zu: local peak read within %.2e of the transform's\n", g.fft_size, worst);
        CHECK(worst <= kPeakReadTolerance);
    }
}

// The mask's meter (adjacentChannelDbc) on tones: one inside a neighbour reads about 0 dBc (the
// whole power there), one in band far under the mask, one just inside the 500 Hz channel's skirt
// (1225 Hz: inside the channel's 50 Hz skirt, outside its neighbour) no neighbour at all.
ULTRA_TEST(theMaskMetersSpecsNeighbours) {
    const auto tone = [](double hz) {
        // Under a Blackman-Harris window, so its own sidelobes (-92 dB) stay out of the neighbours.
        std::vector<float> audio(48000);
        const auto length = static_cast<double>(audio.size());
        for (std::size_t n = 0; n < audio.size(); ++n) {
            const double x = 2.0 * std::numbers::pi * static_cast<double>(n) / length;
            const double window = 0.35875 - 0.48829 * std::cos(x) + 0.14128 * std::cos(2.0 * x) -
                                  0.01168 * std::cos(3.0 * x);
            audio[n] =
                static_cast<float>(window * std::sin(2.0 * std::numbers::pi * hz *
                                                     static_cast<double>(n) / kSampleRateHz));
        }
        return audio;
    };
    CHECK(adjacentChannelDbc(tone(1000.0), phy::kNarrowOfdm) > -0.1);
    CHECK(adjacentChannelDbc(tone(2000.0), phy::kNarrowOfdm) > -0.1);
    CHECK(adjacentChannelDbc(tone(1500.0), phy::kNarrowOfdm) < kMaskDbc - kMaskMarginDb);
    CHECK(adjacentChannelDbc(tone(1225.0), phy::kNarrowOfdm) < kMaskDbc - kMaskMarginDb);
    CHECK(adjacentChannelDbc(tone(3500.0), phy::kWideOfdm) > -0.1);
    CHECK(adjacentChannelDbc(tone(1500.0), phy::kWideOfdm) < kMaskDbc - kMaskMarginDb);
}

// The emission mask: a key-down, chirp and clipped frame together, keeps both neighbour channels
// 40 dB down, on both geometries and every modulation. Measured: -43.2 dBc worst at 500 Hz,
// -57.8 wideband (tools/ofdm_peak_probe); the band widened by the chirp's ramps read -30.1.
ULTRA_TEST(aKeyDownKeepsBothNeighboursFortyDbDown) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps =
            bandFilterTaps(ofdmBand(g, sync::ofdmChirp(g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        for (const Modulation m : {Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16,
                                   Modulation::Qam32, Modulation::Qam64}) {
            const BuiltFrame frame = builtFrame(g, m);
            const OfdmKeyDown key_down =
                ofdmKeyDown(frame.tables, frame.air, sync::ChirpOrder::UpDown,
                            {.peak = 0.5, .control = kClip, .taps = *taps});
            CHECK(adjacentChannelDbc(key_down.samples, g) <= kMaskDbc);
        }
    }
}

// A burst's members, each rendered and limited alone, assembled (assembleMembers): four seeded
// members of every modulation at the hardest pairs and a gentle one, both geometries. Before the
// join pass a join can pass the PEP (printed); after it the join pass reached the PEP by its own
// stopping rule (joinOnce: join.reached). Its mask is printed, not bounded: one 4-member burst at
// a pair no table holds (wide L 1.3) is the tail; the burst-averaged mask is judged on M5's
// ensemble.
ULTRA_TEST(aBurstsJoinsStayAtThePep) {
    constexpr double kPep = 0.5;
    constexpr std::size_t kMembers = 4;
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps =
            bandFilterTaps(ofdmBand(g, sync::ofdmChirp(g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        JoinReading worst{.before = 0.0, .after = 0.0, .mask_dbc = -200.0};
        for (const Modulation m : {Modulation::Qpsk, Modulation::Qam16, Modulation::Qam64}) {
            const BuiltFrame built = builtFrame(g, m);
            for (const Pair pair : {Pair{.clip_ratio = kClipRatios.front(), .limit = 1.3},
                                    Pair{.clip_ratio = 2.0, .limit = 2.2}}) {
                const JoinReading r = joinOnce(built, pair, *taps, kMembers, kPep);
                worst = {.before = std::max(worst.before, r.before),
                         .after = std::max(worst.after, r.after),
                         .mask_dbc = std::max(worst.mask_dbc, r.mask_dbc)};
            }
        }
        std::printf(
            "fft %zu: %zu-member bursts, PEP at most %.4f x before the join pass, %.4f "
            "after, %.1f dBc (tail)\n",
            g.fft_size, kMembers, worst.before, worst.after, worst.mask_dbc);
    }
}

}  // namespace ultra::tx
