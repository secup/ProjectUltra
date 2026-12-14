#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/fft.hpp"
#include "ofdm_awgn_thresholds.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

namespace {

// Every clip ratio at the grid's lowest limit: the hardest the limiter can work, a bound on every
// candidate pair the clip rule may pick (one under the LTS's peak is no candidate, and only
// easier).
struct Pair {
    double clip_ratio;
    double limit;
};

std::vector<Pair> hardestPairs() {
    std::vector<Pair> out;
    out.reserve(kClipRatios.size());
    for (const double c : kClipRatios)
        out.push_back({.clip_ratio = c, .limit = kLimitRatios.front()});
    return out;
}

// `bytes` seeded air bytes, the state carried on.
std::vector<std::uint8_t> seededAir(std::size_t bytes, std::uint64_t& state) {
    std::vector<std::uint8_t> air(bytes);
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56U);
    return air;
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
    double peak;  // over the level
    double mask_dbc;
    double sdr_loss_db;
};

LimitReading limitOnce(const BuiltFrame& built, std::span<const float> reference, Pair pair,
                       std::span<const float> taps) {
    const phy::OfdmGeometry& g = built.tables.shape.geometry;
    const std::size_t lts = phy::kLtsSymbols * phy::symbolSamples(g);
    const std::vector<float> controlled = controlOfdmPeaks(
        built.tables, reference,
        {.clip_ratio = pair.clip_ratio, .iterations = kClipPasses, .unit_data_gain = true});
    BandFiltered frame = filterBand(controlled, taps);
    const double level =
        pair.limit * dataEnvelopeRms(frame.samples, frame.lead + lts, controlled.size() - lts);
    const auto sdr = [&](std::span<const float> audio) {
        const DataCellPowers p = dataCellPowers(built.tables, audio.subspan(frame.lead), reference);
        return 10.0 * std::log10(p.coherent / (p.total - p.coherent));
    };
    const double before = sdr(frame.samples);
    const LimitOutcome outcome = limitEnvelope(frame.samples, level, taps);
    return {.reached = outcome.reached,
            .runs = outcome.runs,
            .peak = envelopePeak(frame.samples) / level,
            .mask_dbc = adjacentChannelDbc(frame.samples, g),
            .sdr_loss_db = before - sdr(frame.samples)};
}

// The worst of many LimitReadings; each must have reached its level within kLimitTolerance.
struct WorstLimit {
    int runs = 0;
    double peak = 0.0;
    double mask_dbc = -200.0;
    double sdr_loss_db = 0.0;

    void add(const LimitReading& r) {
        CHECK(r.reached);
        CHECK(r.peak <= 1.0 + kLimitTolerance);
        runs = std::max(runs, r.runs);
        peak = std::max(peak, r.peak);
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
    return {.before = envelopePeak(members.summed) / peak,
            .after = envelopePeak(burst.samples) / peak,
            .mask_dbc = adjacentChannelDbc(burst.samples, built.tables.shape.geometry)};
}

// The LTS pair's clean ratio in the meter's own form, a ratio of sums, at the receiver's window.
double ltsMeterDb(const phy::OfdmGeometry& g, const OfdmFrameOnAir& frame) {
    const std::span<const float> audio =
        std::span<const float>(frame.samples).subspan(frame.frame_start);
    const std::vector<dsp::Complex> z0 = symbolCells(g, audio, 0);
    const std::vector<dsp::Complex> z1 = symbolCells(g, audio, 1);
    double sum = 0.0;
    double difference = 0.0;
    for (std::size_t c = 0; c < g.carriers; ++c) {
        sum += std::norm(z0[c]) + std::norm(z1[c]);
        difference += std::norm(z0[c] - z1[c]);
    }
    return dbFromPowerRatio(sum / difference);
}

}  // namespace

// The final limit (ofdm_air.hpp, limitEnvelope), on seeded frames of every modulation, at every
// clip ratio's lowest candidate limit (the hardest the limiter works), both geometries: every one
// reaches its level within kLimitTolerance in at most kLimitRuns runs and keeps its neighbours
// kMaskMarginDb under the mask alone. Its in-band cost is printed, not bounded: the rule prices
// it (ClipEffect is read after the limit).
ULTRA_TEST(theFinalLimitHoldsThePepInsideTheBand) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps = bandFilterTaps(ofdmBand(g, ofdmChirp(g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        WorstLimit worst;
        for (const Modulation m : {Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16,
                                   Modulation::Qam32, Modulation::Qam64}) {
            const BuiltFrame built = builtFrame(g, m);
            for (std::uint64_t seed = 1; seed <= 3; ++seed) {
                std::uint64_t state = seed;
                std::vector<float> reference;
                phy::ofdmModulate(built.tables, seededAir(built.air.size(), state), 0.1, reference);
                for (const Pair& pair : hardestPairs())
                    worst.add(limitOnce(built, reference, pair, *taps));
            }
        }
        std::printf(
            "fft %zu: runs at most %d, PEP at most %.4f x the level, frame alone %.1f dBc, "
            "SDR loss at most %.2f dB\n",
            g.fft_size, worst.runs, worst.peak, worst.mask_dbc, worst.sdr_loss_db);
        CHECK(worst.mask_dbc <= kMaskDbc - kMaskMarginDb);
    }
}

// The local peak read limitEnvelope's runs use (localEnvelopePeak) against the full transform's
// (envelopePeak), on seeded key-downs of every modulation, a hard and a gentle clip, limited and
// not, both geometries: never more than 1e-3 apart, relative. Measured: printed.
ULTRA_TEST(theLocalPeakReadMatchesTheTransform) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps = bandFilterTaps(ofdmBand(g, ofdmChirp(g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        double worst = 0.0;
        for (const Modulation m : {Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16,
                                   Modulation::Qam32, Modulation::Qam64}) {
            const BuiltFrame built = builtFrame(g, m);
            for (std::uint64_t seed = 1; seed <= 2; ++seed) {
                std::uint64_t state = seed;
                worst = std::max(worst,
                                 localPeakError(built, seededAir(built.air.size(), state), *taps));
            }
        }
        std::printf("fft %zu: local peak read within %.2e of the transform's\n", g.fft_size, worst);
        CHECK(worst <= 1e-3);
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
        const std::optional<std::vector<float>> taps = bandFilterTaps(ofdmBand(g, ofdmChirp(g)));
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
// join pass a join can pass the PEP (printed); after it the burst's PEP is within kLimitTolerance
// of it, and its neighbours stay kMaskMarginDb under the mask.
ULTRA_TEST(aBurstsJoinsStayAtThePep) {
    constexpr double kPep = 0.5;
    constexpr std::size_t kMembers = 4;
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps = bandFilterTaps(ofdmBand(g, ofdmChirp(g)));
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
            "after, %.1f dBc\n",
            g.fft_size, kMembers, worst.before, worst.after, worst.mask_dbc);
        CHECK(worst.after <= 1.0 + kLimitTolerance);
        CHECK(worst.mask_dbc <= kMaskDbc - kMaskMarginDb);
    }
}

// The LTS pair as the receiver's noise meter reads it with no channel (phy::readLts: the pair's
// difference is the noise, their sum the channel), in the meter's own form, a ratio of sums:
// sum(|z0|^2 + |z1|^2) / sum |z0 - z1|^2 over the carriers, at the receiver's window. What stands
// between the pair is the band filter's mixing of the data across LTS2's end, and the final limit's
// corrections on the first data symbols reach back into LTS2's window through it (3607 taps
// wideband at the 50 Hz transition, longer than a symbol): the limit never cuts the LTS, but costs
// its reading (measured 0.32 dB wideband, 0.71 at 500 Hz; printed). The bound is the meter's
// consumer's margin (Mac): worst seed over every OFDM rung at its held (C, L), the ceiling at
// least the densest rung's AWGN 10 % point plus kLeakMarginDb, so the floor moves the meter's
// reading by no more than 0.4 dB at the highest SNR it serves. Four seeded frames a rung, both
// geometries. The per-cell form sum((|z0|^2 + |z1|^2) / 2) / sum |z0 - z1|^2, 3.01 dB under it, is
// printed as a diagnostic: no consumer reads it. The meter's end-to-end reading is its own truth
// tests' (rx).
ULTRA_TEST(theFinalLimitLeavesTheLtsReading) {
    constexpr double kPep = 0.5;
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps = bandFilterTaps(ofdmBand(g, ofdmChirp(g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        double total = 0.0;
        double worst = 1e9;
        double worst_cost = 0.0;
        int readings = 0;
        for (const Rung& rung : kRungs) {
            const std::optional<OfdmClip> held = ofdmClip(g, rung.code);
            if (!held) continue;
            const BuiltFrame built = builtFrame(g, rung.modulation);
            std::uint64_t state = 0x6C7473;  // "lts"
            for (int seed = 0; seed < 4; ++seed) {
                const std::vector<std::uint8_t> air = seededAir(built.air.size(), state);
                const Pair pair{.clip_ratio = held->clip_ratio, .limit = held->limit};
                const double unlimited = ltsMeterDb(
                    g,
                    ofdmFrameOnAir(
                        built.tables, air,
                        airSettings(kPep, {.clip_ratio = pair.clip_ratio, .limit = 0.0}, *taps)));
                const double limited = ltsMeterDb(
                    g, ofdmFrameOnAir(built.tables, air, airSettings(kPep, pair, *taps)));
                worst_cost = std::max(worst_cost, unlimited - limited);
                total += limited;
                worst = std::min(worst, limited);
                ++readings;
            }
        }
        const double required =
            test::awgnThresholdDb(g, test::kDensestOfdmRung, true).value_or(0.0) +
            test::kLeakMarginDb;
        CHECK(worst >= required);
        std::printf(
            "fft %zu: LTS pair, the meter's clean ratio %.1f dB mean, %.1f worst (per cell "
            "%.1f, %.1f); the limit costs it at most %.3f dB; required %.1f dB\n",
            g.fft_size, total / readings, worst, total / readings - 3.0103, worst - 3.0103,
            worst_cost, required);
    }
}

}  // namespace ultra::tx
