#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "ofdm_awgn_thresholds.hpp"
#include "phy/constellation.hpp"
#include "phy/ofdm.hpp"
#include "sync/burst_places.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_air.hpp"
#include "workers.hpp"

namespace ultra::tx {

namespace {

// The densest `rows` OFDM rungs' thresholds on `g`, from their AWGN 50 % points (phy's measured
// thresholds), densest first.
std::vector<RungThreshold> thresholdsOf(const phy::OfdmGeometry& g, std::size_t rows) {
    std::vector<RungThreshold> thresholds;
    thresholds.reserve(rows);
    for (std::size_t row = 0; row < rows; ++row) {
        const test::AwgnThresholds& t =
            test::kOfdmAwgnThresholds[test::kOfdmAwgnThresholds.size() - 1 - row];
        const phy::Constellation constellation =
            phy::constellationOf(rungOfCode({t.rung})->modulation);
        const double es_n0_db = g == phy::kNarrowOfdm ? t.narrow_50_db : t.wide_50_db;
        thresholds.push_back(
            {.rung = {t.rung},
             .information = phy::bicmInformation(constellation, std::pow(10.0, es_n0_db / 10.0)) /
                            static_cast<double>(constellation.bits)});
    }
    return thresholds;
}

// Every (rung, T) measured on the job's workers (each is independent; serially the Release tables
// take minutes), so the rule then reads them all from the cache.
void measureAll(const phy::OfdmGeometry& g, const std::vector<RungThreshold>& thresholds) {
    const std::size_t transitions = kOfdmBandTransitionsHz.size();
    test::parallelFor(thresholds.size() * transitions, [&](std::size_t i) {
        (void)clipEffects(g, thresholds[i / transitions].rung,
                          kOfdmBandTransitionsHz[i % transitions]);
    });
}

// Every candidate pair (each rung, transition and measuring frame), limited with its references
// untouched, ends within kLimitTolerance of its PEP: the radio sees the PEP, so the bound is
// asserted across the table's candidates, and how many end over it (reached false) is printed.
void candidatesReachThePep(const phy::OfdmGeometry& g, const std::vector<RungThreshold>& thresholds,
                           const char* name) {
    std::size_t candidates = 0;
    std::size_t over = 0;
    double worst = 0.0;
    for (const RungThreshold& threshold : thresholds) {
        for (const double t : kOfdmBandTransitionsHz) {
            for (const ClipEffect& effect : clipEffects(g, threshold.rung, t)) {
                ++candidates;
                over += effect.peak_over_level > 1.0 + kLimitTolerance ? 1 : 0;
                worst = std::max(worst, effect.peak_over_level);
            }
        }
    }
    std::printf("%s: %zu candidates, %zu over the PEP tolerance, worst PEP %.5f x the level\n",
                name, candidates, over, worst);
    CHECK(over == 0);
}

// The held transition qualifies (every rung within kBandRegretLimitDb of its best T) and its
// summed regret is within kPickToleranceDb a rung of the least.
bool bandKept(const phy::OfdmGeometry& g, const BandChoice& band, const char* name,
              std::size_t rungs) {
    const double held_t = ofdmBandTransitionHz(g);
    std::printf("%s held T %.0f Hz: %zu taps\n", name, held_t,
                bandFilterTaps(ofdmBand(g, sync::ofdmChirp(g), held_t))
                    .value_or(std::vector<float>{})
                    .size());
    double least_sum = std::numeric_limits<double>::infinity();
    std::size_t held = kOfdmBandTransitionsHz.size();
    for (std::size_t b = 0; b < kOfdmBandTransitionsHz.size(); ++b) {
        std::printf("%s T %.0f Hz: summed regret %.3f dB, worst rung %.3f dB\n", name,
                    kOfdmBandTransitionsHz[b], band.summed_regret_db[b], band.worst_regret_db[b]);
        if (band.worst_regret_db[b] <= kBandRegretLimitDb)
            least_sum = std::min(least_sum, band.summed_regret_db[b]);
        if (kOfdmBandTransitionsHz[b] == held_t) held = b;
    }
    return held < kOfdmBandTransitionsHz.size() &&
           band.worst_regret_db[held] <= kBandRegretLimitDb &&
           band.summed_regret_db[held] - least_sum <= kPickToleranceDb * static_cast<double>(rungs);
}

// The held (C, L)'s need at the held transition is within kPickToleranceDb of the best pair's (the
// surface is flat near its optimum).
bool clipKept(const phy::OfdmGeometry& g, const RungThreshold& threshold, const char* name) {
    const double held_t = ofdmBandTransitionHz(g);
    const ClipChoice choice = ofdmClipChoice(g, threshold.rung, threshold.information, held_t);
    const std::optional<OfdmClip> held = ofdmClip(g, threshold.rung);
    if (!held) return false;
    const std::vector<ClipEffect>& effects = clipEffects(g, threshold.rung, held_t);
    double held_db = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < effects.size(); ++i)
        if (effects[i].clip_ratio == held->clip_ratio && effects[i].limit == held->limit)
            held_db = choice.required_db[i];
    double held_mask = 0.0;
    for (const ClipEffect& effect : effects)
        if (effect.clip_ratio == held->clip_ratio && effect.limit == held->limit)
            held_mask = effect.mask_dbc;
    std::printf(
        "%s rung %u at T %.0f: held C %.1f L %.1f needs %.3f dB (frame alone %.1f dBc, "
        "power-averaged over the measuring frames), the rule's C %.1f L %.1f %.3f\n",
        name, threshold.rung.value, held_t, held->clip_ratio, held->limit, held_db, held_mask,
        choice.clip_ratio, choice.limit, choice.least_db);
    return held_db - choice.least_db <= kPickToleranceDb;
}

// The geometry's band and clip tables re-derived (ofdmBandChoice), rungs from the densest down:
// the held transition and every held (C, L) must be kept. On a miss the re-derived tables are
// printed as their source.
void checkTables(const phy::OfdmGeometry& g, const char* name, std::size_t rows) {
    const std::vector<RungThreshold> thresholds = thresholdsOf(g, rows);
    measureAll(g, thresholds);
    candidatesReachThePep(g, thresholds, name);
    const BandChoice band = ofdmBandChoice(g, thresholds);
    bool kept = bandKept(g, band, name, thresholds.size());
    CHECK(kept);
    for (const RungThreshold& threshold : thresholds) {
        const bool clip_kept = clipKept(g, threshold, name);
        CHECK(clip_kept);
        kept = kept && clip_kept;
    }
    if (kept) return;
    std::printf(
        "the %s tables, re-derived: T %.0f Hz; (C, L) at it, rungs from the densest "
        "down:\n",
        name, band.transition_hz);
    for (const ClipChoice& choice : band.rungs)
        std::printf("    {%.1f, %.1f},\n", choice.clip_ratio, choice.limit);
}

// The re-derivations run in the measuring build only (test::kMeasuringBuild): one (rung, T)
// measurement is 88 (C, L) pairs over the rung's measuring frames through the band filter, about
// 1,000 s at 500 Hz in a debug build, so even one table row is not a smoke. The chain's runtime
// path (the held table, the limiter) runs in every build through the burst tests.
bool measuring(const char* name) {
    if (!test::kMeasuringBuild) std::printf("%s: measured in the optimized gate only\n", name);
    return test::kMeasuringBuild;
}

}  // namespace

// The held band transition (ofdmBandTransitionHz) and clip table (ofdmClip) are the rule's picks
// on every OFDM rung, both geometries.
// The AWGN thresholds the clip tables are derived from were measured on the geometry phy builds:
// a CP or advance change moves them, and with them the tables.
// kLeakMarginDb is a literal (log10 is not constexpr): the margin m at which a floor read as noise
// costs the reader 0.4 dB, -10 log10(1 - 10^(-0.4/10)).
ULTRA_TEST(theLeakMarginIsTheFormulas) {
    CHECK_NEAR(test::kLeakMarginDb, -10.0 * std::log10(1.0 - std::pow(10.0, -0.4 / 10.0)), 1e-12);
}

ULTRA_TEST(theBasisIsTheGeometry) {
    CHECK(phy::kWideOfdm.cp_samples == test::kThresholdWideCp);
    CHECK(phy::defaultOfdmAdvance(phy::kWideOfdm) == test::kThresholdWideAdvance);
    CHECK(phy::kNarrowOfdm.cp_samples == test::kThresholdNarrowCp);
    CHECK(phy::defaultOfdmAdvance(phy::kNarrowOfdm) == test::kThresholdNarrowAdvance);
}

// The tables measure on the isolated job's workers (tests/workers.hpp).
ULTRA_ISOLATED_TEST(theWideTablesAreTheRulesPick) {
    if (!measuring("wide tables")) return;
    checkTables(phy::kWideOfdm, "wide", test::kOfdmAwgnThresholds.size());
}

ULTRA_ISOLATED_TEST(theNarrowTablesAreTheRulesPick) {
    if (!measuring("narrow tables")) return;
    checkTables(phy::kNarrowOfdm, "narrow", test::kOfdmAwgnThresholds.size());
}

// Every OFDM rung has a held setting on both geometries, on the rule's grids (that it is a
// candidate, its limit over the LTS's peak, the table tests check: a non-candidate has no need); no
// other rung and no other geometry has one.
ULTRA_TEST(everyOfdmRungHasAHeldClip) {
    for (const Rung& rung : kRungs) {
        for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
            const std::optional<OfdmClip> held = ofdmClip(g, rung.code);
            CHECK(held.has_value() == (rung.waveform == Waveform::Ofdm));
            if (!held) continue;
            CHECK(std::find(kClipRatios.begin(), kClipRatios.end(), held->clip_ratio) !=
                  kClipRatios.end());
            CHECK(std::find(kLimitRatios.begin(), kLimitRatios.end(), held->limit) !=
                  kLimitRatios.end());
        }
    }
    CHECK(
        !ofdmClip(phy::OfdmGeometry{.fft_size = 512, .cp_samples = 48, .carriers = 30}, RungCode{9})
             .has_value());
}

// The transmitter's side of the rule is measured once per geometry and modulation: the second call
// returns the kept effects, the same object.
ULTRA_TEST(theClipEffectsAreMeasuredOnce) {
    if (!measuring("clip effects")) return;
    const auto start = std::chrono::steady_clock::now();
    const double t = ofdmBandTransitionHz(phy::kNarrowOfdm);
    const auto& first = clipEffects(phy::kNarrowOfdm, RungCode{8}, t);
    const auto measured = std::chrono::steady_clock::now();
    const auto& second = clipEffects(phy::kNarrowOfdm, RungCode{8}, t);
    CHECK(&first == &second);
    std::printf("first use %.1f ms, %zu pairs\n",
                std::chrono::duration<double, std::milli>(measured - start).count(), first.size());
    // At one clip ratio a lower limit buys coherent power at the PEP and costs distortion (over
    // the band; within 0.01 dB: past the frame's own peaks a higher limit changes nothing).
    const auto sum = [](const std::vector<double>& v) {
        double total = 0.0;
        for (const double x : v)
            total += x;
        return total;
    };
    for (std::size_t i = 1; i < first.size(); ++i) {
        if (first[i].clip_ratio != first[i - 1].clip_ratio) continue;
        const double p0 = sum(first[i - 1].coherent);
        const double p1 = sum(first[i].coherent);
        CHECK(sum(first[i].distortion) / p1 <= sum(first[i - 1].distortion) / p0 * 1.0023);
        CHECK(p1 <= p0 * 1.0023);
    }
}

}  // namespace ultra::tx
