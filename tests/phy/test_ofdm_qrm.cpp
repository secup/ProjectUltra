// A carrier of QRM next to the channel estimate: its power told to the estimate (the model's noise)
// or read from the frame's own LTS pair, as a receiver has it (docs/design/phy.md, the LTS pair's
// fit).

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "ofdm_estimate_fixture.hpp"
#include "ofdm_trial.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

namespace {

using test::addFrame;
using test::Arm;
using test::backoffFor;
using test::Case;
using test::estimateOf;
using test::kOfdmCases;
using test::LtsDraws;
using test::noiseReading;
using test::NoiseSource;
using test::qpskTables;
using test::Qrm;
using test::readOf;
using test::runTrial;
using test::Score;
using test::Span;
using test::Trial;

constexpr int kFrames = 20;

// One arm's paired scores over kFrames frames: clean and loud (the QRM added), each frame's ratio
// of loud to clean error, the worst with its frame's seed, and the frames over 3 times. `valid`
// stays true only if every frame's two estimates are full, score the same positive number of
// cells, and give finite errors over a positive clean one: a hole or a NaN cannot hide in a sum.
struct Paired {
    Score clean;
    Score loud;
    double worst = 0.0;
    std::uint64_t worst_seed = 0;
    int outliers = 0;
    double worst_db = 0.0;  // the worst frame's rise of noise plus error, the soft bits' scale
    bool valid = true;
    double aggregate() const { return loud.true_error / clean.true_error; }
};

struct PairFrame {
    const Trial& trial;
    std::span<const std::complex<double>> factor;
    std::size_t carrier;  // the QRM's: it and its neighbours are not scored
    std::size_t cells;    // a full estimate's
    std::uint64_t seed;
};

void addPair(const ChannelEstimate& clean, const ChannelEstimate& loud, const PairFrame& f,
             Paired& out) {
    Score one_clean;
    Score one_loud;
    addFrame(clean, f.trial, f.factor, one_clean, f.carrier);
    addFrame(loud, f.trial, f.factor, one_loud, f.carrier);
    const double ratio = one_loud.true_error / one_clean.true_error;
    out.valid = out.valid && clean.h.size() == f.cells && loud.h.size() == f.cells &&
                one_clean.cells > 0.0 && one_clean.cells == one_loud.cells &&
                std::isfinite(one_clean.true_error) && one_clean.true_error > 0.0 &&
                std::isfinite(ratio);
    if (ratio > out.worst) {
        out.worst = ratio;
        out.worst_seed = f.seed;
    }
    out.outliers += ratio > 3.0 ? 1 : 0;
    // Errors are over the noise: (1 + loud) / (1 + clean) is what the soft bits' noise plus error
    // rises by, which a small clean error does not inflate as the ratio does.
    out.worst_db =
        std::max(out.worst_db, 10.0 * std::log10((1.0 + one_loud.true_error / one_loud.cells) /
                                                 (1.0 + one_clean.true_error / one_clean.cells)));
    addFrame(clean, f.trial, f.factor, out.clean, f.carrier);
    addFrame(loud, f.trial, f.factor, out.loud, f.carrier);
}

// A QRM run: the carrier, where the QRM is, its LTS draws, and the first frame's seed (the
// frames take first_seed + 1.., their QRM first_seed + 201..).
struct QrmRun {
    std::size_t carrier;
    Span span = Span::Everywhere;
    LtsDraws pair = LtsDraws::Independent;
    std::uint64_t first_seed = 500;
};

// Both arms of a QRM run: the model's noise (the QRM's known power added) and the frame's own LTS
// reading as the noise, as a receiver has it.
struct QrmScores {
    Paired model;
    Paired measured;
};

QrmScores qrmScores(const OfdmTables& tables, const Case& c, const QrmRun& run) {
    const OfdmGeometry& g = tables.shape.geometry;
    const double backoff = backoffFor(g, c);
    const std::vector<std::complex<double>> factor = test::readFactor(tables, backoff);
    const std::size_t cells = dataSymbols(tables.shape) * g.carriers;
    OfdmFrontEnd front_end(g);
    QrmScores out;
    for (int frame = 1; frame <= kFrames; ++frame) {
        const std::uint64_t seed = run.first_seed + static_cast<std::uint64_t>(frame);
        const Trial trial = runTrial(tables, c, 15.0, backoff, seed);
        const Qrm qrm{.carrier = run.carrier,
                      .power = powerRatioFromDb(40.0),
                      .seed = seed + 200,
                      .span = run.span,
                      .pair = run.pair};
        const PairFrame f{
            .trial = trial, .factor = factor, .carrier = run.carrier, .cells = cells, .seed = seed};
        addPair(estimateOf(tables, c, trial, front_end),
                estimateOf(tables, c, trial, front_end, qrm), f, out.model);
        const Arm clean{.qrm = std::nullopt, .source = NoiseSource::Measured};
        const Arm loud{.qrm = qrm, .source = NoiseSource::Measured};
        addPair(readOf(tables, c, trial, front_end, clean).estimate,
                readOf(tables, c, trial, front_end, loud).estimate, f, out.measured);
    }
    return out;
}

void printPaired(const char* label, const OfdmGeometry& g, const Paired& p) {
    std::printf(
        "%s, %zu carriers: x%.2f aggregate, worst frame x%.2f (seed %llu), %d frames over "
        "3x, noise plus error up to %+.2f dB%s\n",
        label, g.carriers, p.aggregate(), p.worst, static_cast<unsigned long long>(p.worst_seed),
        p.outliers, p.worst_db, p.valid ? "" : ", NOT VALID");
}

}  // namespace

// A carrier of QRM 40 dB over the noise, independently redrawn in every symbol, its known power
// given to the estimate with the model's noise (the estimate's part alone: the LTS fit reads its
// own weights, but the power, the delay and the Wiener solve are told the QRM's variance) costs
// the other carriers' estimates little: on ITU Good at 15 dB their error stays within 25 % of the
// same frames' without it (measured 1.01 wideband, 1.14 at 500 Hz), no frame's more than 3 times
// (1.06, 2.43), and is what it says (within 1 dB on the soft bits' scale). The QRM carrier and its
// neighbours are not scored. The same frames with the frame's own LTS reading as the noise are
// scored and printed here (4.10 and 8.79 aggregate: one frame of the 20 each, whose QRM's two LTS
// draws nearly agreed, x76.7 and x199.7) and bounded in theLtsReadingMissesOnlyQrmItsPairCannotSee.
ULTRA_TEST(aCarrierOfQrmLeavesTheOthersEstimated) {
    const Case& c = kOfdmCases[1];
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const std::size_t carrier = g.carriers / 3;
        const QrmScores s = qrmScores(qpskTables(g), c, {.carrier = carrier});
        const Paired& m = s.model;
        const double reading = noiseReading(g, c, 1.0);
        const double scale_db =
            10.0 * std::log10((reading + m.loud.predicted_error / m.loud.cells) /
                              (reading + m.loud.true_error / m.loud.cells));
        std::printf(
            "QRM 40 dB on carrier %zu of %zu: the others' true error %.3f -> %.3f of the noise, "
            "predicted %.3f, noise plus error %+.2f dB\n",
            carrier, g.carriers, m.clean.true_error / m.clean.cells,
            m.loud.true_error / m.loud.cells, m.loud.predicted_error / m.loud.cells, scale_db);
        printPaired("  the model's noise", g, m);
        printPaired("  the LTS reading as the noise", g, s.measured);
        CHECK(m.valid && s.measured.valid);
        CHECK(m.aggregate() < 1.25);
        CHECK(m.worst < 3.0);
        CHECK(std::abs(scale_db) < 1.0);
    }
}

// The frame's own LTS reading as the estimate's noise, as a receiver has it, on ITU Good at 15 dB
// with a carrier of QRM 40 dB over the noise:
// - QRM whose two LTS draws are opposite (their difference doubled): the pair reads the carrier
//   as noisy, and the others' error stays within 25 % of the clean frames', no frame's over 3
//   times (measured 1.01 / 1.06 wideband, 1.16 / 2.34 at 500 Hz): the weighting path works;
// - QRM whose draws are equal, coherent across the pair: it cancels in the difference, the
//   carrier reads clean and the others' error rises 139 and 386 times (19 and 20 frames of 20
//   over 3 times). Printed, not bounded: the reading's known blind spot (docs/design/phy.md);
// - independent draws over 100 frames: the blind spot when the draws happen to nearly agree, one
//   frame of the 100 on each geometry over 3 times (x76.7 and x199.7), every other frame within
//   1.64; aggregate 1.60 and 2.50. Held to at most 3 such frames and an aggregate under 2.5
//   wideband, 4 at 500 Hz: regression budgets over these seeds, not a rate.
ULTRA_TEST(theLtsReadingMissesOnlyQrmItsPairCannotSee) {
    const Case& c = kOfdmCases[1];
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const std::size_t carrier = g.carriers / 3;
        const Paired opposite =
            qrmScores(qpskTables(g), c, {.carrier = carrier, .pair = LtsDraws::Opposite}).measured;
        printPaired("opposite LTS draws, the LTS reading as the noise", g, opposite);
        CHECK(opposite.valid && opposite.aggregate() < 1.25 && opposite.worst < 3.0);
        const Paired equal =
            qrmScores(qpskTables(g), c, {.carrier = carrier, .pair = LtsDraws::Equal}).measured;
        printPaired("equal LTS draws (the blind spot), the LTS reading as the noise", g, equal);
        CHECK(equal.valid);
        Paired all;
        for (const std::uint64_t first : {500ULL, 900ULL, 1300ULL, 1700ULL, 2100ULL}) {
            const Paired one =
                qrmScores(qpskTables(g), c, {.carrier = carrier, .first_seed = first}).measured;
            all.valid = all.valid && one.valid;
            all.clean.true_error += one.clean.true_error;
            all.loud.true_error += one.loud.true_error;
            all.outliers += one.outliers;
            if (one.worst > all.worst) {
                all.worst = one.worst;
                all.worst_seed = one.worst_seed;
            }
        }
        printPaired("independent LTS draws, 100 frames, the LTS reading as the noise", g, all);
        CHECK(all.valid && all.outliers <= 3);
        CHECK(all.aggregate() < (g == kWideOfdm ? 2.5 : 4.0));
    }
}

// QRM that starts after the LTS pair leaves the pair's reading exactly as it was (the residual,
// its error and significance, every carrier's mean and difference): the pair cannot see it, on
// either geometry. With that reading as the estimate's noise, 20 frames, the others' error rises
// 36.9 times wideband and 216 at 500 Hz (every frame over 3 times; the model's noise, told the
// QRM, 1.01 and 1.13): printed, not bounded here; noise that moves within the frame is the pilots'
// residuals' to read (docs/design/phy.md).
ULTRA_TEST(qrmAfterTheLtsLeavesTheLtsReadingAlone) {
    const Case& c = kOfdmCases[1];
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const OfdmTables tables = qpskTables(g);
        const double backoff = backoffFor(g, c);
        OfdmFrontEnd front_end(g);
        for (int frame = 1; frame <= 4; ++frame) {
            const Trial trial =
                runTrial(tables, c, 15.0, backoff, 500 + static_cast<std::uint64_t>(frame));
            const Qrm qrm{.carrier = g.carriers / 3,
                          .power = powerRatioFromDb(40.0),
                          .seed = 700 + static_cast<std::uint64_t>(frame),
                          .span = Span::AfterLts};
            const LtsReading a = readOf(tables, c, trial, front_end, {}).lts;
            const LtsReading b = readOf(tables, c, trial, front_end, {.qrm = qrm}).lts;
            CHECK(a.heard && b.heard);
            CHECK(a.residual_hz == b.residual_hz && a.residual_sigma_hz == b.residual_sigma_hz &&
                  a.significant == b.significant);
            CHECK(a.channel == b.channel && a.difference == b.difference);
        }
        const QrmScores late =
            qrmScores(qpskTables(g), c, {.carrier = g.carriers / 3, .span = Span::AfterLts});
        printPaired("QRM after the LTS, the model's noise", g, late.model);
        printPaired("QRM after the LTS, the LTS reading as the noise", g, late.measured);
        CHECK(late.model.valid && late.measured.valid);
    }
}

// The same on the production frame (2592 QPSK cells, the geometry's own pilot spacing: 8 and 51
// data symbols wideband, 6 and 149 at 500 Hz), scored by what the soft bits see: the worst
// frame's rise of noise plus error on the other carriers. Wideband, with the model's noise and
// with opposite LTS draws, no frame's over 0.01 dB. At 500 Hz one frame of 20 (seed 520) pays
// 0.55 dB with the model's noise and 0.47 with opposite draws (its error 3.3 and 3.0 times the
// clean frame's): with 21 carriers, losing one carrier's observations costs its neighbours'
// interpolation more than with 59, the QRM's power known or not. Held to 0.1 dB wideband and
// 1 dB at 500 Hz: regression budgets over these seeds, not a rate. The blind spot's frames are
// printed on the same scale (independent draws: wideband 5.3 dB and 500 Hz 9.0 dB on one or two
// frames; QRM after the LTS, every frame, up to 7.5 and 11.8 dB).
ULTRA_TEST(theProductionFrameKeepsTheQrmFromTheSoftBits) {
    const Case& c = kOfdmCases[1];
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const OfdmTables tables = ofdmTables({.geometry = g,
                                              .modulation = Modulation::Qpsk,
                                              .pilot_spacing = pilotSpacing(g, *rungOfCode({5})),
                                              .air_bits = std::size_t{648} * 8});
        const std::size_t carrier = g.carriers / 3;
        const QrmScores every = qrmScores(tables, c, {.carrier = carrier});
        const Paired opposite =
            qrmScores(tables, c, {.carrier = carrier, .pair = LtsDraws::Opposite}).measured;
        const QrmScores late = qrmScores(tables, c, {.carrier = carrier, .span = Span::AfterLts});
        printPaired("production frame, the model's noise", g, every.model);
        printPaired("production frame, opposite LTS draws", g, opposite);
        printPaired("production frame, independent LTS draws", g, every.measured);
        printPaired("production frame, QRM after the LTS", g, late.measured);
        CHECK(every.model.valid && opposite.valid && every.measured.valid && late.measured.valid);
        const double budget_db = g == kWideOfdm ? 0.1 : 1.0;
        CHECK(every.model.worst_db < budget_db && opposite.worst_db < budget_db);
    }
}

}  // namespace ultra::phy
