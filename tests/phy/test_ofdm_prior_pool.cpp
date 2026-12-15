#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "check.hpp"
#include "ofdm_estimate_fixture.hpp"
#include "ofdm_trial.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_prior_choice.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

namespace {

using test::Case;
using test::kOfdmCases;
using test::Score;

constexpr int kSession = 10;  // frames of one call on one channel's statistics
constexpr int kOnset = 6;     // the fade-onset session's first faded frame

// One term's evidence from per-cell errors at each step, as choosePrior accumulates it.
PriorTermEvidence evidenceOf(const std::vector<std::vector<double>>& errors) {
    PriorTermEvidence e;
    e.cells = static_cast<double>(errors[0].size());
    for (std::size_t a = 0; a < kPriorSteps; ++a)
        for (std::size_t c = 0; c < errors[a].size(); ++c) {
            e.sums[a] += errors[a][c];
            for (std::size_t b = 0; b < kPriorSteps; ++b)
                e.products[a * kPriorSteps + b] += errors[a][c] * errors[b][c];
        }
    return e;
}

// History helps choose the width. The fit uses this frame's least error, capped at that width.
double frameFit(const PriorTermEvidence& term, double design, double chosen) {
    CHECK(term.frames == 1.0);
    CHECK(term.cells > 1.0);
    const auto least = std::ranges::min_element(term.sums);
    const auto index = static_cast<std::size_t>(least - term.sums.begin());
    return std::min(chosen, design * kPriorScales[index]);
}

void checkFrameFit(const PriorChoice& choice) {
    const ChannelPrior& model = choice.chosen;
    const PriorEvidence& frame = choice.evidence;
    CHECK(choice.fit.delay_rms_s ==
          frameFit(frame.delay, kDesignChannel.delay_rms_s, model.delay_rms_s));

    // Doppler evidence belongs to the selected delay step, even when the pool changed it.
    const auto delay =
        std::ranges::find(kPriorScales, model.delay_rms_s / kDesignChannel.delay_rms_s);
    CHECK(delay != kPriorScales.end());
    if (delay == kPriorScales.end()) return;
    const auto index = static_cast<std::size_t>(delay - kPriorScales.begin());
    CHECK(choice.fit.doppler_hz ==
          frameFit(frame.doppler[index], kDesignChannel.doppler_hz, model.doppler_hz));
}

// A session's frames 2..K read twice: each frame's prior from its own evidence, and from its own
// with the session's earlier frames'. `faded` gives each frame's channel.
struct Session {
    Score alone;
    Score pooled;
    int contradicted = 0;
    int narrower = 0;  // pooled frames narrower than their channel's terms in one
};

Session session(const OfdmGeometry& g, const Case* (&cases)[kSession], double snr_db,
                std::uint64_t seed) {
    const OfdmTables tables = test::qpskTables(g);
    OfdmFrontEnd front_end(g);
    PriorEvidence pool;
    Session out;
    for (int frame = 0; frame < kSession; ++frame) {
        const Case& c = *cases[frame];
        const double backoff = test::backoffFor(g, c);
        const std::vector<std::complex<double>> factor = test::readFactor(tables, backoff);
        const test::Trial trial =
            test::runTrial(tables, c, snr_db, backoff, seed + static_cast<std::uint64_t>(frame));
        OfdmCells cells;
        front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape), cells);
        const LtsReading lts = readLts(cells, tables.lts, trial.grid.stride);
        const std::vector<double> noise = noisePerCarrier(lts);
        ChannelInputs inputs{
            .lts = &lts, .noise = noise, .prior = kDesignChannel, .stride = trial.grid.stride};
        const PriorChoice alone = choosePrior(tables, cells, inputs);
        const PriorChoice both = choosePrior(tables, cells, inputs, pool);
        checkFrameFit(both);
        pool.add(both.evidence);
        if (frame == 0) continue;  // nothing pooled yet: the same choice
        out.contradicted += both.contradicted ? 1 : 0;
        out.narrower += both.chosen.doppler_hz < c.prior.doppler_hz ||
                                both.chosen.delay_rms_s < c.prior.delay_rms_s
                            ? 1
                            : 0;
        for (const auto& [choice, score] : {std::pair{&alone, &out.alone}, {&both, &out.pooled}}) {
            inputs.prior = choice->chosen;
            inputs.fit = choice->fit;
            ChannelEstimate estimate;
            CHECK(estimateChannel(tables, cells, inputs, estimate));
            test::addFrame(estimate, trial, factor, *score);
        }
    }
    for (Score* s : {&out.alone, &out.pooled}) {
        s->true_error /= s->cells;
        s->predicted_error /= s->cells;
    }
    return out;
}

void checkSession(const OfdmGeometry& g, const Case& c, double snr_db) {
    const Case* cases[kSession];
    for (const Case*& each : cases)
        each = &c;
    const Session s = session(g, cases, snr_db, 700);
    std::printf(
        "pool %zu carriers %-8s %3.0f dB: true error alone %.4f pooled %.4f; reported/true alone "
        "%.2f pooled %.2f; contradicted %d narrower %d of %d\n",
        g.carriers, c.name, snr_db, s.alone.true_error, s.pooled.true_error,
        s.alone.predicted_error / s.alone.true_error,
        s.pooled.predicted_error / s.pooled.true_error, s.contradicted, s.narrower, kSession - 1);
    // Never meaningfully worse than each frame's own (measured at most +3 %, 500 Hz Poor at
    // -2 dB); on a still channel under it by the choice alone, the fit being each frame's own
    // (measured 0.79-0.94, wideband -2 dB the least; 0.78-0.88 when the pool also set the fit).
    CHECK(std::isfinite(s.pooled.true_error));
    CHECK(s.pooled.true_error < 1.05 * s.alone.true_error);
    if (!c.fading) CHECK(s.pooled.true_error < 0.95 * s.alone.true_error);
    if (c.fading) CHECK(s.narrower <= 2);
}

// Frames 1-5 AWGN, 6-10 ITU Poor at the same level. Measured: within 1 % of each frame's own
// wideband, 5 % under it at 500 Hz -2 dB.
void checkOnset(const OfdmGeometry& g, double snr_db) {
    const Case* cases[kSession];
    for (int frame = 0; frame < kSession; ++frame)
        cases[frame] = &kOfdmCases[frame + 1 < kOnset ? 0 : 3];
    const Session s = session(g, cases, snr_db, 900);
    std::printf(
        "onset %zu carriers %3.0f dB: true error alone %.4f pooled %.4f (frames 2..10); "
        "contradicted %d narrower %d\n",
        g.carriers, snr_db, s.alone.true_error, s.pooled.true_error, s.contradicted, s.narrower);
    CHECK(s.pooled.true_error < 1.05 * s.alone.true_error);
}

}  // namespace

// Evidence is additive: two halves of a frame's cells summed test as the whole, the paired
// difference's mean over its standard error.
ULTRA_TEST(priorEvidencePoolsBySumming) {
    std::vector<std::vector<double>> whole(kPriorSteps);
    std::vector<std::vector<double>> first(kPriorSteps);
    std::vector<std::vector<double>> second(kPriorSteps);
    for (std::size_t s = 0; s < kPriorSteps; ++s)
        for (int c = 0; c < 40; ++c) {
            const double e = 1.0 + 0.1 * static_cast<double>(s) * std::sin(c * 0.7 + 1.0) +
                             0.05 * static_cast<double>((c * 7 + static_cast<int>(s)) % 5);
            whole[s].push_back(e);
            (c < 17 ? first : second)[s].push_back(e);
        }
    PriorTermEvidence pooled = evidenceOf(first);
    pooled.add(evidenceOf(second));
    const PriorTermEvidence one = evidenceOf(whole);
    double sum = 0.0;
    double squares = 0.0;
    for (std::size_t c = 0; c < whole[0].size(); ++c) {
        const double d = whole[3][c] - whole[1][c];
        sum += d;
        squares += d * d;
    }
    const double n = static_cast<double>(whole[0].size());
    const double z = sum / std::sqrt((squares - sum * sum / n) / (n - 1.0) * n);
    CHECK(std::abs(one.excess(3, 1) - z) < 1e-9);
    CHECK(std::abs(pooled.excess(3, 1) - z) < 1e-9);
    CHECK(pooled.excess(1, 1) == 0.0);
    CHECK(PriorTermEvidence{}.excess(3, 1) == 0.0);
}

// A call's frames on one channel's statistics (independent realisations, as the pool assumes),
// read with the call's earlier frames' evidence and without, both geometries, every ITU case at
// -2, 5 and 20 dB a cell, frames 2..10 scored. Then a fade that starts mid-call: frames 1-5 AWGN,
// 6-10 ITU Poor at the same level, frames 6..10 scored; the first faded frame must widen on its
// own evidence.
ULTRA_TEST(aCallsPooledPriorEstimatesAsWellAsEachFramesOwn) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        for (const Case& c : kOfdmCases)
            for (const double snr_db : {-2.0, 5.0, 20.0})
                checkSession(g, c, snr_db);
        for (const double snr_db : {-2.0, 5.0})
            checkOnset(g, snr_db);
    }
}

}  // namespace ultra::phy
