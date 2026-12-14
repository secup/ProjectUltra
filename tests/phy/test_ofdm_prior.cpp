#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

#include "base/units.hpp"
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

constexpr int kFrames = 10;

// Three estimates of the same frames, the noise the LTS pair reads (what a receiver has): under
// the design channel's prior, the prior choosePrior reads from the frame, and the channel's own
// (kOfdmCases, the reference only a simulation has). Their mean chosen terms alongside.
struct Arms {
    Score design;
    Score chosen;  // regressed on the best-fitting prior, as the receiver estimates
    Score unregressed;
    Score matched;
    double doppler_hz = 0.0;
    double delay_rms_s = 0.0;
    int narrower = 0;        // frames whose chosen prior is narrower than the channel's in a term
    double choose_ms = 0.0;  // choosePrior's mean time a frame
};

void finish(Score& s) {
    s.true_error /= s.cells;
    s.predicted_error /= s.cells;
}

Arms arms(const OfdmGeometry& g, const Case& c, double snr_db) {
    const OfdmTables tables = test::qpskTables(g);
    const double backoff = test::backoffFor(g, c);
    const std::vector<std::complex<double>> factor = test::readFactor(tables, backoff);
    OfdmFrontEnd front_end(g);
    Arms out;
    for (int frame = 1; frame <= kFrames; ++frame) {
        const test::Trial trial =
            test::runTrial(tables, c, snr_db, backoff, 300 + static_cast<std::uint64_t>(frame));
        OfdmCells cells;
        front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape), cells);
        const LtsReading lts = readLts(cells, tables.lts, trial.grid.stride);
        const std::vector<double> noise = noisePerCarrier(lts);
        ChannelInputs inputs{
            .lts = &lts, .noise = noise, .prior = kDesignChannel, .stride = trial.grid.stride};
        const auto t0 = std::chrono::steady_clock::now();
        const PriorChoice choice = choosePrior(tables, cells, inputs);
        const ChannelPrior chosen = choice.chosen;
        const ChannelPrior fit = choice.fit;
        out.choose_ms +=
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0)
                .count() /
            kFrames;
        if (frame == 1) {
            // The caller's prior is not read: one outside its domain chooses the same.
            ChannelInputs odd = inputs;
            odd.prior.doppler_hz = std::nan("");
            odd.prior.delay_rms_s = -1.0;
            const ChannelPrior same = choosePrior(tables, cells, odd).chosen;
            CHECK(same.doppler_hz == chosen.doppler_hz && same.delay_rms_s == chosen.delay_rms_s);
        }
        out.narrower +=
            chosen.doppler_hz < c.prior.doppler_hz || chosen.delay_rms_s < c.prior.delay_rms_s ? 1
                                                                                               : 0;
        out.doppler_hz += chosen.doppler_hz / kFrames;
        out.delay_rms_s += chosen.delay_rms_s / kFrames;
        for (const auto& [prior, score, regressed] :
             {std::tuple{kDesignChannel, &out.design, false}, std::tuple{chosen, &out.chosen, true},
              std::tuple{chosen, &out.unregressed, false},
              std::tuple{c.prior, &out.matched, false}}) {
            inputs.prior = prior;
            inputs.fit = regressed ? std::optional(fit) : std::nullopt;
            ChannelEstimate estimate;
            CHECK(estimateChannel(tables, cells, inputs, estimate));
            test::addFrame(estimate, trial, factor, *score);
        }
    }
    finish(out.design);
    finish(out.chosen);
    finish(out.unregressed);
    finish(out.matched);
    return out;
}

}  // namespace

// The prior a frame reads from its own prediction error, against the design channel's (one prior
// for every frame, ITU Poor) and the channel's own, both geometries, every ITU case at 5 and
// 20 dB a cell, 10 frames: the estimate's true error and the error it reports, over the noise.
// Measured (true error, design / chosen / matched): wideband AWGN 5 dB 0.122 / 0.040 / 0.030,
// 20 dB 0.227 / 0.078 / 0.056; Good 0.116 / 0.061 / 0.035 and 0.225 / 0.086 / 0.059; Moderate
// 0.113 / 0.078 / 0.067 and 0.227 / 0.150 / 0.140; Poor 0.138 / 0.137 and 0.282 / 0.284 (the
// design is Poor's own); 500 Hz alike. A choice costs 11 ms a wideband frame and 7 ms at 500 Hz
// on an M-series Mac (nine leave-one-out passes).
ULTRA_TEST(aFramesOwnPriorEstimatesAsWellAsItsChannels) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        for (const Case& c : kOfdmCases) {
            for (const double snr_db : {-2.0, 5.0, 20.0}) {
                const Arms a = arms(g, c, snr_db);
                std::printf(
                    "prior %zu carriers %-8s %2.0f dB: true error design %.4f chosen %.4f "
                    "matched %.4f; reported/true design %.2f chosen %.2f matched %.2f; chosen "
                    "%.3f Hz %.3f ms, narrower %d/%d, %.1f ms; beta design %.3f chosen %.3f "
                    "(unregressed %.3f, error %.4f) matched %.3f\n",
                    g.carriers, c.name, snr_db, a.design.true_error, a.chosen.true_error,
                    a.matched.true_error, a.design.predicted_error / a.design.true_error,
                    a.chosen.predicted_error / a.chosen.true_error,
                    a.matched.predicted_error / a.matched.true_error, a.doppler_hz,
                    a.delay_rms_s * 1e3, a.narrower, kFrames, a.choose_ms,
                    a.design.cross / a.design.power, a.chosen.cross / a.chosen.power,
                    a.unregressed.cross / a.unregressed.power, a.unregressed.true_error,
                    a.matched.cross / a.matched.power);
                CHECK(std::isfinite(a.chosen.true_error));
                // Never meaningfully worse than the design channel's (Poor is the design
                // channel: measured within 1 % there); on a still or slow channel well under it
                // (measured 0.25-0.53 of it on AWGN and Good); on a fading channel narrower than
                // its true terms in at most the one-standard-error rule's share (measured 0).
                CHECK(a.chosen.true_error < 1.05 * a.design.true_error);
                if (!c.fading || c.prior.doppler_hz < 0.5)
                    CHECK(a.chosen.true_error < 0.75 * a.design.true_error);
                if (c.fading) CHECK(a.narrower <= 2);
                // Regressed on the best-fitting prior: the channel's regression on the estimate
                // nearer 1 on a white channel (measured 0.940 -> 0.981 wideband, 0.948 -> 0.977
                // at 500 Hz, at -2 dB), and the estimate's true error never meaningfully above
                // the unregressed one's (measured at most +1.9 %, 500 Hz Good at -2 dB).
                const auto off = [](const Score& s) { return std::abs(s.cross / s.power - 1.0); };
                if (!c.fading) CHECK(off(a.chosen) <= off(a.unregressed) + 0.002);
                CHECK(a.chosen.true_error < 1.05 * a.unregressed.true_error);
            }
        }
    }
}

}  // namespace ultra::phy
