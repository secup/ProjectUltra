#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <vector>

#include "check.hpp"
#include "dsp/fft.hpp"
#include "ofdm_estimate_fixture.hpp"
#include "ofdm_trial.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "residual_passes.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

using test::backoffFor;
using test::Case;
using test::kOfdmCases;
using test::qpskTables;
using test::runTrial;
using test::Trial;

constexpr int kFrames = 20;

}  // namespace

namespace {

// Per carrier at 15 dB: the mean over the true noise of the pilots' residual
// reading and of the LTS pair's, with `extra` times the noise added to every data symbol's cell
// on the band's first and last `edge` carriers (what moves with the data and not with the LTS:
// an IF filter's skirt distortion).
struct Readings {
    std::vector<double> residual;
    std::vector<double> lts;
};

// The extra noise on the band's edges: `extra` times the noise added to every data symbol's cell
// on the band's first and last `edge` carriers.
struct Skirt {
    double extra;
    std::size_t edge;
};

// Frame `frame` (seed 900 + frame) read with `skirt`; its LTS reading and the noise read from it,
// and the true noise per bin.
struct SkirtFrame {
    OfdmCells read;
    LtsReading lts;
    std::vector<double> noise;
    double stride = 0.0;
    double noise_per_bin = 0.0;
};

SkirtFrame skirtFrame(const OfdmTables& tables, const Case& c, double snr_db, const Skirt& skirt,
                      int frame) {
    const OfdmGeometry& g = tables.shape.geometry;
    const Trial trial =
        runTrial(tables, c, snr_db, backoffFor(g, c), 900 + static_cast<std::uint64_t>(frame));
    SkirtFrame out;
    out.stride = trial.grid.stride;
    out.noise_per_bin = trial.noise_per_bin;
    OfdmFrontEnd front_end(g);
    front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape), out.read);
    sim::Random random(1900 + static_cast<std::uint64_t>(frame));
    const double amplitude = std::sqrt(skirt.extra * trial.noise_per_bin);
    for (std::size_t s = kLtsSymbols; s < out.read.symbols(); ++s)
        for (std::size_t k = 0; k < g.carriers; ++k)
            if (k < skirt.edge || k + skirt.edge >= g.carriers)
                out.read.y[s * g.carriers + k] +=
                    dsp::Complex(amplitude * random.complexGaussian());
    out.lts = readLts(out.read, tables.lts, out.stride);
    out.noise = noisePerCarrier(out.lts);
    return out;
}

Readings readingsOf(const OfdmGeometry& g, const Case& c, double extra, std::size_t edge) {
    const OfdmTables tables = qpskTables(g);
    Readings mean{std::vector<double>(g.carriers, 0.0), std::vector<double>(g.carriers, 0.0)};
    // The LTS floor is shared across carriers. Quadruple the independent wideband frames
    // to halve its sampling error (about 1/sqrt(59 * 80) for a flat complex Gaussian band).
    const int frames = g == kWideOfdm ? 4 * kFrames : kFrames;
    for (int frame = 0; frame < frames; ++frame) {
        const SkirtFrame f = skirtFrame(tables, c, 15.0, {.extra = extra, .edge = edge}, frame);
        const ResidualNoise reading =
            residualNoise(tables, f.read,
                          {.lts = &f.lts, .noise = f.noise, .prior = c.prior, .stride = f.stride});
        const std::vector<double>& residual = reading.noise;
        CHECK(residual.size() == g.carriers && reading.uncovered == 0);
        if (residual.size() != g.carriers || f.noise.size() != g.carriers) return mean;
        for (std::size_t k = 0; k < g.carriers; ++k) {
            mean.residual[k] += residual[k] / f.noise_per_bin / frames;
            mean.lts[k] += f.noise[k] / f.noise_per_bin / frames;
        }
    }
    return mean;
}

}  // namespace

namespace {

constexpr std::size_t kSkirt = 4;

// The plain band's reading, and the skirt's against its 11 times the noise. The innermost skirt
// carrier reads it too; its neighbour inside, on the reading's step, is lumped with the skirt in
// some frames, so it is held between its floor and 2.5.
void checkResiduals(const Readings& plain, const Readings& skirt, bool poor) {
    const std::size_t carriers = plain.residual.size();
    const double slack = poor ? 1.35 : 1.1;
    for (std::size_t k = 0; k < carriers; ++k) {
        CHECK(plain.residual[k] >= 0.95 && plain.residual[k] <= (poor ? 1.35 : 1.1));
        const bool in_skirt = k < kSkirt || k + kSkirt >= carriers;
        const bool on_step = k == kSkirt || k + kSkirt + 1 == carriers;
        if (in_skirt) {
            CHECK(skirt.residual[k] >= 0.9 * 11.0 && skirt.residual[k] <= 11.0 * slack);
            CHECK(skirt.lts[k] < 1.5);
        } else if (on_step) {
            CHECK(skirt.residual[k] >= 0.95 && skirt.residual[k] <= 2.5);
        } else {
            CHECK(skirt.residual[k] >= 0.95 && skirt.residual[k] <= (poor ? 1.5 : 1.15));
        }
    }
}

}  // namespace

// Noise the LTS pair cannot see - 10 times the noise in every data symbol's cell on the band's
// four outer carriers each side, as an IF filter's skirt distortion moves with the data - is read
// by the pilots' residuals within 10 % (Poor 35 %: the reading holds the Doppler's motion term
// too) of the 11 times the noise it makes (measured 10.4-11.7), where the LTS pair reads under
// 1.5; and the plain band reads its noise within 10 % (Poor 35 %), never under 0.95: the reading
// is floored at the LTS pair's (a bound on the noise reading only, not on the soft bits'
// confidence). At 15 dB over 80 wide frames and 20 narrow ones.
ULTRA_TEST(theResidualsReadWhatMovesWithTheData) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        for (const Case& c : {kOfdmCases[0], kOfdmCases[1], kOfdmCases[3]}) {
            const bool poor = c.fading && c.prior.doppler_hz >= 1.0;
            checkResiduals(readingsOf(g, c, 0.0, 0), readingsOf(g, c, 10.0, kSkirt), poor);
        }
    }
}

}  // namespace ultra::phy

namespace ultra::phy {

// The residuals' coverage on a real frame (AWGN, 20 dB): every data symbol heard gives every
// carrier several residuals (uncovered 0); one heard gives one to the carriers with a pilot or
// spare cell there and none to the rest, which keep the LTS reading exactly; none heard leaves
// every carrier its LTS reading. Never empty, every reading finite and above 0 (a covered carrier
// pools its residuals with the LTS reading, so it may read below it). The coverage reads Full,
// Partial and None (a frame read as with the LTS alone); an empty reading reads None.
ULTRA_TEST(aCarrierWithoutResidualsKeepsTheLtsReading) {
    const Case& c = kOfdmCases[0];
    const OfdmTables tables = qpskTables(kWideOfdm);
    const std::size_t carriers = kWideOfdm.carriers;
    const Trial trial = runTrial(tables, c, 20.0, backoffFor(kWideOfdm, c), 41);
    OfdmFrontEnd front_end(kWideOfdm);
    OfdmCells all;
    front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape), all);
    const LtsReading lts = readLts(all, tables.lts, trial.grid.stride);
    const std::vector<double> noise = noisePerCarrier(lts);
    CHECK(noise.size() == carriers);
    if (noise.size() != carriers) return;
    const ChannelInputs inputs{
        .lts = &lts, .noise = noise, .prior = c.prior, .stride = trial.grid.stride};
    std::size_t known_in_first = 0;
    for (std::size_t k = 0; k < carriers; ++k)
        known_in_first += tables.roles[k] < 0 ? 1 : 0;
    for (const std::size_t heard : {dataSymbols(tables.shape), std::size_t{1}, std::size_t{0}}) {
        OfdmCells cells = all;
        for (std::size_t s = heard; s < dataSymbols(tables.shape); ++s)
            cells.heard[kLtsSymbols + s] = 0;
        const ResidualNoise r = residualNoise(tables, cells, inputs);
        CHECK(r.noise.size() == carriers);
        if (r.noise.size() != carriers) return;
        const std::size_t expected =
            heard == 0 ? carriers : (heard == 1 ? carriers - known_in_first : 0);
        CHECK(r.uncovered == expected);
        const ResidualCoverage coverage = coverageOf(r, carriers);
        CHECK(coverage == (heard == 0   ? ResidualCoverage::None
                           : heard == 1 ? ResidualCoverage::Partial
                                        : ResidualCoverage::Full));
        for (std::size_t k = 0; k < carriers; ++k) {
            CHECK(std::isfinite(r.noise[k]) && r.noise[k] > 0.0);
            const bool covered = heard > 1 || (heard == 1 && tables.roles[k] < 0);
            if (!covered) CHECK(r.noise[k] == noise[k]);
        }
    }
    CHECK(known_in_first > 0 && known_in_first < carriers);
    CHECK(coverageOf(ResidualNoise{}, carriers) == ResidualCoverage::None);
    CHECK(coverageOf(ResidualNoise{.noise = noise, .uncovered = 0}, 0) == ResidualCoverage::None);
}

}  // namespace ultra::phy

namespace ultra::phy {

namespace {

// The other carriers' estimate error over kFrames frames with and without a carrier of QRM 40 dB
// over the noise (`span`), read as a receiver reads it (the residuals), and the worst frame's
// ratio.
struct QrmRise {
    double rise = 0.0;
    double worst = 0.0;
};

QrmRise residualQrm(const OfdmGeometry& g, test::Span span) {
    const Case& c = kOfdmCases[1];
    const OfdmTables tables = qpskTables(g);
    const double backoff = backoffFor(g, c);
    const std::vector<std::complex<double>> factor = test::readFactor(tables, backoff);
    OfdmFrontEnd front_end(g);
    const std::size_t carrier = g.carriers / 3;
    test::Score clean;
    test::Score loud;
    QrmRise out;
    for (int frame = 1; frame <= kFrames; ++frame) {
        const Trial trial =
            runTrial(tables, c, 15.0, backoff, 500 + static_cast<std::uint64_t>(frame));
        const test::Qrm qrm{.carrier = carrier,
                            .power = 1e4,
                            .seed = 700 + static_cast<std::uint64_t>(frame),
                            .span = span};
        const test::Arm without{.qrm = std::nullopt, .source = test::NoiseSource::Residual};
        const test::Arm with{.qrm = qrm, .source = test::NoiseSource::Residual};
        test::Score frame_clean;
        test::Score frame_loud;
        test::addFrame(test::readOf(tables, c, trial, front_end, without).estimate, trial, factor,
                       frame_clean, carrier);
        test::addFrame(test::readOf(tables, c, trial, front_end, with).estimate, trial, factor,
                       frame_loud, carrier);
        out.worst = std::max(out.worst, frame_loud.true_error / frame_clean.true_error);
        clean.true_error += frame_clean.true_error;
        loud.true_error += frame_loud.true_error;
    }
    out.rise = loud.true_error / clean.true_error;
    return out;
}

}  // namespace

// A carrier of QRM 40 dB over the noise as a receiver reads it: the frame's LTS reading, then the
// pilots' residuals. In every symbol, and keyed after the LTS pair (which reads exactly as without
// it, so the pair alone gives the others 37 times their error wideband and 216 at 500 Hz): on ITU
// Good at 15 dB, 20 frames, the other carriers' error stays within 1.25 times the same frames'
// without it (measured 1.02 and 1.01 wideband, 1.17 and 1.14 at 500 Hz), no frame's over 3 times
// (1.06, 1.06; 2.52, 2.26). One pass of the residuals, not kResidualPasses, left 7.6 at 500 Hz
// after the pair.
ULTRA_TEST(theResidualsReadACarrierOfQrm) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        for (const test::Span span : {test::Span::Everywhere, test::Span::AfterLts}) {
            const QrmRise r = residualQrm(g, span);
            std::printf("QRM 40 dB, %zu carriers, %s: the others' error x%.2f, worst frame x%.2f\n",
                        g.carriers,
                        span == test::Span::Everywhere ? "every symbol" : "after the LTS", r.rise,
                        r.worst);
            CHECK(r.rise < 1.25);
            CHECK(r.worst < 3.0);
        }
    }
}

// The passes are bounded, not convergent: on a constructed frame (Codex's) they alternate
// between two readings for good. Wideband QPSK, one data symbol (102 bits), the LTS reading a
// channel of 2 on the pilot carriers and noise 0.01 everywhere, the pilots received as 0, a prior
// of no Doppler and 1 ms, the estimate's observations 1: the pilot carriers read 3.96 in the first
// pass (weighted as clean, every pilot contradicts its neighbours: significantly above the LTS
// reading, the residuals'), then the LTS reading 0.01 (weighted as noisy, the prediction's own
// error variance absorbs the residual: significantly below it), and so on. The reading is the last
// pass: 3.96 at kResidualPasses = 3 (3.9568 with the power from pairs; 3.9628 from each
// observation's power less its noise).
ULTRA_TEST(aConstructedFrameAlternatesForGood) {
    const OfdmTables tables = ofdmTables({.geometry = kWideOfdm,
                                          .modulation = Modulation::Qpsk,
                                          .pilot_spacing = 8,
                                          .air_bits = 102});
    const std::size_t carriers = kWideOfdm.carriers;
    OfdmCells cells;
    cells.carriers = carriers;
    cells.heard.assign(kLtsSymbols + 1, 1);
    cells.y.assign((kLtsSymbols + 1) * carriers, dsp::Complex(1.0F, 0.0F));
    LtsReading lts;
    lts.heard = true;
    lts.channel.assign(carriers, dsp::Complex(1.0F, 0.0F));
    lts.difference.assign(carriers, 0.01);
    std::vector<std::size_t> pilots;
    for (std::size_t k = 0; k < carriers; ++k) {
        if (tables.roles[k] >= 0) continue;
        pilots.push_back(k);
        lts.channel[k] = dsp::Complex(2.0F, 0.0F);
        cells.y[kLtsSymbols * carriers + k] = {};
    }
    CHECK(pilots.size() == 8);
    const std::vector<double> noise(carriers, 0.01);
    const ChannelInputs inputs{.lts = &lts,
                               .noise = noise,
                               .prior = {.doppler_hz = 0.0, .delay_rms_s = 0.001},
                               .stride = static_cast<double>(symbolSamples(kWideOfdm)),
                               .observations = 1};
    const std::vector<std::vector<double>> trace = test::residualTrace(tables, cells, inputs, 5);
    CHECK(trace.size() == 5);
    if (trace.size() != 5) return;
    for (std::size_t pass = 2; pass < trace.size(); ++pass)
        CHECK(trace[pass] == trace[pass - 2]);
    for (const std::size_t k : pilots) {
        CHECK(std::abs(trace[0][k] - 3.9568) < 1e-3);
        CHECK(trace[1][k] == 0.01);
    }
    CHECK(residualNoise(tables, cells, inputs).noise == trace[kResidualPasses - 1]);
}

// On real frames the alternation is the segmentation's: ITU Poor at 5 dB with 10 times the noise
// in the data symbols of the band's four outer carriers each side (frame 15), the carrier inside
// the skirt is lumped with it in one pass and not in the next (8.5, 0.95, 7.3, 0.96 times the
// noise), and the skirt's reading moves with it (8.5, 8.2, 7.3, 8.3; it holds 11). The reading is
// the last pass. Taking each carrier's larger of the last two instead was measured and rejected:
// 4 frames against 1 of 4500 paired, but a carrier of QRM keyed after the LTS pair then cost the
// other carriers 1.36 times their error at 500 Hz (1.14 with the last pass): where the passes are
// still settling, the earlier pass's reading is the artifact (docs/design/phy.md).
ULTRA_TEST(anOrdinaryFrameAlternatesOnTheSkirtsStep) {
    // This counterexample includes the sample positions. Keep its 2 ms prefix so each
    // pilot sees the original noise draw, fade and symbol stride.
    OfdmGeometry witness = kWideOfdm;
    witness.cp_samples = kDesignDelaySamples;
    const OfdmTables tables = ofdmTables({.geometry = witness,
                                          .modulation = Modulation::Qpsk,
                                          .pilot_spacing = 8,
                                          .air_bits = std::size_t{2} * 2592});
    const Case& poor = kOfdmCases[3];
    const SkirtFrame f = skirtFrame(tables, poor, 5.0, {.extra = 10.0, .edge = kSkirt}, 15);
    const ChannelInputs inputs{
        .lts = &f.lts, .noise = f.noise, .prior = poor.prior, .stride = f.stride};
    const std::vector<std::vector<double>> trace = test::residualTrace(tables, f.read, inputs, 4);
    CHECK(trace.size() == 4);
    if (trace.size() != 4) return;
    CHECK(trace[0][kSkirt] > 5.0 * trace[1][kSkirt] && trace[2][kSkirt] > 5.0 * trace[3][kSkirt]);
    for (std::size_t k = 0; k < kSkirt; ++k)
        CHECK(trace[2][k] < 0.95 * trace[1][k] && trace[3][k] > 0.95 * trace[1][k]);
    CHECK(residualNoise(tables, f.read, inputs).noise == trace[kResidualPasses - 1]);
}

}  // namespace ultra::phy
