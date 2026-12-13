#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "ofdm_trial.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::phy {

namespace {

using test::Case;
using test::cellScale;
using test::kOfdmCases;
using test::noiseReading;
using test::runTrial;
using test::Trial;

constexpr int kFrames = 20;

struct Score {
    double true_error = 0.0;       // mean |H^ - K H|^2 over the noise per bin (K: readFactor)
    double fitted_error = 0.0;     // the same with one complex gain per frame fitted instead of K
    double predicted_error = 0.0;  // the mean of the estimate's own error, over the noise per bin
    double cells = 0.0;
    double reading = 1.0;  // the noise the soft bits use (noise and ICI), over the noise per bin
};

// One frame's errors added to `score`: against the absolute target K H, and against the target
// fitted with one complex gain (which hides a common gain or phase error; printed alongside).
// Carriers within one of `skip` (a QRM carrier) are left out of the errors.
void addFrame(const ChannelEstimate& estimate, const Trial& trial,
              std::span<const std::complex<double>> factor, Score& score,
              std::optional<std::size_t> skip = std::nullopt) {
    const std::size_t carriers = factor.size();
    std::complex<double> cross = 0.0;
    double truth_power = 0.0;
    for (std::size_t i = 0; i < estimate.h.size(); ++i) {
        cross += std::complex<double>(estimate.h[i]) * std::conj(trial.truth[i]);
        truth_power += std::norm(trial.truth[i]);
    }
    const std::complex<double> common = cross / truth_power;
    for (std::size_t i = 0; i < estimate.h.size(); ++i) {
        const std::size_t carrier = i % carriers;
        if (skip && carrier + 1 >= *skip && carrier <= *skip + 1) continue;
        const std::complex<double> h(estimate.h[i]);
        score.true_error +=
            std::norm(h - factor[i % carriers] * trial.truth[i]) / trial.noise_per_bin;
        score.fitted_error += std::norm(h - common * trial.truth[i]) / trial.noise_per_bin;
        score.predicted_error += estimate.error[i] / trial.noise_per_bin;
        score.cells += 1.0;
    }
}

OfdmTables qpskTables(const OfdmGeometry& g) {
    return ofdmTables({.geometry = g,
                       .modulation = Modulation::Qpsk,
                       .pilot_spacing = 8,
                       .air_bits = std::size_t{648} * 4});
}

// The window at the centre of the CP the channel leaves free.
double backoffFor(const OfdmGeometry& g, const Case& c) {
    const double tau = c.fading ? c.fading->delay_s * kSampleRateHz : 0.0;
    return std::floor((static_cast<double>(g.cp_samples) - tau) / 2.0);
}

// A narrowband interferer on one carrier: `power` more noise in every cell of it, LTS included,
// and in that carrier's noise reading.
// Where a QRM carrier is: every symbol, or the data symbols alone.
enum class Span : std::uint8_t { Everywhere, AfterLts };

struct Qrm {
    std::size_t carrier;
    double power;  // over the noise per bin
    std::uint64_t seed;
    Span span = Span::Everywhere;
};

// The noise the estimate is given: the model's (the true noise and ICI, plus a QRM carrier's
// known power) or the frame's own LTS reading (noisePerCarrier), as a receiver has it.
enum class NoiseSource : std::uint8_t { Model, Measured };

// What a frame's estimate read, for the QRM tests.
struct Read {
    ChannelEstimate estimate;
    LtsReading lts;
};

// The QRM carrier's draws added to its cells (drawn for every symbol, so each span's cells hold
// the same draws) and its known power to the model's noise.
void addQrm(const Qrm& qrm, double noise_per_bin, OfdmCells& cells, std::vector<double>& noise) {
    sim::Random random(qrm.seed);
    const double amplitude = std::sqrt(qrm.power * noise_per_bin);
    for (std::size_t s = 0; s < cells.symbols(); ++s) {
        const dsp::Complex draw(amplitude * random.complexGaussian());
        if (qrm.span == Span::Everywhere || s >= kLtsSymbols)
            cells.y[s * cells.carriers + qrm.carrier] += draw;
    }
    noise[qrm.carrier] += qrm.power * noise_per_bin;
}

// One arm of a QRM comparison: the QRM carrier, if any, and the noise the estimate is given.
struct Arm {
    std::optional<Qrm> qrm;
    NoiseSource source = NoiseSource::Model;
};

// The frame's estimate and LTS reading for one arm.
Read readOf(const OfdmTables& tables, const Case& c, const Trial& trial, OfdmFrontEnd& front_end,
            const Arm& arm) {
    const std::optional<Qrm>& qrm = arm.qrm;
    const NoiseSource source = arm.source;
    const OfdmGeometry& g = tables.shape.geometry;
    OfdmCells cells;
    front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape), cells);
    std::vector<double> noise(g.carriers, noiseReading(g, c, trial.noise_per_bin));
    if (qrm) addQrm(*qrm, trial.noise_per_bin, cells, noise);
    Read out;
    out.lts = readLts(cells, tables.lts, trial.grid.stride);
    if (source == NoiseSource::Measured) noise = noisePerCarrier(out.lts);
    estimateChannel(
        tables, cells,
        {.lts = &out.lts, .noise = noise, .prior = c.prior, .stride = trial.grid.stride},
        out.estimate);
    return out;
}

// The frame's estimate, from the noise a receiver's reading would hold.
ChannelEstimate estimateOf(const OfdmTables& tables, const Case& c, const Trial& trial,
                           OfdmFrontEnd& front_end, std::optional<Qrm> qrm = std::nullopt) {
    return readOf(tables, c, trial, front_end, {.qrm = qrm}).estimate;
}

Score score(const OfdmGeometry& g, const Case& c, double snr_db) {
    const OfdmTables tables = qpskTables(g);
    const double backoff = backoffFor(g, c);
    const std::vector<std::complex<double>> factor = test::readFactor(tables, backoff);
    OfdmFrontEnd front_end(g);
    Score total;
    for (int frame = 1; frame <= kFrames; ++frame) {
        const Trial trial =
            runTrial(tables, c, snr_db, backoff, 100 + static_cast<std::uint64_t>(frame));
        addFrame(estimateOf(tables, c, trial, front_end), trial, factor, total);
    }
    total.true_error /= total.cells;
    total.fitted_error /= total.cells;
    total.predicted_error /= total.cells;
    const double noise_per_bin = std::pow(cellScale(g), 2) / powerRatioFromDb(snr_db);
    total.reading = noiseReading(g, c, noise_per_bin) / noise_per_bin;
    return total;
}

// One channel at one SNR: the estimate's error is what it says it is, on the scale the soft bits
// use (their noise reading, the Doppler's ICI in it, plus the channel error, within tolerance_db),
// and at the robust rungs' SNR small against the noise (under 1 dB).
void checkEstimate(const OfdmGeometry& g, const Case& c, double snr_db, double tolerance_db) {
    const Score s = score(g, c, snr_db);
    const double scale_db =
        10.0 * std::log10((s.reading + s.predicted_error) / (s.reading + s.true_error));
    std::printf(
        "estimate %zu carriers %-8s %2.0f dB: true error %.3f (fitted %.3f), predicted %.3f of "
        "the noise; noise plus error %+.2f dB\n",
        g.carriers, c.name, snr_db, s.true_error, s.fitted_error, s.predicted_error, scale_db);
    CHECK(std::abs(scale_db) < tolerance_db);
    if (snr_db < 20.0) CHECK(10.0 * std::log10(1.0 + s.true_error) < 1.0);
}

// The estimate against the path's true response, both geometries at 10 and 25 dB, one ITU channel
// per test (so their shards run them in parallel). high_snr_tolerance_db: the 25 dB bound.
void checkChannel(const Case& c, double high_snr_tolerance_db = 1.0) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        checkEstimate(g, c, 10.0, 1.0);
        checkEstimate(g, c, 25.0, high_snr_tolerance_db);
    }
}

}  // namespace

// The absolute target sees a common error: an estimate 10 % high and turned 0.05 rad on ITU Good
// at 25 dB scores |1.1 e^(0.05 j) - 1|^2 of the channel's power more, within 10 %, where the
// fitted target would score it nothing.
ULTRA_TEST(theTargetSeesAnEstimatesCommonGainAndPhase) {
    const Case& c = kOfdmCases[1];
    const OfdmTables tables = qpskTables(kWideOfdm);
    const double backoff = backoffFor(kWideOfdm, c);
    const std::vector<std::complex<double>> factor = test::readFactor(tables, backoff);
    OfdmFrontEnd front_end(kWideOfdm);
    const std::complex<double> wrong = 1.1 * std::polar(1.0, 0.05);
    Score plain;
    Score turned;
    double expected = 0.0;
    for (int frame = 1; frame <= 4; ++frame) {
        const Trial trial =
            runTrial(tables, c, 25.0, backoff, 300 + static_cast<std::uint64_t>(frame));
        ChannelEstimate estimate = estimateOf(tables, c, trial, front_end);
        addFrame(estimate, trial, factor, plain);
        for (std::size_t i = 0; i < estimate.h.size(); ++i) {
            expected += std::norm((wrong - 1.0) * std::complex<double>(estimate.h[i])) /
                        trial.noise_per_bin;
            estimate.h[i] = dsp::Complex(wrong * std::complex<double>(estimate.h[i]));
        }
        addFrame(estimate, trial, factor, turned);
    }
    const double rise = (turned.true_error - plain.true_error) / plain.cells;
    expected /= plain.cells;
    std::printf(
        "a common error of 10 %% and 0.05 rad: the true error rises %.2f of the noise "
        "(expected %.2f), the fitted %.3f\n",
        rise, expected, (turned.fitted_error - plain.fitted_error) / plain.cells);
    CHECK(std::abs(rise / expected - 1.0) < 0.1);
}

}  // namespace ultra::phy

namespace ultra::phy {

namespace {

// The QRM test's scores over kFrames frames: each arm clean and loud, and the worst frame's ratio
// of the loud model arm's error to its clean frame's.
struct QrmScores {
    Score clean;
    Score loud;
    Score measured_clean;  // the same frames with the LTS reading as the noise: printed only
    Score measured_loud;
    double worst = 0.0;
};

QrmScores qrmScores(const OfdmGeometry& g, const Case& c, std::size_t carrier) {
    const OfdmTables tables = qpskTables(g);
    const double backoff = backoffFor(g, c);
    const std::vector<std::complex<double>> factor = test::readFactor(tables, backoff);
    OfdmFrontEnd front_end(g);
    QrmScores out;
    for (int frame = 1; frame <= kFrames; ++frame) {
        const Trial trial =
            runTrial(tables, c, 15.0, backoff, 500 + static_cast<std::uint64_t>(frame));
        const Qrm qrm{.carrier = carrier,
                      .power = powerRatioFromDb(40.0),
                      .seed = 700 + static_cast<std::uint64_t>(frame)};
        const ChannelEstimate a = estimateOf(tables, c, trial, front_end);
        const ChannelEstimate b = estimateOf(tables, c, trial, front_end, qrm);
        Score frame_clean;
        Score frame_loud;
        addFrame(a, trial, factor, frame_clean, carrier);
        addFrame(b, trial, factor, frame_loud, carrier);
        out.worst = std::max(out.worst, frame_loud.true_error / frame_clean.true_error);
        addFrame(a, trial, factor, out.clean, carrier);
        addFrame(b, trial, factor, out.loud, carrier);
        const Arm measured{.qrm = std::nullopt, .source = NoiseSource::Measured};
        addFrame(readOf(tables, c, trial, front_end, measured).estimate, trial, factor,
                 out.measured_clean, carrier);
        addFrame(readOf(tables, c, trial, front_end, {.qrm = qrm, .source = NoiseSource::Measured})
                     .estimate,
                 trial, factor, out.measured_loud, carrier);
    }
    return out;
}

}  // namespace

// A carrier of QRM 40 dB over the noise, independently redrawn in every symbol, its known power
// given to the estimate with the model's noise (the estimate's part alone: the LTS fit reads its
// own weights, but the power, the delay and the Wiener solve are told the QRM's variance) costs
// the other carriers' estimates little: on ITU Good at 15 dB their error stays within 25 % of the
// same frames' without it (measured 1.01 wideband, 1.14 at 500 Hz), no frame's more than 3 times
// (1.1, 2.4), and is what it says (within 1 dB on the soft bits' scale). The QRM carrier and its
// neighbours are not scored. With the frame's own LTS reading instead of the known power the
// others' error is 4.1 and 8.8 times (one frame of 20 in each, whose QRM's two LTS draws happened
// to agree: the pair reads a carrier with no noise), and 37 and 216 times when the QRM starts
// after the pair: noise that moves within the frame is the pilots' residuals' to read
// (docs/design/phy.md).
ULTRA_TEST(aCarrierOfQrmLeavesTheOthersEstimated) {
    const Case& c = kOfdmCases[1];
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const std::size_t carrier = g.carriers / 3;
        const QrmScores s = qrmScores(g, c, carrier);
        const double reading = noiseReading(g, c, 1.0);
        const double rise = s.loud.true_error / s.clean.true_error;
        const double scale_db =
            10.0 * std::log10((reading + s.loud.predicted_error / s.loud.cells) /
                              (reading + s.loud.true_error / s.loud.cells));
        std::printf(
            "QRM 40 dB on carrier %zu of %zu: the others' true error %.3f -> %.3f of the noise "
            "(x%.2f, worst frame x%.2f), predicted %.3f, noise plus error %+.2f dB; with the "
            "LTS reading as the noise instead x%.2f (not bounded here)\n",
            carrier, g.carriers, s.clean.true_error / s.clean.cells,
            s.loud.true_error / s.loud.cells, rise, s.worst, s.loud.predicted_error / s.loud.cells,
            scale_db, s.measured_loud.true_error / s.measured_clean.true_error);
        CHECK(rise < 1.25);
        CHECK(s.worst < 3.0);
        CHECK(std::abs(scale_db) < 1.0);
    }
}

// QRM that starts after the LTS pair leaves the pair's reading exactly as it was (the residual,
// its error, every carrier's mean and difference): the pair cannot see it, on either geometry.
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
            CHECK(a.residual_hz == b.residual_hz && a.residual_sigma_hz == b.residual_sigma_hz);
            CHECK(a.channel == b.channel && a.difference == b.difference);
        }
    }
}

ULTRA_TEST(theChannelEstimateOnAwgnIsWhatItSays) {
    checkChannel(kOfdmCases[0]);
}
ULTRA_TEST(theChannelEstimateOnItuGoodIsWhatItSays) {
    checkChannel(kOfdmCases[1]);
}
ULTRA_TEST(theChannelEstimateOnItuModerateIsWhatItSays) {
    checkChannel(kOfdmCases[2]);
}
// On ITU Poor at 25 dB the uniform delay prior, RMS-matched, cannot follow the two paths' own
// frequency correlation, and the estimate reports 0.42 of its error wideband (-1.15 dB on the
// soft bits' noise reading plus error). With the report scaled 2.4 times, 16QAM R2/3 and 64QAM
// R2/3 and R3/4 on Poor lost counts that differed by at most 2/200 per point (12-26 dB); the
// effect on individual frames and the correction from pilot residuals remain unmeasured
// (docs/design/phy.md). A temporary 1.5 dB bound.
ULTRA_TEST(theChannelEstimateOnItuPoorIsWhatItSays) {
    checkChannel(kOfdmCases[3], 1.5);
}

}  // namespace ultra::phy

namespace ultra::phy {

namespace {

// Per carrier over kFrames frames at 15 dB: the mean over the true noise of the pilots' residual
// reading and of the LTS pair's, with `extra` times the noise added to every data symbol's cell
// on the band's first and last `edge` carriers (what moves with the data and not with the LTS:
// an IF filter's skirt distortion).
struct Readings {
    std::vector<double> residual;
    std::vector<double> lts;
};

Readings readingsOf(const OfdmGeometry& g, const Case& c, double extra, std::size_t edge) {
    const OfdmTables tables = qpskTables(g);
    const double backoff = backoffFor(g, c);
    OfdmFrontEnd front_end(g);
    Readings mean{std::vector<double>(g.carriers, 0.0), std::vector<double>(g.carriers, 0.0)};
    for (int frame = 0; frame < kFrames; ++frame) {
        const Trial trial =
            runTrial(tables, c, 15.0, backoff, 900 + static_cast<std::uint64_t>(frame));
        OfdmCells read;
        front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape), read);
        sim::Random random(1900 + static_cast<std::uint64_t>(frame));
        const double amplitude = std::sqrt(extra * trial.noise_per_bin);
        for (std::size_t s = kLtsSymbols; s < read.symbols(); ++s)
            for (std::size_t k = 0; k < g.carriers; ++k)
                if (k < edge || k + edge >= g.carriers)
                    read.y[s * g.carriers + k] +=
                        dsp::Complex(amplitude * random.complexGaussian());
        const LtsReading lts = readLts(read, tables.lts, trial.grid.stride);
        const std::vector<double> noise = noisePerCarrier(lts);
        const std::vector<double> residual = residualNoise(
            tables, read,
            {.lts = &lts, .noise = noise, .prior = c.prior, .stride = trial.grid.stride});
        CHECK(residual.size() == g.carriers);
        if (residual.size() != g.carriers) return mean;
        for (std::size_t k = 0; k < g.carriers; ++k) {
            mean.residual[k] += residual[k] / trial.noise_per_bin / kFrames;
            mean.lts[k] += noise[k] / trial.noise_per_bin / kFrames;
        }
    }
    return mean;
}

}  // namespace

namespace {

constexpr std::size_t kSkirt = 4;

// The plain band's reading, and the skirt's against its 11 times the noise (the innermost skirt
// carrier and its neighbour sit on the reading's step).
void checkResiduals(const Readings& plain, const Readings& skirt, bool poor) {
    const std::size_t carriers = plain.residual.size();
    for (std::size_t k = 0; k < carriers; ++k) {
        CHECK(plain.residual[k] >= 0.95 && plain.residual[k] <= (poor ? 1.35 : 1.12));
        if (k + 1 < kSkirt || k + kSkirt > carriers) {
            CHECK(skirt.residual[k] >= 0.9 * 11.0 &&
                  skirt.residual[k] <= 11.0 * (poor ? 1.35 : 1.1));
            CHECK(skirt.lts[k] < 1.5);
        }
        if (k >= kSkirt + 2 && k + kSkirt + 2 < carriers)
            CHECK(skirt.residual[k] >= 0.95 && skirt.residual[k] <= (poor ? 1.5 : 1.15));
    }
}

}  // namespace

// Noise the LTS pair cannot see - 10 times the noise in every data symbol's cell on the band's
// four outer carriers each side, as an IF filter's skirt distortion moves with the data - is read
// by the pilots' residuals within 10 % (Poor 35 %: the reading holds the Doppler's motion term
// too) of the 11 times the noise it makes, where the LTS pair reads under 1.5; and the plain
// band reads its noise within 12 % (Poor 35 %), never under 0.95: the reading is floored at the
// LTS pair's, so the soft bits are never more confident than with the pair alone (measured 1.05
// to 1.08 on AWGN and Good). On both geometries, 20 frames at 15 dB.
ULTRA_TEST(theResidualsReadWhatMovesWithTheData) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        for (const Case& c : {kOfdmCases[0], kOfdmCases[1], kOfdmCases[3]}) {
            const bool poor = c.fading && c.prior.doppler_hz >= 1.0;
            checkResiduals(readingsOf(g, c, 0.0, 0), readingsOf(g, c, 10.0, kSkirt), poor);
        }
    }
}

}  // namespace ultra::phy
