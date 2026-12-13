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
        const ResidualNoise reading = residualNoise(
            tables, read,
            {.lts = &lts, .noise = noise, .prior = c.prior, .stride = trial.grid.stride});
        const std::vector<double>& residual = reading.noise;
        CHECK(residual.size() == g.carriers && reading.uncovered == 0);
        if (residual.size() != g.carriers || noise.size() != g.carriers) return mean;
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

// The plain band's reading, and the skirt's against its 11 times the noise. The innermost skirt
// carrier reads it too; its neighbour inside, on the reading's step, is lumped with the skirt in
// some frames (a mean of 1.7-2.0 wideband), so it is held between its floor and 2.5.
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
// confidence; measured at most 1.04-1.08 on AWGN and Good, 1.17 and 1.31 on Poor). On both
// geometries, 20 frames at 15 dB.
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

namespace {

// A frame's inputs that fit (channelInputsFit): wideband QPSK tables, cells of the frame's size,
// a heard LTS reading, a noise per carrier, the AWGN prior, the symbol stride.
struct Inputs {
    OfdmTables tables = qpskTables(kWideOfdm);
    OfdmCells cells;
    LtsReading lts;
    std::vector<double> noise = std::vector<double>(kWideOfdm.carriers, 0.01);
    ChannelPrior prior = kOfdmCases[0].prior;
    double stride = static_cast<double>(symbolSamples(kWideOfdm));

    Inputs() {
        const std::size_t symbols = kLtsSymbols + dataSymbols(tables.shape);
        cells.carriers = kWideOfdm.carriers;
        cells.y.assign(symbols * kWideOfdm.carriers, dsp::Complex(1.0F, 0.0F));
        cells.heard.assign(symbols, 1);
        lts.heard = true;
        lts.channel.assign(kWideOfdm.carriers, dsp::Complex(1.0F, 0.0F));
        lts.difference.assign(kWideOfdm.carriers, 0.01);
    }
    ChannelInputs channel() const {
        return {.lts = &lts, .noise = noise, .prior = prior, .stride = stride};
    }
};

// Both readers refuse `bad`: no estimate (emptied, false) and no residual reading.
bool refused(const Inputs& bad) {
    ChannelEstimate estimate{.h = {dsp::Complex(1.0F, 0.0F)}, .error = {1.0}};
    const ChannelInputs channel = bad.channel();
    const bool estimated = estimateChannel(bad.tables, bad.cells, channel, estimate);
    return !channelInputsFit(bad.tables, bad.cells, channel) && !estimated && estimate.h.empty() &&
           estimate.error.empty() && residualNoise(bad.tables, bad.cells, channel).noise.empty();
}

}  // namespace

// Inputs that do not fit are refused in every build before anything is read: no LTS reading, one
// not heard or short; no noise, a short one, NaN or negative; cells of 0 or 1 symbol, of another
// carrier count or short; tables with fewer roles than the cells' data symbols; a NaN or negative
// prior; a stride of 0 or NaN. A noise of exactly 0 (digital silence) fits.
ULTRA_TEST(inputsThatDoNotFitAreRefused) {
    const Inputs good;
    CHECK(channelInputsFit(good.tables, good.cells, good.channel()));
    Inputs zero = good;
    zero.noise.assign(kWideOfdm.carriers, 0.0);
    ChannelEstimate estimate;
    CHECK(estimateChannel(zero.tables, zero.cells, zero.channel(), estimate));
    std::vector<Inputs> bad(18, good);
    bad[0].lts.heard = false;
    bad[1].lts.channel.pop_back();
    bad[2].noise.clear();
    bad[3].noise.pop_back();
    bad[4].noise[7] = std::numeric_limits<double>::quiet_NaN();
    bad[5].noise[7] = -1e-9;
    bad[6].cells.y.resize(0);
    bad[6].cells.heard.resize(0);
    bad[7].cells.y.resize(kWideOfdm.carriers);
    bad[7].cells.heard.resize(1);
    bad[8].cells.carriers = 58;
    bad[9].cells.y.pop_back();
    bad[10].tables.roles.resize(bad[10].tables.roles.size() - kWideOfdm.carriers);
    bad[11].prior.doppler_hz = std::numeric_limits<double>::quiet_NaN();
    bad[12].prior.delay_rms_s = -1e-6;
    bad[13].stride = 0.0;
    bad[14].stride = std::numeric_limits<double>::quiet_NaN();
    bad[15].noise[0] = std::numeric_limits<double>::infinity();
    bad[16].prior.doppler_hz = -0.1;
    bad[17].lts.channel.clear();
    for (std::size_t i = 0; i < bad.size(); ++i) {
        if (!refused(bad[i])) std::printf("case %zu was not refused\n", i);
        CHECK(refused(bad[i]));
    }
    const ChannelInputs none{
        .lts = nullptr, .noise = good.noise, .prior = good.prior, .stride = good.stride};
    CHECK(!channelInputsFit(good.tables, good.cells, none));
    CHECK(residualNoise(good.tables, good.cells, none).noise.empty());
}

// The residuals' coverage on a real frame (AWGN, 20 dB): every data symbol heard gives every
// carrier several residuals (uncovered 0); one heard gives one to the carriers with a pilot or
// spare cell there and none to the rest, which keep the LTS reading exactly; none heard leaves
// every carrier its LTS reading. Never empty, never below the LTS reading.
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
        for (std::size_t k = 0; k < carriers; ++k) {
            CHECK(std::isfinite(r.noise[k]) && r.noise[k] >= noise[k]);
            const bool covered = heard > 1 || (heard == 1 && tables.roles[k] < 0);
            if (!covered) CHECK(r.noise[k] == noise[k]);
        }
    }
    CHECK(known_in_first > 0 && known_in_first < carriers);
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

}  // namespace ultra::phy
