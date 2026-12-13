#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

// A frame on a known channel, one path: H_c = sqrt(P) e^(-j 2 pi c df tau). The LTS reading is
// given directly (the pair's mean, with CN(0, N_c / 2), no rotation to fit), and every pilot and
// spare cell carries CN(0, N_c): the power and the mean delay are read apart from the pair's
// rotation.
struct Frame {
    OfdmCells cells;
    LtsReading lts;
};

Frame knownChannel(const OfdmTables& tables, double power, double delay_s,
                   std::span<const double> noise, std::uint64_t seed) {
    const OfdmGeometry& g = tables.shape.geometry;
    const double spacing = carrierSpacingHz(g);
    sim::Random random(seed);
    std::vector<std::complex<double>> h(g.carriers);
    for (std::size_t c = 0; c < g.carriers; ++c)
        h[c] = std::polar(std::sqrt(power),
                          -2.0 * std::numbers::pi * static_cast<double>(c) * spacing * delay_s);
    const auto draw = [&random](double variance) {
        return std::sqrt(variance) * random.complexGaussian();
    };
    Frame f;
    f.lts.heard = true;
    for (std::size_t c = 0; c < g.carriers; ++c) {
        f.lts.channel.emplace_back(h[c] + draw(noise[c] / 2.0));
        f.lts.difference.push_back(noise[c]);
    }
    const std::size_t symbols = kLtsSymbols + dataSymbols(tables.shape);
    f.cells.carriers = g.carriers;
    f.cells.heard.assign(symbols, 1);
    for (std::size_t s = 0; s < symbols; ++s) {
        for (std::size_t c = 0; c < g.carriers; ++c) {
            const std::complex<double> x =
                s < kLtsSymbols
                    ? std::complex<double>(tables.lts[c])
                    : std::complex<double>(knownCell(tables.constellation, s - kLtsSymbols, c,
                                                     isPilot(tables.shape, s - kLtsSymbols, c)));
            f.cells.y.emplace_back(h[c] * x + draw(noise[c]));
        }
    }
    return f;
}

ChannelEstimate estimated(const OfdmTables& tables, const Frame& f, std::span<const double> noise) {
    ChannelEstimate estimate;
    CHECK(estimateChannel(tables, f.cells,
                          {.lts = &f.lts,
                           .noise = noise,
                           .prior = {.doppler_hz = 0.1, .delay_rms_s = 0.00025},
                           .stride = static_cast<double>(symbolSamples(tables.shape.geometry))},
                          estimate));
    return estimate;
}

// The frame's power and mean delay over kSeeds frames of one channel, noise `truth` in the
// cells and `stated` given to the estimate.
struct Spread {
    double delay_mean_s = 0.0;  // the error's mean
    double delay_rms_s = 0.0;   // the error's RMS
    double power_mean = 0.0;
    double power_sd = 0.0;
    bool finite = true;
};

constexpr int kSeeds = 40;
constexpr double kTau = 0.0003;

Spread spreadOf(const OfdmTables& tables, double power, std::span<const double> truth,
                std::span<const double> stated) {
    Spread out;
    double delay_squares = 0.0;
    double power_squares = 0.0;
    for (int seed = 1; seed <= kSeeds; ++seed) {
        const Frame f = knownChannel(tables, power, kTau, truth, static_cast<std::uint64_t>(seed));
        const ChannelEstimate e = estimated(tables, f, stated);
        out.finite = out.finite && std::isfinite(e.mean_delay_s) && std::isfinite(e.power);
        const double error = e.mean_delay_s - kTau;
        out.delay_mean_s += error / kSeeds;
        delay_squares += error * error / kSeeds;
        out.power_mean += e.power / kSeeds;
        power_squares += e.power * e.power / kSeeds;
    }
    out.delay_rms_s = std::sqrt(delay_squares);
    out.power_sd = std::sqrt(std::max(0.0, power_squares - out.power_mean * out.power_mean));
    return out;
}

OfdmTables wideTables() {
    return ofdmTables({.geometry = kWideOfdm,
                       .modulation = Modulation::Qpsk,
                       .pilot_spacing = 8,
                       .air_bits = std::size_t{648} * 4});
}

}  // namespace

// A known single path (300 us) on flat noise, 40 frames at 20 and 30 dB. The mean delay is the
// phase of sum_c w H_c conj(H_(c-1)) over the LTS means (noise N / 2 each, phase error variance
// N / 4 at P = 1); at high SNR the steps' errors telescope to the two end carriers', so its
// standard error is sqrt(2 N / 4) / 58 rad, over 2 pi df: 4.1 us at 20 dB, 1.3 at 30 (measured
// 3.8 and 1.1). Read unbiased (mean within 3 standard errors) and within 1.5 times that. The
// power, from 59 LTS means and the frame's pilots and spare cells, reads 1 unbiased.
ULTRA_TEST(aKnownDelayAndPowerAreReadOnFlatNoise) {
    const OfdmTables tables = wideTables();
    const std::size_t n = kWideOfdm.carriers;
    for (const double snr_db : {20.0, 30.0}) {
        const std::vector<double> noise(n, 1.0 / powerRatioFromDb(snr_db));
        const Spread s = spreadOf(tables, 1.0, noise, noise);
        const double sigma = std::sqrt(2.0 * noise[0] / 4.0) / static_cast<double>(n - 1) /
                             (2.0 * std::numbers::pi * carrierSpacingHz(kWideOfdm));
        std::printf(
            "flat noise at %.0f dB: delay error %.2f +- %.2f us (expected rms %.2f); power "
            "%.4f +- %.4f\n",
            snr_db, s.delay_mean_s * 1e6, s.delay_rms_s * 1e6, sigma * 1e6, s.power_mean,
            s.power_sd);
        CHECK(s.finite);
        CHECK(std::abs(s.delay_mean_s) < 3.0 * s.delay_rms_s / std::sqrt(kSeeds));
        CHECK(s.delay_rms_s < 1.5 * sigma);
        CHECK(std::abs(s.power_mean - 1.0) < 3.0 * s.power_sd / std::sqrt(kSeeds) + 1e-3);
    }
}

// One edge carrier 40 dB noisier, its noise stated: its step's weight P^2 / ((P + N_0 / 2)
// (P + N_1 / 2)) times its noise, sqrt(x) / (1 + x) P with x = N_0 / (2 P), is at most half a
// signal step's, so the delay moves by at most 0.5 / 58 rad RMS (29 us) and the power keeps its
// flat-noise reading (measured 6.9 and 12.6 us at 20 and 30 dB). Not stated (the noise read flat),
// the same carrier moves the power 2.7 times and the delay 233 us: why the reading matters.
ULTRA_TEST(aNoisyEdgeStatedMovesTheDelayAtMostHalfAStep) {
    const OfdmTables tables = wideTables();
    const std::size_t n = kWideOfdm.carriers;
    const double bound =
        0.5 / static_cast<double>(n - 1) / (2.0 * std::numbers::pi * carrierSpacingHz(kWideOfdm));
    for (const double snr_db : {20.0, 30.0}) {
        const std::vector<double> flat(n, 1.0 / powerRatioFromDb(snr_db));
        std::vector<double> edge = flat;
        edge[0] = powerRatioFromDb(40.0) * flat[0];
        const Spread base = spreadOf(tables, 1.0, flat, flat);
        const Spread stated = spreadOf(tables, 1.0, edge, edge);
        const Spread unstated = spreadOf(tables, 1.0, edge, flat);
        std::printf(
            "a 40 dB edge at %.0f dB: delay rms %.2f us stated (bound %.1f), %.1f not; "
            "power %.4f stated, %.3f not\n",
            snr_db, stated.delay_rms_s * 1e6, bound * 1e6, unstated.delay_rms_s * 1e6,
            stated.power_mean, unstated.power_mean);
        CHECK(stated.finite && stated.delay_rms_s < bound);
        CHECK(std::abs(stated.power_mean - 1.0) < 3.0 * base.power_sd / std::sqrt(kSeeds) + 1e-3);
        CHECK(unstated.power_mean > 1.1);
    }
}

// No channel: the power reads under the noise per bin (it is clamped at 0, so a little above 0
// on average) and the delay is finite; it means nothing there, and the estimate of no channel is
// ~0 whatever it is. A frame of exact zeros reads power 0 and delay 0.
ULTRA_TEST(noChannelReadsNoPower) {
    const OfdmTables tables = wideTables();
    const std::size_t n = kWideOfdm.carriers;
    const std::vector<double> noise(n, 0.01);
    const Spread s = spreadOf(tables, 0.0, noise, noise);
    CHECK(s.finite);
    CHECK(s.power_mean >= 0.0 && s.power_mean < noise[0]);
    const std::vector<double> zero(n, 0.0);
    const Frame silent = knownChannel(tables, 0.0, kTau, zero, 1);
    const ChannelEstimate e = estimated(tables, silent, zero);
    CHECK(e.power == 0.0 && e.mean_delay_s == 0.0);
}

}  // namespace ultra::phy
