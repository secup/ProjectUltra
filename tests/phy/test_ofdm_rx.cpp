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
#include "channel.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "dsp/fft.hpp"
#include "ofdm_sent.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

using test::cellScale;
using test::kLead;
using test::kRms;
using test::meanDb;
using test::send;
using test::Sent;
using test::sentCell;
using test::tablesFor;
using test::worstDb;

// A frame as an ideal transmitter on its own clock would put it in the receiver's analytic span:
// each symbol's own periodic function, scaled to cellScale, evaluated at the receiver's samples
// that fall in that symbol. Symbol s's body starts at first + cp + s * stride, and one transmitter
// sample lasts stride / symbolSamples receiver samples. No Hilbert tails (the read's physics, a
// test of its own): this is the front end's arithmetic alone. Moved up by cfo_hz.
std::vector<dsp::Complex> idealFrame(const OfdmTables& tables, std::span<const std::uint8_t> air,
                                     const OfdmGridRead& grid, std::size_t length) {
    const OfdmGeometry& g = tables.shape.geometry;
    const double ratio = grid.stride / static_cast<double>(symbolSamples(g));
    const std::size_t symbols = kLtsSymbols + dataSymbols(tables.shape);
    std::vector<dsp::Complex> out(length);
    for (std::size_t s = 0; s < symbols; ++s) {
        const double body = grid.first + static_cast<double>(s) * grid.stride +
                            static_cast<double>(g.cp_samples) * ratio;
        const double from = body - static_cast<double>(g.cp_samples) * ratio;
        const double to = body + static_cast<double>(g.fft_size) * ratio;
        for (auto n = static_cast<std::size_t>(std::ceil(from)); static_cast<double>(n) < to; ++n) {
            const double t = (static_cast<double>(n) - body) / ratio;  // transmitter samples
            std::complex<double> sum = 0.0;
            for (std::size_t c = 0; c < g.carriers; ++c) {
                const double turns =
                    static_cast<double>(carrierBin(g, c)) * t / static_cast<double>(g.fft_size);
                sum += std::complex<double>(sentCell(tables, air, s, c)) *
                       std::polar(1.0, 2.0 * std::numbers::pi * turns);
            }
            const double cfo_turns = grid.cfo_hz * static_cast<double>(n) / kSampleRateHz;
            sum *= cellScale(g) / static_cast<double>(g.fft_size) *
                   std::polar(1.0, 2.0 * std::numbers::pi * cfo_turns);
            out[n] = dsp::Complex(sum);
        }
    }
    return out;
}

// Each carrier's ratio of its read cells to its sent cells, from the first symbol, in `commons`;
// returns the largest relative distance of any heard cell's ratio from its carrier's, and of any
// unheard cell from 0.
double worstRatioSpread(const OfdmTables& tables, std::span<const std::uint8_t> air,
                        const OfdmCells& cells, std::vector<dsp::Complex>& commons) {
    commons.resize(cells.carriers);
    for (std::size_t c = 0; c < cells.carriers; ++c)
        commons[c] = cells.at(0, c) / sentCell(tables, air, 0, c);
    double worst = 0.0;
    for (std::size_t s = 0; s < cells.symbols(); ++s) {
        for (std::size_t c = 0; c < cells.carriers; ++c) {
            const dsp::Complex ratio = cells.heard[s] == 0
                                           ? commons[c] + cells.at(s, c)
                                           : cells.at(s, c) / sentCell(tables, air, s, c);
            worst = std::max(
                worst, static_cast<double>(std::abs(ratio - commons[c]) / std::abs(commons[c])));
        }
    }
    return worst;
}

// The third data symbol (silenced) is unheard and the rest heard; every heard cell is its sent
// cell times its carrier's factor, of the cell scale's size; the carriers' factors differ only by
// the clock's drift.
void checkCells(const OfdmTables& tables, std::span<const std::uint8_t> air, const OfdmCells& cells,
                double ppm) {
    const OfdmGeometry& g = tables.shape.geometry;
    for (std::size_t s = 0; s < cells.symbols(); ++s)
        CHECK((cells.heard[s] == 0) == (s == kLtsSymbols + 2));
    // A drifting clock scales every carrier's frequency by its ratio: carrier b sits
    // b (ratio - 1) bins off, reads pi b (ratio - 1) late (the same in every symbol, a fixed
    // shift the channel estimate takes) and leaks into its neighbours, an interference of
    // (pi b (ratio - 1))^2 / 3 of the cell's power: -39 dB on the top carrier at 100 ppm.
    // Bounded at six times its deviation: the largest of a frame's cells, against a carrier's
    // first cell that has its own.
    const double drift = std::numbers::pi * static_cast<double>(carrierBin(g, g.carriers - 1)) *
                         std::abs(ppm) * 1e-6;
    const double tolerance = 1e-4 + 6.0 * drift / std::sqrt(3.0);
    std::vector<dsp::Complex> commons;
    CHECK(worstRatioSpread(tables, air, cells, commons) < tolerance);
    for (std::size_t c = 0; c < g.carriers; ++c) {
        const double bins = static_cast<double>(carrierBin(g, c) - carrierBin(g, 0));
        CHECK(std::abs(std::arg(commons[c] / commons[0])) <=
              std::numbers::pi * bins * std::abs(ppm) * 1e-6 + 2.0 * tolerance);
        CHECK_NEAR(std::abs(commons[c]) / cellScale(g), 1.0, tolerance);
    }
}

}  // namespace

// The front end's arithmetic: an ideal frame at any fraction of a sample, any window place in the
// CP, a CFO and a drifting clock reads back, every cell, as the sent cell times one common
// factor of the cell scale's size; a symbol of digital silence reads as unheard.
ULTRA_TEST(theFrontEndReadsTheSentCellsAtAnyFractionWindowAndClock) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const OfdmTables tables = tablesFor(g, Modulation::Qam16);
        const Sent sent = send(tables, 5);
        const std::size_t symbols = kLtsSymbols + dataSymbols(tables.shape);
        OfdmFrontEnd front_end(g);
        for (const double fraction : {0.0, 0.37, 0.81}) {
            for (const double ppm : {0.0, 100.0, -100.0, 200.0, -200.0}) {
                const OfdmGridRead grid{
                    .first = static_cast<double>(kLead) + fraction,
                    .stride = static_cast<double>(symbolSamples(g)) * (1.0 + ppm * 1e-6),
                    .cfo_hz = 7.3,
                    .backoff = fraction * static_cast<double>(g.cp_samples)};
                std::vector<dsp::Complex> analytic =
                    idealFrame(tables, sent.air, grid, sent.audio.size());
                // Digital silence over the third data symbol's window.
                const auto silent = static_cast<std::size_t>(
                    grid.first + static_cast<double>(kLtsSymbols + 2) * grid.stride);
                std::fill_n(analytic.begin() + static_cast<std::ptrdiff_t>(silent),
                            symbolSamples(g) + 2, dsp::Complex{});
                OfdmCells cells;
                front_end.read(grid, analytic, symbols, cells);
                checkCells(tables, sent.air, cells, ppm);
            }
        }
    }
}

namespace {

// The read's error over its cells' ideal values, per carrier, mean |error|^2 / |cell|^2 over the
// interior symbols of `frames` random frames: the real modulator through the analytic filter.
std::vector<double> hilbertError(const OfdmGeometry& g, double backoff, int frames) {
    const OfdmTables tables = tablesFor(g, Modulation::Qam16);
    const std::size_t symbols = kLtsSymbols + dataSymbols(tables.shape);
    OfdmFrontEnd front_end(g);
    std::vector<double> error(g.carriers, 0.0);
    for (int seed = 1; seed <= frames; ++seed) {
        const Sent sent = send(tables, static_cast<std::uint64_t>(seed));
        dsp::AnalyticFilter filter(test::kAnalytic, kSampleRateHz);
        std::vector<dsp::Complex> analytic(sent.audio.size());
        filter.process(sent.audio, analytic);
        OfdmCells cells;
        front_end.read({.first = static_cast<double>(kLead + filter.delaySamples()),
                        .stride = static_cast<double>(symbolSamples(g)),
                        .cfo_hz = 0.0,
                        .backoff = backoff},
                       analytic, symbols, cells);
        for (std::size_t s = 1; s + 1 < symbols; ++s) {
            for (std::size_t c = 0; c < g.carriers; ++c) {
                const dsp::Complex want =
                    static_cast<float>(cellScale(g)) * sentCell(tables, sent.air, s, c);
                error[c] +=
                    static_cast<double>(std::norm(cells.at(s, c) - want) / std::norm(want)) /
                    static_cast<double>((symbols - 2) * static_cast<std::size_t>(frames));
            }
        }
    }
    return error;
}

}  // namespace

// The read's physics: the analytic signal of a real CP-OFDM stream carries the Hilbert tails of
// every symbol boundary (the low carriers' sidelobes cross DC), so even a clean frame reads with
// an error, largest on the lowest carriers and for a window near a boundary. Pinned at the
// measured levels (docs/design/phy.md, the window's place) so that a change shows.
ULTRA_TEST(theAnalyticReadsHilbertErrorIsSmallestAtTheCpsCentre) {
    const std::vector<double> wide_edge = hilbertError(kWideOfdm, 0.0, 8);
    const std::vector<double> wide_centre =
        hilbertError(kWideOfdm, static_cast<double>(kWideOfdm.cp_samples) / 2.0, 8);
    const std::vector<double> narrow_edge = hilbertError(kNarrowOfdm, 0.0, 8);
    const std::vector<double> narrow_centre =
        hilbertError(kNarrowOfdm, static_cast<double>(kNarrowOfdm.cp_samples) / 2.0, 8);
    std::printf(
        "Hilbert error, mean / worst carrier: wide %.1f / %.1f dB at 0, %.1f / %.1f dB at "
        "the centre; 500 Hz %.1f / %.1f, %.1f / %.1f\n",
        meanDb(wide_edge), worstDb(wide_edge), meanDb(wide_centre), worstDb(wide_centre),
        meanDb(narrow_edge), worstDb(narrow_edge), meanDb(narrow_centre), worstDb(narrow_centre));
    CHECK(meanDb(wide_centre) < meanDb(wide_edge) - 4.0);
    CHECK(meanDb(wide_centre) < -37.0 && worstDb(wide_centre) < -27.0);
    CHECK(meanDb(narrow_centre) < -55.0);
}

namespace {

struct LtsScore {
    double mean_residual_hz = 0.0;
    double z_variance = 0.0;     // (reading - truth) / its standard error, squared, averaged
    double noise_ratio = 0.0;    // mean difference over the true noise per bin
    double channel_error = 0.0;  // mean |channel - truth|^2 over the true noise per bin
    int significant = 0;
};

// The LTS reading over `frames` AWGN frames at a per-carrier SNR, the frame read `residual_hz`
// off its true CFO.
LtsScore scoreLts(const OfdmGeometry& g, double snr_db, double residual_hz, int frames,
                  std::uint64_t noise_seeds = 1000) {
    const OfdmTables tables = tablesFor(g, Modulation::Qpsk);
    // A unit cell reads as cellScale; real noise sigma reads as 4 N sigma^2 per bin.
    const double noise_per_bin = std::pow(cellScale(g), 2) / powerRatioFromDb(snr_db);
    const double sigma = std::sqrt(noise_per_bin / (4.0 * static_cast<double>(g.fft_size)));
    OfdmFrontEnd front_end(g);
    LtsScore score;
    double count = 0.0;
    for (int seed = 1; seed <= frames; ++seed) {
        const Sent sent = send(tables, static_cast<std::uint64_t>(seed));
        const sim::Random random(noise_seeds + static_cast<std::uint64_t>(seed));
        const sim::PathConfig path{.gain = 1.0, .fading = {}, .dial_offset_hz = 7.3};
        const test::Received received = test::throughChannel(sent.audio, path, sigma, random);
        const OfdmGridRead grid{.first = static_cast<double>(kLead) + received.delay,
                                .stride = static_cast<double>(symbolSamples(g)),
                                .cfo_hz = 7.3 - residual_hz,
                                .backoff = static_cast<double>(defaultOfdmAdvance(g))};
        OfdmCells cells;
        front_end.read(grid, received.analytic, kLtsSymbols, cells);
        const LtsReading reading =
            readLts(cells, tables.lts, static_cast<double>(symbolSamples(g)));
        // The truth: the same frame through the same path without noise.
        const test::Received clean = test::throughChannel(sent.audio, path, 0.0, random);
        front_end.read(grid, clean.analytic, kLtsSymbols, cells);
        const LtsReading truth = readLts(cells, tables.lts, static_cast<double>(symbolSamples(g)));
        score.mean_residual_hz += reading.residual_hz / frames;
        score.z_variance +=
            std::pow((reading.residual_hz - residual_hz) / reading.residual_sigma_hz, 2) / frames;
        score.significant += reading.significant ? 1 : 0;
        for (std::size_t c = 0; c < g.carriers; ++c) {
            score.noise_ratio += reading.difference[c] / noise_per_bin;
            score.channel_error +=
                static_cast<double>(std::norm(reading.channel[c] - truth.channel[c])) /
                noise_per_bin;
            count += 1.0;
        }
    }
    score.noise_ratio /= count;
    score.channel_error /= count;
    return score;
}

}  // namespace

// The LTS pair reads a residual CFO the frame was not given, with a standard error that is its
// true spread, and reads the noise per bin and the channel to their stated accuracy.
// The standard error comes from the N_c carriers' own spread, so (reading - truth) / error is
// Student's t with N_c - 1 degrees of freedom, its square of mean nu / (nu - 2), and the fitted
// angle's lost degree of freedom makes the spread N_c / (N_c - 1) small: E[z^2] = N_c / (N_c - 3).
ULTRA_TEST(theLtsPairReadsTheResidualAndTheNoise) {
    constexpr int kFrames = 200;
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const LtsScore score = scoreLts(g, 10.0, 2.0, kFrames);
        const auto carriers = static_cast<double>(g.carriers);
        const double nu = carriers - 1.0;
        const double t2 = nu / (nu - 2.0);
        const double t4 = 3.0 * nu * nu / ((nu - 2.0) * (nu - 4.0));
        const double expected = carriers / (carriers - 3.0);
        const double standard_error = std::sqrt((t4 - t2 * t2) / kFrames);
        CHECK_NEAR(score.mean_residual_hz, 2.0, 0.05);
        CHECK_NEAR(score.z_variance, expected, 4.0 * standard_error);
        CHECK(score.significant == kFrames);
        CHECK_NEAR(score.noise_ratio, 1.0, 0.05);
        CHECK_NEAR(score.channel_error, 0.5, 0.05);
        const LtsScore none = scoreLts(g, 10.0, 0.0, kFrames, 5000);
        CHECK(none.significant <= 4);  // 0.27 % false alarms: 0.5 expected
    }
}

namespace {

// An LTS pair as read: the first symbol's cells the LTS's own, the second's turned by `turn`.
OfdmCells ltsPair(std::span<const dsp::Complex> lts, std::span<const dsp::Complex> turn) {
    OfdmCells cells;
    cells.carriers = lts.size();
    cells.heard = {1, 1};
    cells.y.resize(2 * lts.size());
    for (std::size_t c = 0; c < lts.size(); ++c) {
        cells.y[c] = lts[c];
        cells.y[lts.size() + c] = turn[c] * lts[c];
    }
    return cells;
}

}  // namespace

// The rotation's validity is carried apart from its error (docs/design/rx.md, OFDM step 3). A
// cancelling sum has no angle: invalid, its residual and error NaN, nothing significant, the
// channel and the difference still read. A coherent pair has an angle and an error of 0: valid,
// a quarter turn reading fs / (4 stride), 10.417 Hz wideband. Its slightly perturbed twin (every
// carrier 0.01 rad off, alternately: one carrier alone would be weighted out by the refit, its
// difference the only nonzero one) reads the same within the perturbation, with an error above
// 0. A coherent 0 is a measured 0, valid and not significant: significance is evidence of a
// residual, so its test is strict and a 0 at an error of 0 is none. An unheard symbol reads
// nothing.
ULTRA_TEST(theLtsRotationsValidityIsApartFromItsError) {
    const double stride = static_cast<double>(symbolSamples(kWideOfdm));
    {
        // Four carriers turned +i, -i, +i, -i: their differences alike, so every fit weighs them
        // alike and the sum stays exactly 0.
        const std::vector<dsp::Complex> lts(4, dsp::Complex{1.0F, 0.0F});
        const std::vector<dsp::Complex> turn{
            {0.0F, 1.0F}, {0.0F, -1.0F}, {0.0F, 1.0F}, {0.0F, -1.0F}};
        const LtsReading r = readLts(ltsPair(lts, turn), lts, stride);
        CHECK(r.heard && !r.rotation_valid && !r.significant);
        CHECK(std::isnan(r.residual_hz) && std::isnan(r.residual_sigma_hz));
        CHECK(r.channel.size() == 4 && r.difference.size() == 4);
        for (const double d : r.difference)
            CHECK(std::isfinite(d) && d > 0.0);
    }
    const std::vector<dsp::Complex> lts(kWideOfdm.carriers, dsp::Complex{1.0F, 0.0F});
    const std::vector<dsp::Complex> turn(kWideOfdm.carriers, dsp::Complex{0.0F, 1.0F});
    const double quarter_hz = kSampleRateHz / (4.0 * stride);
    // One quarter cycle per 24 ms wide symbol.
    CHECK_NEAR(quarter_hz, 0.25 / 0.024, 1e-8);
    {
        const LtsReading r = readLts(ltsPair(lts, turn), lts, stride);
        CHECK(r.heard && r.rotation_valid && r.significant);
        CHECK_NEAR(r.residual_hz, quarter_hz, 1e-9);
        CHECK(r.residual_sigma_hz >= 0.0 && r.residual_sigma_hz < 1e-6);
    }
    {
        std::vector<dsp::Complex> twin(kWideOfdm.carriers);
        for (std::size_t c = 0; c < twin.size(); ++c)
            twin[c] = std::polar(
                1.0F, static_cast<float>(std::numbers::pi / 2.0 + (c % 2 == 0 ? 0.01 : -0.01)));
        const LtsReading r = readLts(ltsPair(lts, twin), lts, stride);
        CHECK(r.heard && r.rotation_valid && r.significant);
        CHECK_NEAR(r.residual_hz, quarter_hz,
                   0.01 * kSampleRateHz / (2.0 * std::numbers::pi * stride));
        CHECK(r.residual_sigma_hz > 0.0);
    }
    {
        const std::vector<dsp::Complex> still(kWideOfdm.carriers, dsp::Complex{1.0F, 0.0F});
        const LtsReading r = readLts(ltsPair(lts, still), lts, stride);
        CHECK(r.heard && r.rotation_valid && !r.significant);
        CHECK(r.residual_hz == 0.0 && r.residual_sigma_hz == 0.0);
    }
    {
        OfdmCells cells = ltsPair(lts, turn);
        cells.heard[1] = 0;
        const LtsReading r = readLts(cells, lts, stride);
        CHECK(!r.heard && !r.rotation_valid && !r.significant);
        CHECK(std::isnan(r.residual_hz) && std::isnan(r.residual_sigma_hz));
    }
}

}  // namespace ultra::phy
