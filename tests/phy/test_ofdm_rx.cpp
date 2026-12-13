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
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

constexpr double kRms = 0.05;
constexpr std::size_t kLead = 3000;

OfdmTables tablesFor(const OfdmGeometry& geometry, Modulation modulation) {
    return ofdmTables({.geometry = geometry,
                       .modulation = modulation,
                       .pilot_spacing = 8,
                       .air_bits = std::size_t{648} * 2});
}

// A cell of unit value reads as this in the receiver's FFT of the analytic signal: the
// modulator's scale (a real cosine's analytic signal has its full amplitude).
double cellScale(const OfdmGeometry& geometry) {
    return kRms * static_cast<double>(geometry.fft_size) *
           std::sqrt(2.0 / static_cast<double>(geometry.carriers));
}

struct Sent {
    std::vector<std::uint8_t> air;
    std::vector<float> audio;  // kLead of silence, the frame, kLead of silence
};

Sent send(const OfdmTables& tables, std::uint64_t seed) {
    sim::Random random(seed);
    Sent sent;
    sent.air.resize((tables.shape.air_bits + 7) / 8);
    for (std::uint8_t& byte : sent.air)
        byte = static_cast<std::uint8_t>(random.uniform() * 256.0);
    sent.audio.assign(kLead, 0.0F);
    ofdmModulate(tables, sent.air, kRms, sent.audio);
    sent.audio.resize(sent.audio.size() + kLead, 0.0F);
    return sent;
}

// The sent cell at frame symbol s, carrier c (the LTS pair first).
dsp::Complex sentCell(const OfdmTables& tables, std::span<const std::uint8_t> air, std::size_t s,
                      std::size_t c) {
    if (s < kLtsSymbols) return tables.lts[c];
    const std::size_t data = s - kLtsSymbols;
    const bool pilot = isPilot(tables.shape, data, c);
    // Data cells before this one: count them to find its bits.
    std::size_t index = 0;
    for (std::size_t t = 0; t <= data; ++t)
        for (std::size_t k = 0; k < (t == data ? c : tables.shape.geometry.carriers); ++k)
            index += isPilot(tables.shape, t, k) ? 0 : 1;
    const std::size_t bits = tables.constellation.bits;
    if (pilot || index * bits >= tables.shape.air_bits)
        return knownCell(tables.constellation, data, c, pilot);
    std::size_t label = 0;
    for (std::size_t b = index * bits; b < (index + 1) * bits; ++b)
        label = (label << 1U) | (b < tables.shape.air_bits ? (air[b / 8] >> (7 - b % 8)) & 1U : 0U);
    return tables.constellation.points[label];
}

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
            for (const double ppm : {0.0, 100.0, -100.0}) {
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

double meanDb(const std::vector<double>& values) {
    double sum = 0.0;
    for (const double v : values)
        sum += v;
    return 10.0 * std::log10(sum / static_cast<double>(values.size()));
}

double worstDb(const std::vector<double>& values) {
    return 10.0 * std::log10(*std::max_element(values.begin(), values.end()));
}

}  // namespace

// The read's physics: the analytic signal of a real CP-OFDM stream carries the Hilbert tails of
// every symbol boundary (the low carriers' sidelobes cross DC), so even a clean frame reads with
// an error, largest on the lowest carriers and for a window near a boundary. Pinned at the
// measured levels (docs/design/phy.md, the window's place) so that a change shows.
ULTRA_TEST(theAnalyticReadsHilbertErrorIsSmallestAtTheCpsCentre) {
    const std::vector<double> wide_edge = hilbertError(kWideOfdm, 0.0, 8);
    const std::vector<double> wide_centre = hilbertError(kWideOfdm, 48.0, 8);
    const std::vector<double> narrow_edge = hilbertError(kNarrowOfdm, 0.0, 8);
    const std::vector<double> narrow_centre = hilbertError(kNarrowOfdm, 96.0, 8);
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
                                .cfo_hz = 7.3 - residual_hz};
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

}  // namespace ultra::phy
