// The spread modem's acquisition (docs/design/phy.md, Spread robust modem): from the pilots, the
// noise of one correlation, the residual CFO and the cards' drift jointly on block energies, the
// paths (spread_paths.cpp), then the CFO to a fraction of the frame's resolution.

#include <algorithm>
#include <cmath>
#include <numbers>

#include "base/units.hpp"
#include "dsp/peak.hpp"
#include "phy/ofdm.hpp"
#include "phy/spread_frame.hpp"

namespace ultra::phy::spread {

namespace {

// Noise delays per pilot, a pulse apart, beyond every path: 4 x 320 pilots read sigma_y^2 to a
// relative standard deviation of 1 / sqrt(1280) = 2.8 % (0.12 dB), under the delay grid's loss.
constexpr std::size_t kNoiseDelays = 4;
DelayGrid gridOf(double span_samples) {
    const double half = std::ceil(span_samples / kSearchStep);
    return {.low_samples = -half * kSearchStep, .points = 2 * static_cast<std::size_t>(half) + 1};
}

// The pilots' correlations on a grid at a drift: pilots x points.
std::vector<dsp::Complex> pilotOutputs(const Code& code, const Baseband& frame,
                                       const DelayGrid& grid, double drift) {
    std::vector<dsp::Complex> out(code.pilots.size() * grid.points);
    for (std::size_t q = 0; q < code.pilots.size(); ++q) {
        for (std::size_t g = 0; g < grid.points; ++g)
            out[q * grid.points + g] =
                correlate(code, frame, code.pilots[q], grid.delaySamples(g), drift);
    }
    return out;
}

// One correlation's noise: the pilots' references at delays past every path read noise and other
// chips (a PN train, noise-like at any lag but the path's).
double noiseDelay(const Code& code, double beyond_samples, std::size_t f) {
    return beyond_samples + static_cast<double>((f + 2) * code.geometry.pulseSamples());
}

void correlationNoise(const Code& code, const Baseband& frame, double beyond_samples,
                      Paths& paths) {
    double sum = 0.0;
    std::size_t count = 0;
    for (const std::size_t slot : code.pilots) {
        if (frame.heard[slot] == 0) continue;
        for (std::size_t f = 0; f < kNoiseDelays; ++f) {
            sum +=
                std::norm(correlate(code, frame, slot, noiseDelay(code, beyond_samples, f), 0.0));
            ++count;
        }
    }
    paths.noise = count == 0 ? 0.0 : sum / static_cast<double>(count);
    paths.noise_readings = count;
}

// Each path's chips' share of the noise reading. The lag's place within a chip moves under a
// drift; the share moves 0.143-0.150 with it, 2.5 % of the chips' part at most.
void noiseShares(const Code& code, double beyond_samples, Paths& paths) {
    paths.noise_shares.assign(paths.delays_samples.size(), 0.0);
    for (std::size_t j = 0; j < paths.delays_samples.size(); ++j) {
        for (std::size_t f = 0; f < kNoiseDelays; ++f)
            paths.noise_shares[j] += chipInterference(
                code.geometry, noiseDelay(code, beyond_samples, f) - paths.delays_samples[j]);
        paths.noise_shares[j] /= static_cast<double>(kNoiseDelays);
    }
}

// Block energies at a CFO: blocks x points, each block's pilots summed coherently.
void blockEnergies(const Code& code, const Baseband& frame, PilotOutputs outputs,
                   std::array<double, 2> cfo_drift, std::vector<double>& energy) {
    std::vector<dsp::Complex> sums;
    blockSums(code, frame, outputs, cfo_drift, sums);
    energy.resize(sums.size());
    for (std::size_t n = 0; n < sums.size(); ++n)
        energy[n] = std::norm(sums[n]);
}

// The drift's shift of block b's paths in grid points: its middle pilot's start x scale x drift.
double blockShift(const Code& code, const Baseband& frame, std::size_t block, double drift) {
    const std::size_t slot =
        code.pilots[block * code.geometry.blockPilots() + code.geometry.blockPilots() / 2];
    return drift * static_cast<double>(slot * code.geometry.slotSamples()) * frame.scale /
           kSearchStep;
}

// The best delay's energy summed over the blocks, each read at its drifted place on the wide grid
// (linear between grid points). The wide grid holds every narrow delay at every drift searched,
// so no block's term is ever left out.
double driftScore(const Code& code, const Baseband& frame, std::span<const double> energy,
                  const std::array<DelayGrid, 2>& grids, double drift) {
    const auto& [narrow, wide] = grids;
    const std::size_t blocks = energy.size() / wide.points;
    const double offset = (narrow.low_samples - wide.low_samples) / kSearchStep;
    std::vector<double> sum(narrow.points, 0.0);
    for (std::size_t b = 0; b < blocks; ++b) {
        const double at = offset + blockShift(code, frame, b, drift);
        const auto whole = static_cast<std::size_t>(std::floor(at));
        const double frac = at - std::floor(at);
        const double* row = energy.data() + b * wide.points + whole;
        for (std::size_t g = 0; g < narrow.points; ++g)
            sum[g] += (1.0 - frac) * row[g] + frac * row[g + 1];
    }
    return *std::ranges::max_element(sum);
}

struct Coarse {
    double cfo_hz = 0.0;
    double drift = 0.0;
};

struct Steps {
    double cfo_hz;
    std::ptrdiff_t cfos;
    double drift;
    std::ptrdiff_t drifts;
};

// Steps of the joint search: the CFO a quarter of a block's resolution, the drift such that half
// a step moves the frame's end by 2 samples (0.074 dB, the delay grid's own loss).
Steps stepsOf(const Code& code, const Baseband& frame, const RobustFrameRead& read) {
    const double block_s = static_cast<double>(code.geometry.blockPilots()) *
                           code.geometry.pilotSeconds() * frame.scale;
    const double cfo_step = 1.0 / (4.0 * block_s);
    const double frame_samples =
        static_cast<double>(code.slots * code.geometry.slotSamples()) * frame.scale;
    const double drift_step = kSearchStep / frame_samples;
    // Whole steps that end exactly on each span's edges, none longer than its bound.
    const auto cfos = static_cast<std::ptrdiff_t>(std::ceil(read.cfo_span_hz / cfo_step));
    const auto drifts =
        static_cast<std::ptrdiff_t>(std::ceil(fractionFromPpm(read.drift_span_ppm) / drift_step));
    return {.cfo_hz = cfos == 0 ? cfo_step : read.cfo_span_hz / static_cast<double>(cfos),
            .cfos = cfos,
            .drift = drifts == 0
                         ? 0.0
                         : fractionFromPpm(read.drift_span_ppm) / static_cast<double>(drifts),
            .drifts = drifts};
}

// Every (CFO, drift) on the steps' grid; the drift refined on a parabola at the best CFO.
Coarse coarseSearch(const Code& code, const Baseband& frame, std::span<const dsp::Complex> outputs,
                    const std::array<DelayGrid, 2>& grids, const Steps& steps) {
    Coarse best;
    double best_score = -1.0;
    std::ptrdiff_t best_k = 0;
    std::vector<double> energy;
    for (std::ptrdiff_t i = -steps.cfos; i <= steps.cfos; ++i) {
        const double cfo = steps.cfo_hz * static_cast<double>(i);
        blockEnergies(code, frame, {outputs, grids[1].points}, {cfo, 0.0}, energy);
        for (std::ptrdiff_t k = -steps.drifts; k <= steps.drifts; ++k) {
            const double drift = steps.drift * static_cast<double>(k);
            const double score = driftScore(code, frame, energy, grids, drift);
            if (score > best_score) {
                best_score = score;
                best = {.cfo_hz = cfo, .drift = drift};
                best_k = k;
            }
        }
    }
    // A drift on the span's edge has no neighbour past it to fit a parabola through.
    if (std::abs(best_k) >= steps.drifts) return best;
    blockEnergies(code, frame, {outputs, grids[1].points}, {best.cfo_hz, 0.0}, energy);
    const auto score = [&](double drift) { return driftScore(code, frame, energy, grids, drift); };
    best.drift += steps.drift * dsp::parabolicPeak(score(best.drift - steps.drift), best_score,
                                                   score(best.drift + steps.drift));
    return best;
}

// The CFO to a fraction of the frame's resolution: the whole frame's pilots summed coherently on
// every path (the maximum-likelihood frequency of a channel at rest), on a grid of an eighth of
// 1 / T_frame across one coarse step either way, then a parabola.
double fineCfo(const Code& code, const Baseband& frame, const Paths& paths, double coarse_step) {
    const double frame_s =
        static_cast<double>(code.slots) * code.geometry.slotSeconds() * frame.scale;
    const double step = 1.0 / (8.0 * frame_s);
    const auto points = static_cast<std::ptrdiff_t>(std::ceil(coarse_step / step));
    std::vector<dsp::Complex> outputs;
    for (const double delay_samples : paths.delays_samples)
        for (const std::size_t slot : code.pilots)
            outputs.push_back(correlate(code, frame, slot, delay_samples, paths.drift));
    const auto score = [&](double cfo) {
        double sum = 0.0;
        for (std::size_t i = 0; i < paths.delays_samples.size(); ++i) {
            std::complex<double> s{};
            for (std::size_t q = 0; q < code.pilots.size(); ++q)
                s += std::complex<double>(outputs[i * code.pilots.size() + q]) *
                     std::polar(1.0, -2.0 * std::numbers::pi * cfo *
                                         slotSeconds(code, frame, code.pilots[q], paths.drift));
            sum += std::norm(s);
        }
        return sum;
    };
    double best = paths.cfo_hz;
    double best_score = -1.0;
    for (std::ptrdiff_t i = -points; i <= points; ++i) {
        const double cfo = paths.cfo_hz + step * static_cast<double>(i);
        const double value = score(cfo);
        if (value > best_score) {
            best_score = value;
            best = cfo;
        }
    }
    return best + step * dsp::parabolicPeak(score(best - step), best_score, score(best + step));
}

}  // namespace

double pathSpanSamples(const RobustFrameRead& read) {
    return read.timing_span_samples + static_cast<double>(kDesignDelaySamples);
}

namespace {
// The drift's reach at the frame's end, receiver samples, and one grid step to spare.
double driftReach(const Code& code, const RobustFrameRead& read) {
    const double frame_samples = static_cast<double>(code.slots * code.geometry.slotSamples()) *
                                 read.stride / static_cast<double>(kRobustSymbolSamples);
    return fractionFromPpm(read.drift_span_ppm) * frame_samples + kSearchStep;
}
}  // namespace

std::array<double, 2> frameReach(const Code& code, const RobustFrameRead& read) {
    const double wide_samples = pathSpanSamples(read) + driftReach(code, read) + kSearchStep;
    const double noise_samples =
        static_cast<double>((kNoiseDelays + 2) * code.geometry.pulseSamples());
    return {wide_samples + 1.0, wide_samples + noise_samples +
                                    static_cast<double>(code.geometry.referenceSamples()) + 1.0};
}

void acquire(const Code& code, const Baseband& frame, const RobustFrameRead& read, Paths& paths) {
    const double span_samples = pathSpanSamples(read);
    const std::array<DelayGrid, 2> grids{
        gridOf(span_samples), gridOf(span_samples + driftReach(code, read) + kSearchStep)};
    const std::vector<dsp::Complex> wide = pilotOutputs(code, frame, grids[1], 0.0);
    const double beyond_samples = grids[1].delaySamples(grids[1].points - 1);
    correlationNoise(code, frame, beyond_samples, paths);
    const Steps steps = stepsOf(code, frame, read);
    const Coarse coarse = coarseSearch(code, frame, wide, grids, steps);
    const std::vector<dsp::Complex> narrow = pilotOutputs(code, frame, grids[0], coarse.drift);
    NarrowSearch search{.grid = grids[0],
                        .sums = {},
                        .cfo_hz = coarse.cfo_hz,
                        .drift = coarse.drift,
                        .drift_step = steps.drift};
    blockSums(code, frame, {narrow, grids[0].points}, {coarse.cfo_hz, coarse.drift}, search.sums);
    findPaths(code, frame, search, paths);
    noiseShares(code, beyond_samples, paths);
    paths.cfo_hz = coarse.cfo_hz;
    paths.cfo_hz = fineCfo(code, frame, paths, steps.cfo_hz);
}

}  // namespace ultra::phy::spread
