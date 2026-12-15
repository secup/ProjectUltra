// The spread modem's acquisition (docs/design/phy.md, Spread robust modem): from the pilots, the
// noise of one correlation, the residual CFO and the cards' drift jointly on block energies, the
// paths by matching pursuit against the noise law, each path to the sample, then the CFO to a
// fraction of the frame's resolution.

#include <algorithm>
#include <cmath>
#include <numbers>

#include "base/design_channel.hpp"
#include "phy/ofdm.hpp"
#include "phy/spread_frame.hpp"

namespace ultra::phy::spread {

namespace {

// A delay grid step of 4 samples leaves a path at most 2 samples off a grid point: the pulse's
// correlation there is 0.9915, 0.074 dB.
constexpr double kSearchStep = 4.0;
// The pilots summed coherently per block: within half the design channel's coherence time,
// 1 / (2 pi sigma_f) with ITU Poor's sigma_f = spread / 2 = 0.5 Hz: 0.159 s, 4 pilots of 32 ms.
constexpr double kDesignSigmaHz = kItuPoor.spread_hz / 2.0;
constexpr double kPilotSeconds = static_cast<double>(kSpreadPilotPeriod) * kSlotSeconds;
const auto kBlockPilots = static_cast<std::size_t>(
    std::floor(1.0 / (4.0 * std::numbers::pi * kDesignSigmaHz) / kPilotSeconds));
// The CFO step a quarter of a block's resolution: a CFO half a step off loses sinc^2(1/8), 0.11 dB.
// Noise delays per pilot, a pulse apart, beyond every path.
constexpr std::size_t kNoiseDelays = 4;
// A noise-only delay passes for a path at most this often per frame (the 0.27 % convention).
constexpr double kFalseAlarm = 0.0027;

struct Grid {
    double low = 0.0;
    std::size_t points = 0;
    double delay(std::size_t g) const { return low + kSearchStep * static_cast<double>(g); }
};

Grid gridOf(double span) {
    const double half = std::ceil(span / kSearchStep);
    return {.low = -half * kSearchStep, .points = 2 * static_cast<std::size_t>(half) + 1};
}

// The upper-tail standard normal quantile: Q(z) = p by bisection on erfc.
double upperNormal(double p) {
    double low = 0.0;
    double high = 40.0;
    for (int i = 0; i < 100; ++i) {
        const double mid = 0.5 * (low + high);
        (0.5 * std::erfc(mid / std::numbers::sqrt2) > p ? low : high) = mid;
    }
    return 0.5 * (low + high);
}

// The pilots' correlations on a grid at a drift: pilots x points.
std::vector<dsp::Complex> pilotOutputs(const Code& code, const Baseband& frame, const Grid& grid,
                                       double drift) {
    std::vector<dsp::Complex> out(code.pilots.size() * grid.points);
    for (std::size_t q = 0; q < code.pilots.size(); ++q) {
        for (std::size_t g = 0; g < grid.points; ++g)
            out[q * grid.points + g] = correlate(code, frame, code.pilots[q], grid.delay(g), drift);
    }
    return out;
}

// One correlation's noise: the pilots' references at delays past every path read noise and other
// chips (a PN train, noise-like at any lag but the path's).
double correlationNoise(const Code& code, const Baseband& frame, double beyond) {
    double sum = 0.0;
    std::size_t count = 0;
    for (const std::size_t slot : code.pilots) {
        if (frame.heard[slot] == 0) continue;
        for (std::size_t f = 0; f < kNoiseDelays; ++f) {
            const double delay = beyond + static_cast<double>((f + 2) * kPulseSamples);
            sum += std::norm(correlate(code, frame, slot, delay, 0.0));
            ++count;
        }
    }
    return count == 0 ? 0.0 : sum / static_cast<double>(count);
}

// Block energies at a CFO: blocks x points, each block's pilots summed coherently.
void blockEnergies(const Code& code, const Baseband& frame, std::span<const dsp::Complex> outputs,
                   double cfo_hz, double drift, std::size_t points, std::vector<double>& energy) {
    const std::size_t blocks = code.pilots.size() / kBlockPilots;
    energy.assign(blocks * points, 0.0);
    std::vector<dsp::Complex> sum(points);
    for (std::size_t b = 0; b < blocks; ++b) {
        std::ranges::fill(sum, dsp::Complex{});
        for (std::size_t q = b * kBlockPilots; q < (b + 1) * kBlockPilots; ++q) {
            const double phase =
                -2.0 * std::numbers::pi * cfo_hz * slotSeconds(frame, code.pilots[q], drift);
            const dsp::Complex turn(static_cast<float>(std::cos(phase)),
                                    static_cast<float>(std::sin(phase)));
            for (std::size_t g = 0; g < points; ++g)
                sum[g] += outputs[q * points + g] * turn;
        }
        for (std::size_t g = 0; g < points; ++g)
            energy[b * points + g] = std::norm(sum[g]);
    }
}

// The drift's shift of block b's paths in grid points: its middle pilot's start x scale x drift.
double blockShift(const Code& code, const Baseband& frame, std::size_t block, double drift) {
    const std::size_t slot = code.pilots[block * kBlockPilots + kBlockPilots / 2];
    return drift * static_cast<double>(slot * kSpreadSlotSamples) * frame.scale / kSearchStep;
}

// The best delay's energy summed over the blocks, each read at its drifted place on the wide grid
// (linear between grid points). The wide grid holds every narrow delay at every drift searched,
// so no block's term is ever left out.
double driftScore(const Code& code, const Baseband& frame, std::span<const double> energy,
                  const std::array<Grid, 2>& grids, double drift) {
    const auto& [narrow, wide] = grids;
    const std::size_t blocks = energy.size() / wide.points;
    const double offset = (narrow.low - wide.low) / kSearchStep;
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

// A parabola's peak through three equally spaced scores, in steps from the middle (|x| <= 1/2).
double parabolicPeak(double left, double middle, double right) {
    const double curvature = left - 2.0 * middle + right;
    if (curvature >= 0.0) return 0.0;
    return std::clamp(0.5 * (left - right) / curvature, -0.5, 0.5);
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
Steps stepsOf(const Code& code, const Baseband& frame, const SpreadRead& read) {
    const double block_s = static_cast<double>(kBlockPilots) * kPilotSeconds * frame.scale;
    const double cfo_step = 1.0 / (4.0 * block_s);
    const double frame_samples = static_cast<double>(code.slots * kSpreadSlotSamples) * frame.scale;
    const double drift_step = kSearchStep / frame_samples;
    // Whole steps that end exactly on each span's edges, none longer than its bound.
    const auto cfos = static_cast<std::ptrdiff_t>(std::ceil(read.cfo_span_hz / cfo_step));
    const auto drifts =
        static_cast<std::ptrdiff_t>(std::ceil(read.drift_span_ppm * 1e-6 / drift_step));
    return {.cfo_hz = cfos == 0 ? cfo_step : read.cfo_span_hz / static_cast<double>(cfos),
            .cfos = cfos,
            .drift = drifts == 0 ? 0.0 : read.drift_span_ppm * 1e-6 / static_cast<double>(drifts),
            .drifts = drifts};
}

// Every (CFO, drift) on the steps' grid; the drift refined on a parabola at the best CFO.
Coarse coarseSearch(const Code& code, const Baseband& frame, std::span<const dsp::Complex> outputs,
                    const std::array<Grid, 2>& grids, const Steps& steps) {
    Coarse best;
    double best_score = -1.0;
    std::vector<double> energy;
    for (std::ptrdiff_t i = -steps.cfos; i <= steps.cfos; ++i) {
        const double cfo = steps.cfo_hz * static_cast<double>(i);
        blockEnergies(code, frame, outputs, cfo, 0.0, grids[1].points, energy);
        for (std::ptrdiff_t k = -steps.drifts; k <= steps.drifts; ++k) {
            const double drift = steps.drift * static_cast<double>(k);
            const double score = driftScore(code, frame, energy, grids, drift);
            if (score > best_score) {
                best_score = score;
                best = {.cfo_hz = cfo, .drift = drift};
            }
        }
    }
    const double edge = steps.drift * static_cast<double>(steps.drifts);
    if (steps.drifts == 0 || std::abs(best.drift) + steps.drift > edge * (1.0 + 1e-9)) return best;
    blockEnergies(code, frame, outputs, best.cfo_hz, 0.0, grids[1].points, energy);
    const auto score = [&](double drift) { return driftScore(code, frame, energy, grids, drift); };
    best.drift += steps.drift * parabolicPeak(score(best.drift - steps.drift), best_score,
                                              score(best.drift + steps.drift));
    return best;
}

// The noise law of one delay's profile, sum over B blocks of |n pilots of noise|^2: sigma_y^2 n
// Gamma(B). Its mean, and the excess over it a noise-only delay passes with probability p
// (Wilson-Hilferty).
struct NoiseLaw {
    double mean;
    double excess;
};
NoiseLaw noiseLaw(double noise, std::size_t blocks, double p) {
    const double shape = static_cast<double>(blocks);
    const double z = upperNormal(p);
    const double cube = 1.0 - 1.0 / (9.0 * shape) + z / (3.0 * std::sqrt(shape));
    const double unit = noise * static_cast<double>(kBlockPilots);
    return {.mean = unit * shape, .excess = unit * (shape * cube * cube * cube - shape)};
}

// Two paths closer than this are one: the pulse's correlation squared at the lag is over 1/2, so
// solving them apart would more than double their noise.
double pathSeparation() {
    double lag = 0.0;
    while (pulseCorrelation(lag) * pulseCorrelation(lag) > 0.5)
        lag += 1.0;
    return lag;
}

// The design delay holds 1 + 96 / 48 pulse widths: at most that many resolvable paths.
static_assert(kSpreadMaxPaths == 1 + kDesignDelaySamples / kPulseSamples);

// Matching pursuit: the strongest excess delay, its lobe (its excess times the pulse correlation
// squared) removed before the next; a path stays only while its excess passes the noise law.
std::vector<double> pursue(std::vector<double> excess, const Grid& grid, double threshold,
                           bool& significant) {
    std::vector<double> delays;
    const double separation = pathSeparation();
    while (delays.size() < kSpreadMaxPaths) {
        const auto peak =
            static_cast<std::size_t>(std::ranges::max_element(excess) - excess.begin());
        const double height = excess[peak];
        const double delay = grid.delay(peak);
        const bool near = std::ranges::any_of(
            delays, [&](double other) { return std::abs(other - delay) < separation; });
        if (!(height > threshold) || near) break;
        delays.push_back(delay);
        for (std::size_t g = 0; g < grid.points; ++g) {
            const double rho = pulseCorrelation(grid.delay(g) - delay);
            excess[g] -= height * rho * rho;
        }
    }
    significant = !delays.empty();
    if (delays.empty())
        delays.push_back(grid.delay(
            static_cast<std::size_t>(std::ranges::max_element(excess) - excess.begin())));
    return delays;
}

// A path's block energy at one delay: what its pilots sum to, block by block.
double pathEnergy(const Code& code, const Baseband& frame, double delay, const Coarse& at) {
    std::vector<dsp::Complex> outputs(code.pilots.size());
    for (std::size_t q = 0; q < code.pilots.size(); ++q)
        outputs[q] = correlate(code, frame, code.pilots[q], delay, at.drift);
    std::vector<double> energy;
    blockEnergies(code, frame, outputs, at.cfo_hz, at.drift, 1, energy);
    double sum = 0.0;
    for (const double e : energy)
        sum += e;
    return sum;
}

// Each path to the sample: the grid left it at most half a step off.
void refineDelays(const Code& code, const Baseband& frame, const Coarse& at,
                  std::vector<double>& delays) {
    const double reach = kSearchStep / 2.0;
    for (double& delay : delays) {
        double best = -1.0;
        double best_delay = delay;
        for (double d = delay - reach; d <= delay + reach; d += 1.0) {
            const double energy = pathEnergy(code, frame, d, at);
            if (energy > best) {
                best = energy;
                best_delay = d;
            }
        }
        delay = best_delay;
    }
}

// The CFO to a fraction of the frame's resolution: the whole frame's pilots summed coherently on
// every path (the maximum-likelihood frequency of a channel at rest), on a grid of an eighth of
// 1 / T_frame across one coarse step either way, then a parabola.
// The drift read again on the paths found: their summed energy at the coarse drift and half a
// step either side, on a parabola. The coarse score reads delays on the wide grid, 4 samples apart.
double refineDrift(const Code& code, const Baseband& frame, const Coarse& at, double step,
                   const std::vector<double>& delays) {
    if (step == 0.0) return at.drift;
    const auto energy = [&](double drift) {
        double sum = 0.0;
        for (const double delay : delays)
            sum += pathEnergy(code, frame, delay, {.cfo_hz = at.cfo_hz, .drift = drift});
        return sum;
    };
    const double half = step / 2.0;
    return at.drift +
           half * parabolicPeak(energy(at.drift - half), energy(at.drift), energy(at.drift + half));
}

double fineCfo(const Code& code, const Baseband& frame, const Paths& paths, double coarse_step) {
    const double frame_s = static_cast<double>(code.slots) * kSlotSeconds * frame.scale;
    const double step = 1.0 / (8.0 * frame_s);
    const auto points = static_cast<std::ptrdiff_t>(std::ceil(coarse_step / step));
    std::vector<dsp::Complex> outputs;
    for (const double delay : paths.delays)
        for (const std::size_t slot : code.pilots)
            outputs.push_back(correlate(code, frame, slot, delay, paths.drift));
    const auto score = [&](double cfo) {
        double sum = 0.0;
        for (std::size_t i = 0; i < paths.delays.size(); ++i) {
            std::complex<double> s{};
            for (std::size_t q = 0; q < code.pilots.size(); ++q)
                s += std::complex<double>(outputs[i * code.pilots.size() + q]) *
                     std::polar(1.0, -2.0 * std::numbers::pi * cfo *
                                         slotSeconds(frame, code.pilots[q], paths.drift));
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
    return best + step * parabolicPeak(score(best - step), best_score, score(best + step));
}

}  // namespace

double pathSpanSamples(const SpreadRead& read) {
    return read.timing_span_samples + static_cast<double>(kDesignDelaySamples);
}

namespace {
// The drift's reach at the frame's end, receiver samples, and one grid step to spare.
double driftReach(const SpreadRead& read, std::size_t slots) {
    const double frame = static_cast<double>(slots * kSpreadSlotSamples) * read.stride /
                         static_cast<double>(kRobustSymbolSamples);
    return read.drift_span_ppm * 1e-6 * frame + kSearchStep;
}
}  // namespace

std::array<double, 2> frameReach(const SpreadRead& read, std::size_t slots) {
    const double wide = pathSpanSamples(read) + driftReach(read, slots) + kSearchStep;
    const double noise = static_cast<double>((kNoiseDelays + 2) * kPulseSamples);
    return {wide + 1.0, wide + noise + static_cast<double>(kReferenceSamples) + 1.0};
}

void acquire(const Code& code, const Baseband& frame, const SpreadRead& read, Paths& paths) {
    const double span = pathSpanSamples(read);
    const std::array<Grid, 2> grids{gridOf(span),
                                    gridOf(span + driftReach(read, code.slots) + kSearchStep)};
    const std::vector<dsp::Complex> wide = pilotOutputs(code, frame, grids[1], 0.0);
    paths.noise = correlationNoise(code, frame, grids[1].delay(grids[1].points - 1));
    const Steps steps = stepsOf(code, frame, read);
    const Coarse coarse = coarseSearch(code, frame, wide, grids, steps);
    const std::vector<dsp::Complex> narrow = pilotOutputs(code, frame, grids[0], coarse.drift);
    std::vector<double> energy;
    blockEnergies(code, frame, narrow, coarse.cfo_hz, coarse.drift, grids[0].points, energy);
    const std::size_t blocks = energy.size() / grids[0].points;
    const NoiseLaw law =
        noiseLaw(paths.noise, blocks, kFalseAlarm / static_cast<double>(grids[0].points));
    std::vector<double> excess(grids[0].points, -law.mean);
    for (std::size_t b = 0; b < blocks; ++b)
        for (std::size_t g = 0; g < grids[0].points; ++g)
            excess[g] += energy[b * grids[0].points + g];
    paths.delays = pursue(std::move(excess), grids[0], law.excess, paths.significant);
    refineDelays(code, frame, coarse, paths.delays);
    paths.drift = refineDrift(code, frame, coarse, steps.drift, paths.delays);
    paths.cfo_hz = coarse.cfo_hz;
    paths.cfo_hz = fineCfo(code, frame, paths, steps.cfo_hz);
}

}  // namespace ultra::phy::spread
