// The spread modem's paths (docs/design/phy.md, Spread robust modem, Acquisition): which delays
// hold a path, from the pilots' block sums. The criterion is the likelihood of the pilots given
// the delays, each block's gains unknown: the energy of their projection on the delays'
// references, J(S) = sum over blocks of y^H R^-1 y (y the block's sums at the delays, R their
// pulse correlations). Paths join strongest first while J's increment passes the noise law; the
// set then climbs to J's local maximum on the grid, then to the sample, and the drift is read on
// it.

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>

#include "dsp/gamma_law.hpp"
#include "dsp/peak.hpp"
#include "phy/ofdm.hpp"
#include "phy/spread_frame.hpp"

namespace ultra::phy::spread {

namespace {

// A noise-only delay passes for a path at most this often per frame (the 3-sigma convention).
constexpr double kFalseAlarm = 0.0027;
// The design delay holds 1 + 96 / 48 pulse widths: at most that many resolvable paths.
static_assert(kSpreadMaxPaths == 1 + kDesignDelaySamples / kPulseSamples);

using Column = std::vector<std::complex<double>>;  // one delay's block sums

struct PathSet {
    std::vector<double> delays_samples;
    std::vector<Column> columns;
};

// J's increment for a delay that holds no path: per block, the innovation's |.|^2 over its
// variance's share, sigma_y^2 kBlockPilots Exp(1); over B blocks sigma_y^2 kBlockPilots Gamma(B).
// The value it exceeds with probability p.
double incrementThreshold(double noise, std::size_t blocks, double p) {
    return noise * static_cast<double>(kBlockPilots) * dsp::gammaTailQuantile(blocks, p);
}

// J of a set; minus infinity for a set too coupled to solve.
double projected(const PathSet& set) {
    std::vector<double> inverse;
    if (!resolvePaths(set.delays_samples, inverse)) return -std::numeric_limits<double>::infinity();
    const std::size_t n = set.delays_samples.size();
    double sum = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = 0; j < n; ++j) {
            std::complex<double> cross{};
            for (std::size_t b = 0; b < set.columns[i].size(); ++b)
                cross += std::conj(set.columns[i][b]) * set.columns[j][b];
            sum += inverse[i * n + j] * cross.real();
        }
    }
    return sum;
}

// J with entry `slot` at delay_samples (slot == size: one more path).
double projectedWith(PathSet set, std::size_t slot, double delay_samples, const Column& column) {
    if (slot == set.delays_samples.size()) {
        set.delays_samples.push_back(delay_samples);
        set.columns.push_back(column);
    } else {
        set.delays_samples[slot] = delay_samples;
        set.columns[slot] = column;
    }
    return projected(set);
}

std::vector<Column> gridColumns(const NarrowSearch& search) {
    const std::size_t points = search.grid.points;
    const std::size_t blocks = search.sums.size() / points;
    std::vector<Column> columns(points, Column(blocks));
    for (std::size_t b = 0; b < blocks; ++b)
        for (std::size_t g = 0; g < points; ++g)
            columns[g][b] = search.sums[b * points + g];
    return columns;
}

// Paths join strongest first, at most `most`, while J's increment passes the threshold.
void pursue(const std::vector<Column>& columns, const DelayGrid& grid, double threshold,
            std::size_t most, PathSet& set) {
    double current = 0.0;
    while (set.delays_samples.size() < most) {
        double best = -std::numeric_limits<double>::infinity();
        std::size_t best_g = 0;
        for (std::size_t g = 0; g < grid.points; ++g) {
            const double value =
                projectedWith(set, set.delays_samples.size(), grid.delaySamples(g), columns[g]);
            if (value > best) {
                best = value;
                best_g = g;
            }
        }
        if (!(best - current > threshold)) return;
        set.delays_samples.push_back(grid.delaySamples(best_g));
        set.columns.push_back(columns[best_g]);
        current = best;
    }
}

// The grid point that most raises J with path i moved there, the others held; grid.points when
// none raises it.
std::size_t bestMove(const std::vector<Column>& columns, const DelayGrid& grid, const PathSet& set,
                     std::size_t i) {
    double best = projected(set);
    std::size_t best_g = grid.points;
    for (std::size_t g = 0; g < grid.points; ++g) {
        const double value = projectedWith(set, i, grid.delaySamples(g), columns[g]);
        if (value > best) {
            best = value;
            best_g = g;
        }
    }
    return best_g;
}

// Each path moved, the others held, to the grid delay that most raises J. One sweep per path at
// most: the work's bound (a sweep that moves nothing ends it sooner).
void ascend(const std::vector<Column>& columns, const DelayGrid& grid, PathSet& set) {
    for (std::size_t sweep = 0; sweep < set.delays_samples.size(); ++sweep) {
        bool moved = false;
        for (std::size_t i = 0; i < set.delays_samples.size(); ++i) {
            const std::size_t best_g = bestMove(columns, grid, set, i);
            if (best_g == grid.points) continue;
            set.delays_samples[i] = grid.delaySamples(best_g);
            set.columns[i] = columns[best_g];
            moved = true;
        }
        if (!moved) return;
    }
}

// One delay's block sums read afresh (off the grid, or at another drift).
Column columnAt(const Code& code, const Baseband& frame, double delay_samples,
                std::array<double, 2> cfo_drift) {
    std::vector<dsp::Complex> outputs(code.pilots.size());
    for (std::size_t q = 0; q < code.pilots.size(); ++q)
        outputs[q] = correlate(code, frame, code.pilots[q], delay_samples, cfo_drift[1]);
    std::vector<dsp::Complex> sums;
    blockSums(code, frame, {outputs, 1}, cfo_drift, sums);
    return {sums.begin(), sums.end()};
}

// Each path to the sample: the grid left it at most half a step off.
void refineToSample(const Code& code, const Baseband& frame, const NarrowSearch& search,
                    PathSet& set) {
    const auto reach_samples = static_cast<int>(kSearchStep / 2.0);
    for (std::size_t i = 0; i < set.delays_samples.size(); ++i) {
        double best = projected(set);
        const double centre_samples = set.delays_samples[i];
        for (int offset = -reach_samples; offset <= reach_samples; ++offset) {
            if (offset == 0) continue;
            const double delay_samples = centre_samples + offset;
            Column column = columnAt(code, frame, delay_samples, {search.cfo_hz, search.drift});
            const double value = projectedWith(set, i, delay_samples, column);
            if (value > best) {
                best = value;
                set.delays_samples[i] = delay_samples;
                set.columns[i] = std::move(column);
            }
        }
    }
}

// Paths whose own increment (J less J without them) no longer passes the threshold leave,
// weakest first; one path always stays.
void prune(double threshold, PathSet& set) {
    while (set.delays_samples.size() > 1) {
        const double whole = projected(set);
        double weakest = std::numeric_limits<double>::infinity();
        std::size_t at = 0;
        for (std::size_t i = 0; i < set.delays_samples.size(); ++i) {
            PathSet without = set;
            without.delays_samples.erase(without.delays_samples.begin() +
                                         static_cast<std::ptrdiff_t>(i));
            without.columns.erase(without.columns.begin() + static_cast<std::ptrdiff_t>(i));
            const double own = whole - projected(without);
            if (own < weakest) {
                weakest = own;
                at = i;
            }
        }
        if (weakest > threshold) return;
        set.delays_samples.erase(set.delays_samples.begin() + static_cast<std::ptrdiff_t>(at));
        set.columns.erase(set.columns.begin() + static_cast<std::ptrdiff_t>(at));
    }
}

// The drift read again on the paths: J at the coarse drift and half a step either side, on a
// parabola. The coarse score read delays on the wide grid, 4 samples apart.
double refineDrift(const Code& code, const Baseband& frame, const NarrowSearch& search,
                   const PathSet& set) {
    if (search.drift_step == 0.0) return search.drift;
    const auto at = [&](double drift) {
        PathSet moved = set;
        for (std::size_t i = 0; i < set.delays_samples.size(); ++i)
            moved.columns[i] = columnAt(code, frame, set.delays_samples[i], {search.cfo_hz, drift});
        return projected(moved);
    };
    const double half = search.drift_step / 2.0;
    return search.drift + half * dsp::parabolicPeak(at(search.drift - half), projected(set),
                                                    at(search.drift + half));
}

}  // namespace

void findPaths(const Code& code, const Baseband& frame, const NarrowSearch& search, Paths& paths) {
    const std::vector<Column> columns = gridColumns(search);
    const std::size_t blocks = columns.empty() ? 0 : columns.front().size();
    const double threshold = incrementThreshold(
        paths.noise, blocks, kFalseAlarm / static_cast<double>(search.grid.points));
    PathSet set;
    pursue(columns, search.grid, threshold, kSpreadMaxPaths, set);
    paths.significant = !set.delays_samples.empty();
    if (paths.significant) {
        ascend(columns, search.grid, set);
    } else {
        // Nothing stood out: the strongest delay is read, and the report says so.
        pursue(columns, search.grid, -std::numeric_limits<double>::infinity(), 1, set);
    }
    refineToSample(code, frame, search, set);
    if (paths.significant) prune(threshold, set);
    paths.drift = refineDrift(code, frame, search, set);
    paths.delays_samples = set.delays_samples;
}

}  // namespace ultra::phy::spread
