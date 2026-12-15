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
#include <numbers>

#include "dsp/cholesky.hpp"
#include "phy/ofdm.hpp"
#include "phy/spread_frame.hpp"

namespace ultra::phy::spread {

namespace {

// A noise-only delay passes for a path at most this often per frame (the 0.27 % convention).
constexpr double kFalseAlarm = 0.0027;
// Solving paths apart may at most double any one's noise: (R^-1)_ii <= 2. Two paths 14 samples
// apart reach it (the pulse correlation squared is 1/2 there); a third between them counts too.
constexpr double kMostNoiseGain = 2.0;
// The design delay holds 1 + 96 / 48 pulse widths: at most that many resolvable paths.
static_assert(kSpreadMaxPaths == 1 + kDesignDelaySamples / kPulseSamples);

using Column = std::vector<std::complex<double>>;  // one delay's block sums

struct PathSet {
    std::vector<double> delays;
    std::vector<Column> columns;
};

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

// J's increment for a delay that holds no path: per block, the innovation's |.|^2 over its
// variance's share, sigma_y^2 x kBlockPilots x Exp(1); over B blocks a Gamma(B). The value it
// exceeds with probability p (Wilson-Hilferty).
double incrementThreshold(double noise, std::size_t blocks, double p) {
    const double shape = static_cast<double>(blocks);
    const double cube = 1.0 - 1.0 / (9.0 * shape) + upperNormal(p) / (3.0 * std::sqrt(shape));
    return noise * static_cast<double>(kBlockPilots) * shape * cube * cube * cube;
}

// R^-1 of a set of delays; false when solving them apart would more than double a path's noise.
bool inverseCoupling(std::span<const double> delays, std::vector<double>& inverse) {
    const std::size_t n = delays.size();
    inverse.assign(n * n, 0.0);
    for (std::size_t column = 0; column < n; ++column) {
        std::vector<double> a(n * n);
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < n; ++j)
                a[i * n + j] = pulseCorrelation(delays[i] - delays[j]);
        std::vector<double> b(n, 0.0);
        b[column] = 1.0;
        dsp::solveSpd(a, b);
        for (std::size_t row = 0; row < n; ++row)
            inverse[row * n + column] = b[row];
    }
    for (std::size_t i = 0; i < n; ++i)
        if (!(inverse[i * n + i] <= kMostNoiseGain)) return false;
    return true;
}

// J of a set; minus infinity for a set too coupled to solve.
double projected(const PathSet& set) {
    std::vector<double> inverse;
    if (!inverseCoupling(set.delays, inverse)) return -std::numeric_limits<double>::infinity();
    const std::size_t n = set.delays.size();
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

// J with entry `slot` at `delay` (slot == size: one more path).
double projectedWith(PathSet set, std::size_t slot, double delay, const Column& column) {
    if (slot == set.delays.size()) {
        set.delays.push_back(delay);
        set.columns.push_back(column);
    } else {
        set.delays[slot] = delay;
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
    while (set.delays.size() < most) {
        double best = -std::numeric_limits<double>::infinity();
        std::size_t best_g = 0;
        for (std::size_t g = 0; g < grid.points; ++g) {
            const double value = projectedWith(set, set.delays.size(), grid.delay(g), columns[g]);
            if (value > best) {
                best = value;
                best_g = g;
            }
        }
        if (!(best - current > threshold)) return;
        set.delays.push_back(grid.delay(best_g));
        set.columns.push_back(columns[best_g]);
        current = best;
    }
}

// Each path moved, the others held, to the grid delay that most raises J. One sweep per path at
// most: the work's bound (a sweep that moves nothing ends it sooner).
void ascend(const std::vector<Column>& columns, const DelayGrid& grid, PathSet& set) {
    for (std::size_t sweep = 0; sweep < set.delays.size(); ++sweep) {
        bool moved = false;
        for (std::size_t i = 0; i < set.delays.size(); ++i) {
            double best = projected(set);
            std::size_t best_g = grid.points;
            for (std::size_t g = 0; g < grid.points; ++g) {
                const double value = projectedWith(set, i, grid.delay(g), columns[g]);
                if (value > best) {
                    best = value;
                    best_g = g;
                }
            }
            if (best_g == grid.points) continue;
            set.delays[i] = grid.delay(best_g);
            set.columns[i] = columns[best_g];
            moved = true;
        }
        if (!moved) return;
    }
}

// One delay's block sums read afresh (off the grid, or at another drift).
Column columnAt(const Code& code, const Baseband& frame, double delay,
                std::array<double, 2> cfo_drift) {
    std::vector<dsp::Complex> outputs(code.pilots.size());
    for (std::size_t q = 0; q < code.pilots.size(); ++q)
        outputs[q] = correlate(code, frame, code.pilots[q], delay, cfo_drift[1]);
    std::vector<dsp::Complex> sums;
    blockSums(code, frame, outputs, cfo_drift, 1, sums);
    return {sums.begin(), sums.end()};
}

// Each path to the sample: the grid left it at most half a step off.
void refineToSample(const Code& code, const Baseband& frame, const NarrowSearch& search,
                    PathSet& set) {
    const auto reach = static_cast<int>(kSearchStep / 2.0);
    for (std::size_t i = 0; i < set.delays.size(); ++i) {
        double best = projected(set);
        const double centre = set.delays[i];
        for (int offset = -reach; offset <= reach; ++offset) {
            if (offset == 0) continue;
            const double delay = centre + offset;
            Column column = columnAt(code, frame, delay, {search.cfo_hz, search.drift});
            const double value = projectedWith(set, i, delay, column);
            if (value > best) {
                best = value;
                set.delays[i] = delay;
                set.columns[i] = std::move(column);
            }
        }
    }
}

// Paths whose own increment (J less J without them) no longer passes the threshold leave,
// weakest first; one path always stays.
void prune(double threshold, PathSet& set) {
    while (set.delays.size() > 1) {
        const double whole = projected(set);
        double weakest = std::numeric_limits<double>::infinity();
        std::size_t at = 0;
        for (std::size_t i = 0; i < set.delays.size(); ++i) {
            PathSet without = set;
            without.delays.erase(without.delays.begin() + static_cast<std::ptrdiff_t>(i));
            without.columns.erase(without.columns.begin() + static_cast<std::ptrdiff_t>(i));
            const double own = whole - projected(without);
            if (own < weakest) {
                weakest = own;
                at = i;
            }
        }
        if (weakest > threshold) return;
        set.delays.erase(set.delays.begin() + static_cast<std::ptrdiff_t>(at));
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
        for (std::size_t i = 0; i < set.delays.size(); ++i)
            moved.columns[i] = columnAt(code, frame, set.delays[i], {search.cfo_hz, drift});
        return projected(moved);
    };
    const double half = search.drift_step / 2.0;
    return search.drift +
           half * parabolicPeak(at(search.drift - half), projected(set), at(search.drift + half));
}

}  // namespace

void findPaths(const Code& code, const Baseband& frame, const NarrowSearch& search, Paths& paths) {
    const std::vector<Column> columns = gridColumns(search);
    const std::size_t blocks = columns.empty() ? 0 : columns.front().size();
    const double threshold = incrementThreshold(
        paths.noise, blocks, kFalseAlarm / static_cast<double>(search.grid.points));
    PathSet set;
    pursue(columns, search.grid, threshold, kSpreadMaxPaths, set);
    paths.significant = !set.delays.empty();
    if (paths.significant) {
        ascend(columns, search.grid, set);
    } else {
        // Nothing stood out: the strongest delay is read, and the report says so.
        pursue(columns, search.grid, -std::numeric_limits<double>::infinity(), 1, set);
    }
    refineToSample(code, frame, search, set);
    if (paths.significant) prune(threshold, set);
    paths.drift = refineDrift(code, frame, search, set);
    paths.delays = set.delays;
}

}  // namespace ultra::phy::spread
