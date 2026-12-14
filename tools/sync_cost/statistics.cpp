#include "sync_cost/statistics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "sim/random.hpp"

namespace ultra::synccost {

namespace {

struct Pool {
    double sum;
    std::size_t count;
    double mean() const { return sum / static_cast<double>(count); }
};

// Equal trials per level. Pool adjacent violations of increasing success probability.
// On a pooled block the binomial MLE is the total successes divided by total trials.
void increasingFit(std::vector<double>& wins) {
    std::vector<Pool> blocks;
    for (const double value : wins) {
        Pool block{value, 1};
        while (!blocks.empty() && blocks.back().mean() > block.mean()) {
            block.sum += blocks.back().sum;
            block.count += blocks.back().count;
            blocks.pop_back();
        }
        blocks.push_back(block);
    }
    auto out = wins.begin();
    for (const Pool& block : blocks)
        out = std::fill_n(out, block.count, block.mean());
}

std::vector<double> fit(std::span<const Point> sweep, std::span<const std::size_t> draws,
                        bool Pair::* arm) {
    std::vector<double> wins;
    for (const Point& point : sweep) {
        double count = 0.0;
        for (const std::size_t i : draws)
            count += point.seeds[i].*arm ? 1.0 : 0.0;
        wins.push_back(count);
    }
    increasingFit(wins);
    for (double& count : wins)
        count /= static_cast<double>(draws.size());
    return wins;
}

enum class Fit : std::uint8_t { Linear, Bracket };

Interval crossing(std::span<const Point> sweep, std::span<const double> wins, double target = 0.5,
                  Fit fit = Fit::Linear) {
    constexpr double kInfinity = std::numeric_limits<double>::infinity();
    const auto [begin, end] = std::equal_range(wins.begin(), wins.end(), target);
    const auto i = static_cast<std::size_t>(begin - wins.begin());
    const auto j = static_cast<std::size_t>(end - wins.begin());
    if (i == wins.size()) return {sweep.back().snr_db, kInfinity};
    if (j == 0) return {-kInfinity, sweep.front().snr_db};
    // A hit at half success may be anywhere on a longer unresolved plateau.
    // Only strict neighbours enclose it, even if just one measured level hits.
    if (fit == Fit::Bracket)
        return {i == 0 ? -kInfinity : sweep[i - 1].snr_db,
                j == wins.size() ? kInfinity : sweep[j].snr_db};
    if (i != j)
        return {i == 0 ? -kInfinity : sweep[i].snr_db,
                j == wins.size() ? kInfinity : sweep[j - 1].snr_db};
    const double share = (target - wins[i - 1]) / (wins[i] - wins[i - 1]);
    const double x = std::lerp(sweep[i - 1].snr_db, sweep[i].snr_db, share);
    return {x, x};
}

// Interpolate the acquired FER over every SNR consistent with the handed 10% point.
std::optional<Interval> lowFer(std::span<const Point> sweep, std::span<const double> wins,
                               Interval snr) {
    if (!std::isfinite(snr.low) || !std::isfinite(snr.high)) return std::nullopt;
    const auto fer = [&](double x) {
        const auto right = std::ranges::lower_bound(sweep, x, {}, &Point::snr_db);
        const auto i = static_cast<std::size_t>(right - sweep.begin());
        if (right->snr_db == x) return 1.0 - wins[i];
        const double left = sweep[i - 1].snr_db;
        return 1.0 - std::lerp(wins[i - 1], wins[i], (x - left) / (right->snr_db - left));
    };
    return Interval{fer(snr.high), fer(snr.low)};
}

Interval difference(Interval acquired, Interval handed) {
    return {acquired.low - handed.high, acquired.high - handed.low};
}

void validate(std::span<const Point> sweep) {
    if (sweep.empty() || sweep.front().seeds.empty()) throw std::invalid_argument("empty sweep");
    double last = -std::numeric_limits<double>::infinity();
    for (const Point& point : sweep) {
        if (!std::isfinite(point.snr_db) || point.snr_db <= last ||
            point.seeds.size() != sweep.front().seeds.size())
            throw std::invalid_argument("need increasing SNRs and matched seed counts");
        last = point.snr_db;
    }
}

struct Bootstrap {
    Interval limits;
    std::size_t unbracketed;
};

Bootstrap bootstrap(std::span<const Point> sweep, std::vector<std::size_t>& draws) {
    // Resample seed indices once per replicate and use them for every level of both arms.
    sim::Random random = sim::Random(1).child("sync_cost bootstrap");
    std::vector<double> lower, upper;
    lower.reserve(kResamples);
    upper.reserve(kResamples);
    std::size_t unbracketed = 0;
    for (std::size_t b = 0; b < kResamples; ++b) {
        for (std::size_t& i : draws)
            i = static_cast<std::size_t>(random.uniform() * static_cast<double>(draws.size()));
        const Interval shift = difference(crossing(sweep, fit(sweep, draws, &Pair::acquired)),
                                          crossing(sweep, fit(sweep, draws, &Pair::handed)));
        if (!std::isfinite(shift.low) || !std::isfinite(shift.high)) ++unbracketed;
        lower.push_back(shift.low);
        upper.push_back(shift.high);
    }
    // Nearest ranks for two one-sided limits. Include infinite endpoints.
    constexpr std::size_t kLow = (5 * kResamples + 99) / 100;
    constexpr std::size_t kHigh = (95 * kResamples + 99) / 100;
    std::sort(lower.begin(), lower.end());
    std::sort(upper.begin(), upper.end());
    return {{lower[kLow - 1], upper[kHigh - 1]}, unbracketed};
}

// Replace the observed interpolated shift with its enclosing grid bounds, keeping
// just the sampling margins. Refining the grid shrinks the remaining distances.
Interval budgetBounds(Interval shift, Interval grid, Interval limits) {
    constexpr double kInfinity = std::numeric_limits<double>::infinity();
    if (!std::isfinite(shift.low) || !std::isfinite(shift.high)) return {-kInfinity, kInfinity};
    return {limits.low + (grid.low - shift.low), limits.high + (grid.high - shift.high)};
}

}  // namespace

Estimate estimate(std::span<const Point> sweep) {
    validate(sweep);
    std::vector<std::size_t> draws(sweep.front().seeds.size());
    std::iota(draws.begin(), draws.end(), std::size_t{0});
    const auto a = fit(sweep, draws, &Pair::acquired);
    const auto h = fit(sweep, draws, &Pair::handed);
    const Interval acquired = crossing(sweep, a);
    const Interval handed = crossing(sweep, h);
    const Interval shift = difference(acquired, handed);
    const Interval ag = crossing(sweep, a, 0.5, Fit::Bracket);
    const Interval hg = crossing(sweep, h, 0.5, Fit::Bracket);
    const Bootstrap sample = bootstrap(sweep, draws);
    const auto bounds = budgetBounds(shift, difference(ag, hg), sample.limits);
    const Interval low = crossing(sweep, h, 0.9);
    return {acquired,
            handed,
            shift,
            sample.limits.low,
            sample.limits.high,
            ag,
            hg,
            bounds,
            sample.unbracketed,
            low,
            lowFer(sweep, a, low)};
}

Verdict verdict(const Estimate& result, std::string_view channel, std::size_t frames) {
    const bool gated = channel == "good" || channel == "moderate" || channel == "poor";
    if (!gated || frames < 200) return Verdict::ReportOnly;
    if (result.budget_bounds.high <= 0.5) return Verdict::Pass;
    if (result.budget_bounds.low > 0.5) return Verdict::Fail;
    return Verdict::Refine;
}

}  // namespace ultra::synccost
