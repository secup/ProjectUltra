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

Interval crossing(std::span<const Point> sweep, std::span<const double> wins, double target = 0.5) {
    constexpr double kInfinity = std::numeric_limits<double>::infinity();
    const auto [begin, end] = std::equal_range(wins.begin(), wins.end(), target);
    const auto i = static_cast<std::size_t>(begin - wins.begin());
    const auto j = static_cast<std::size_t>(end - wins.begin());
    if (i == wins.size()) return {sweep.back().snr_db, kInfinity};
    if (j == 0) return {-kInfinity, sweep.front().snr_db};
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

}  // namespace

Estimate estimate(std::span<const Point> sweep) {
    validate(sweep);
    std::vector<std::size_t> draws(sweep.front().seeds.size());
    std::iota(draws.begin(), draws.end(), std::size_t{0});
    const auto a = fit(sweep, draws, &Pair::acquired);
    const auto h = fit(sweep, draws, &Pair::handed);
    const Interval acquired = crossing(sweep, a);
    const Interval handed = crossing(sweep, h);
    const Interval low = crossing(sweep, h, 0.9);
    // Resample seed indices once per replicate and use them for every level of both arms.
    sim::Random random = sim::Random(1).child("sync_cost bootstrap");
    std::vector<double> upper;
    upper.reserve(kResamples);
    std::size_t unbracketed = 0;
    for (std::size_t b = 0; b < kResamples; ++b) {
        for (std::size_t& i : draws)
            i = static_cast<std::size_t>(random.uniform() * static_cast<double>(draws.size()));
        const Interval shift = difference(crossing(sweep, fit(sweep, draws, &Pair::acquired)),
                                          crossing(sweep, fit(sweep, draws, &Pair::handed)));
        if (!std::isfinite(shift.low) || !std::isfinite(shift.high)) ++unbracketed;
        upper.push_back(shift.high);
    }
    // Nearest rank. A censored upper end contributes +infinity, even at the percentile.
    constexpr std::size_t kRank = (95 * kResamples + 99) / 100;
    std::sort(upper.begin(), upper.end());
    return {acquired,    handed, difference(acquired, handed), upper[kRank - 1],
            unbracketed, low,    lowFer(sweep, a, low)};
}

}  // namespace ultra::synccost
