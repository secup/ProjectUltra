#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <numeric>
#include <optional>
#include <span>
#include <vector>

#include "phy/ofdm_rx.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

namespace {

double logOnePlusExp(double value) {
    return std::max(value, 0.0) + std::log1p(std::exp(-std::abs(value)));
}

double logTailRatio(std::size_t first, std::size_t total, double log_odds) {
    double weight = 0.0;
    for (std::size_t hits = total - 1; hits > first; --hits) {
        const double ratio = static_cast<double>(total - hits) / static_cast<double>(hits);
        weight = logOnePlusExp(weight + (std::log(ratio) + log_odds));
    }
    return weight;
}

}  // namespace

double logShareCdf(std::size_t inside, std::size_t total, double share) {
    if (std::isnan(share)) return share;
    // The degenerate laws: a run of no reading holds none of the sum, one of every reading all.
    if (inside == 0) return 0.0;
    if (inside >= total) return share >= 1.0 ? 0.0 : -std::numeric_limits<double>::infinity();
    if (!(share > 0.0)) return -std::numeric_limits<double>::infinity();
    if (!(share < 1.0)) return 0.0;
    // P(Beta(a, b) <= x) = P(Binomial(a + b - 1, x) >= a) for whole a and b, summed in logs (a
    // tail of a deep step is far under the smallest double).
    const double log_odds = std::log(share) - std::log1p(-share);
    const std::size_t outside = total - inside;
    const double upper = logTailRatio(inside, total, log_odds);
    const double lower = logTailRatio(outside, total, -log_odds);
    const double split = static_cast<double>(inside) / static_cast<double>(outside);
    return -logOnePlusExp((lower - upper) + (std::log(split) - log_odds));
}

double shareCdf(std::size_t inside, std::size_t total, double share) {
    return std::exp(logShareCdf(inside, total, share));
}

namespace {

struct Segment {
    std::size_t first;
    std::size_t last;
};

// Per carrier, the running sums of the readings and of their counts.
struct Prefix {
    std::vector<double> sum;
    std::vector<std::size_t> count;

    double sumOf(Segment s) const { return sum[s.last] - sum[s.first]; }
    std::size_t countOf(Segment s) const { return count[s.last] - count[s.first]; }
};

// count log(mean), -infinity for a zero sum (digital silence: as unlike any noise as can be).
double countLogMean(double sum, std::size_t count) {
    const auto c = static_cast<double>(count);
    return sum > 0.0 ? c * std::log(sum / c) : -std::numeric_limits<double>::infinity();
}

// The likeliest run among a family, scored by the likelihood ratio for two exponential means
// (inside and outside) against one: n log m - n_in log m_in - n_out log m_out over the readings,
// without the part's own constant.
struct Candidate {
    Segment run{0, 0};
    double score = -std::numeric_limits<double>::infinity();
};

void consider(const Prefix& prefix, Segment part, Segment run, Candidate& best) {
    const double total = prefix.sumOf(part);
    const double sum = prefix.sumOf(run);
    const std::size_t inside = prefix.countOf(run);
    const double score =
        -countLogMean(sum, inside) - countLogMean(total - sum, prefix.countOf(part) - inside);
    if (score > best.score) best = {run, score};
}

// The log of how improbable the run's share of the part's sum is for flat noise, the nearer tail,
// over the family's allowance: under 0 is significant. Each tail is summed where it is small: a
// tail taken as 1 - CDF rounds to 0 under 1e-16, and a deep step's two candidates would then be
// told apart by rounding, not by their odds.
double logTailOverAllowance(const Prefix& prefix, Segment part, const Candidate& c,
                            double allowance) {
    const double total = prefix.sumOf(part);
    const double inside = prefix.sumOf(c.run);
    const double outside =
        prefix.sumOf({part.first, c.run.first}) + prefix.sumOf({c.run.last, part.last});
    const std::size_t count = prefix.countOf(part);
    const std::size_t in = prefix.countOf(c.run);
    const double lower = logShareCdf(in, count, inside / total);
    const double upper = logShareCdf(count - in, count, outside / total);
    return std::min(lower, upper) - std::log(allowance);
}

// The run of carriers that best explains a part's readings as one flat noise inside and another
// outside, if flat noise would give its share with probability under kNoiseTail each side for
// any run: the exact Beta law of the share (Beta(K_in, K - K_in) over the readings' counts), a
// weighted Bonferroni over two families of carrier runs: the n - 1 splits (a run at one end: one
// change, a filter's skirt or a noisy stretch) and the (n - 1)(n - 2) / 2 runs inside (two
// changes: a carrier of QRM, both of a filter's edges), half the allowance each, so a step keeps
// a single split's power and a spike is cut out whole.
std::optional<Segment> significantRun(const Prefix& prefix, Segment part) {
    const std::size_t n = part.last - part.first;
    if (n < 2 || !(prefix.sumOf(part) > 0.0)) return std::nullopt;
    Candidate split;
    Candidate inner;
    for (std::size_t first = part.first; first < part.last; ++first) {
        for (std::size_t last = first + 1; last <= part.last; ++last) {
            if (first == part.first && last == part.last) continue;
            const bool at_end = first == part.first || last == part.last;
            consider(prefix, part, {first, last}, at_end ? split : inner);
        }
    }
    // A family with no run scored (n < 3 has no inner run) has no tail.
    const auto found = [](const Candidate& c) { return c.run.last > c.run.first; };
    const auto count = static_cast<double>(n);
    const double split_tail =
        found(split) ? logTailOverAllowance(prefix, part, split, kNoiseTail / 2.0 / (count - 1.0))
                     : std::numeric_limits<double>::infinity();
    const double inner_tail =
        found(inner)
            ? logTailOverAllowance(prefix, part, inner,
                                   kNoiseTail / 2.0 / ((count - 1.0) * (count - 2.0) / 2.0))
            : std::numeric_limits<double>::infinity();
    if (!(std::min(split_tail, inner_tail) < 0.0)) return std::nullopt;
    // A cut run is never empty nor the whole part, so every piece is smaller than its part and a
    // band of N carriers is read in at most 2N - 1 pieces.
    return split_tail <= inner_tail ? split.run : inner.run;
}

}  // namespace

namespace {

// None, or one finite part at least 0 per carrier whose total is finite (so it bounds every
// piece's sum).
bool knownFits(std::span<const double> known, std::size_t carriers) {
    if (known.empty()) return true;
    if (known.size() != carriers) return false;
    double total = 0.0;
    for (const double part : known) {
        if (!std::isfinite(part) || part < 0.0) return false;
        total += part;
    }
    return std::isfinite(total);
}

}  // namespace

NoiseReading segmentedReading(std::span<const double> sums, std::span<const std::size_t> counts,
                              std::span<const double> known) {
    const std::size_t carriers = sums.size();
    if (carriers == 0 || carriers > kMaxNoiseCarriers || counts.size() != carriers ||
        !knownFits(known, carriers))
        return {};
    Prefix prefix{.sum = std::vector<double>(carriers + 1, 0.0),
                  .count = std::vector<std::size_t>(carriers + 1, 0)};
    for (std::size_t k = 0; k < carriers; ++k) {
        if (!std::isfinite(sums[k]) || sums[k] < 0.0 || counts[k] == 0) return {};
        // Checked before the sum, so it cannot wrap.
        if (counts[k] > kMaxNoiseReadings - prefix.count[k]) return {};
        prefix.sum[k + 1] = prefix.sum[k] + sums[k];
        prefix.count[k + 1] = prefix.count[k] + counts[k];
    }
    if (!std::isfinite(prefix.sum[carriers])) return {};
    // Circular binary segmentation: cut out of the band the run whose noise is significantly not
    // the rest's, then the same in each piece, until no piece has one; each carrier reads its
    // piece's mean.
    NoiseReading out{.noise = std::vector<double>(carriers),
                     .readings = std::vector<std::size_t>(carriers)};
    std::vector<Segment> pending{{0, carriers}};
    while (!pending.empty()) {
        const Segment segment = pending.back();
        pending.pop_back();
        if (const std::optional<Segment> run = significantRun(prefix, segment)) {
            assert(run->last > run->first && run->last - run->first < segment.last - segment.first);
            for (const Segment piece :
                 {Segment{segment.first, run->first}, *run, Segment{run->last, segment.last}})
                if (piece.last > piece.first) pending.push_back(piece);
            continue;
        }
        // Summed over the piece itself, not as differences of running sums, which would cost a
        // deep notch carrier read on its own all its digits.
        const auto from = static_cast<std::ptrdiff_t>(segment.first);
        const auto to = static_cast<std::ptrdiff_t>(segment.last);
        const double sum = std::accumulate(sums.begin() + from, sums.begin() + to, 0.0);
        const double known_sum =
            known.empty() ? 0.0 : std::accumulate(known.begin() + from, known.begin() + to, 0.0);
        const std::size_t count =
            std::accumulate(counts.begin() + from, counts.begin() + to, std::size_t{0});
        const double mean = std::max(0.0, sum - known_sum) / static_cast<double>(count);
        std::fill(out.noise.begin() + from, out.noise.begin() + to, mean);
        std::fill(out.readings.begin() + from, out.readings.begin() + to, count);
    }
    return out;
}

NoiseReading ltsNoiseReading(const LtsReading& lts) {
    if (!lts.heard) return {};
    return segmentedReading(lts.difference, std::vector<std::size_t>(lts.difference.size(), 1));
}

std::vector<double> noisePerCarrier(const LtsReading& lts) {
    return ltsNoiseReading(lts).noise;
}

double ltsCarrierSnrDb(const LtsReading& lts, std::span<const double> noise) {
    constexpr double kNone = -std::numeric_limits<double>::infinity();
    if (!lts.heard || noise.empty() || noise.size() != lts.power.size()) return kNone;
    double cross = 0.0;
    double square = 0.0;
    double floor = 0.0;
    for (std::size_t c = 0; c < noise.size(); ++c) {
        cross += noise[c] * lts.power[c];
        square += noise[c] * noise[c];
        floor += noise[c];
    }
    const double signal_squared = std::norm(lts.correlation) - 2.0 * cross + square;
    if (!(signal_squared > 0.0)) return kNone;
    return carrierSnrDb(std::sqrt(signal_squared), floor);
}

}  // namespace ultra::phy
