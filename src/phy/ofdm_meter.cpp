#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <optional>
#include <vector>

#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

double logShareCdf(std::size_t inside, std::size_t total, double share) {
    if (std::isnan(share)) return share;
    // The degenerate laws: a run of no reading holds none of the sum, one of every reading all.
    if (inside == 0) return 0.0;
    if (inside >= total) return share >= 1.0 ? 0.0 : -std::numeric_limits<double>::infinity();
    if (!(share > 0.0)) return -std::numeric_limits<double>::infinity();
    if (!(share < 1.0)) return 0.0;
    // P(Beta(a, b) <= x) = P(Binomial(a + b - 1, x) >= a) for whole a and b, summed in logs (a
    // tail of a deep step is far under the smallest double).
    const std::size_t trials = total - 1;
    const double log_x = std::log(share);
    const double log_rest = std::log1p(-share);
    const double log_all = std::lgamma(static_cast<double>(trials) + 1.0);
    double peak = -std::numeric_limits<double>::infinity();
    double sum = 0.0;  // of exp(term - peak)
    for (std::size_t j = inside; j <= trials; ++j) {
        const auto jd = static_cast<double>(j);
        const auto rest = static_cast<double>(trials - j);
        const double term = log_all - std::lgamma(jd + 1.0) - std::lgamma(rest + 1.0) + jd * log_x +
                            rest * log_rest;
        if (term > peak) {
            sum = sum * std::exp(peak - term) + 1.0;
            peak = term;
        } else {
            sum += std::exp(term - peak);
        }
    }
    return std::min(peak + std::log(sum), 0.0);
}

double shareCdf(std::size_t inside, std::size_t total, double share) {
    return std::exp(logShareCdf(inside, total, share));
}

namespace {

struct Segment {
    std::size_t first;
    std::size_t last;
};

// count log(mean), -infinity for a zero sum (digital silence: as unlike any noise as can be).
double countLogMean(double sum, std::size_t count) {
    const auto c = static_cast<double>(count);
    return sum > 0.0 ? c * std::log(sum / c) : -std::numeric_limits<double>::infinity();
}

// The likeliest run among a family, scored by the likelihood ratio for two exponential means
// (inside and outside) against one: n log m - n_in log m_in - n_out log m_out, without the part's
// own constant.
struct Candidate {
    Segment run{0, 0};
    double score = -std::numeric_limits<double>::infinity();
};

void consider(const std::vector<double>& prefix, Segment part, Segment run, Candidate& best) {
    const double total = prefix[part.last] - prefix[part.first];
    const double sum = prefix[run.last] - prefix[run.first];
    const std::size_t inside = run.last - run.first;
    const double score =
        -countLogMean(sum, inside) - countLogMean(total - sum, part.last - part.first - inside);
    if (score > best.score) best = {run, score};
}

// The log of how improbable the run's share of the part's sum is for flat noise, the nearer tail,
// over the family's allowance: under 0 is significant. Each tail is summed where it is small: a
// tail taken as 1 - CDF rounds to 0 under 1e-16, and a deep step's two candidates would then be
// told apart by rounding, not by their odds.
double logTailOverAllowance(const std::vector<double>& prefix, Segment part, const Candidate& c,
                            double allowance) {
    const double total = prefix[part.last] - prefix[part.first];
    const double inside = prefix[c.run.last] - prefix[c.run.first];
    const double outside =
        (prefix[c.run.first] - prefix[part.first]) + (prefix[part.last] - prefix[c.run.last]);
    const std::size_t count = part.last - part.first;
    const std::size_t in = c.run.last - c.run.first;
    const double lower = logShareCdf(in, count, inside / total);
    const double upper = logShareCdf(count - in, count, outside / total);
    return std::min(lower, upper) - std::log(allowance);
}

// The run of carriers that best explains a part's readings as one flat noise inside and another
// outside, if flat noise would give its share with probability under kNoiseTail each side for
// any run: the exact Beta law of the share, a weighted Bonferroni over two families: the n - 1
// splits (a run at one end: one change, a filter's skirt or a noisy stretch) and the
// (n - 1)(n - 2) / 2 runs inside (two changes: a carrier of QRM, both of a filter's edges), half
// the allowance each, so a step keeps a single split's power and a spike is cut out whole.
std::optional<Segment> significantRun(const std::vector<double>& prefix, Segment part) {
    const std::size_t n = part.last - part.first;
    if (n < 2 || !(prefix[part.last] - prefix[part.first] > 0.0)) return std::nullopt;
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

// A difference noise can be read from: one per carrier, each finite and not negative, their sum
// finite.
bool readable(const LtsReading& lts) {
    if (!lts.heard || lts.difference.empty()) return false;
    double sum = 0.0;
    for (const double d : lts.difference) {
        if (!std::isfinite(d) || d < 0.0) return false;
        sum += d;
    }
    return std::isfinite(sum);
}

}  // namespace

std::vector<double> noisePerCarrier(const LtsReading& lts) {
    if (!readable(lts)) return {};
    const std::vector<double>& raw = lts.difference;
    const std::size_t carriers = raw.size();
    std::vector<double> prefix(carriers + 1, 0.0);
    for (std::size_t k = 0; k < carriers; ++k)
        prefix[k + 1] = prefix[k] + raw[k];
    // Circular binary segmentation: cut out of the band the run whose noise is significantly not
    // the rest's, then the same in each piece, until no piece has one; each carrier reads its
    // piece's mean.
    std::vector<double> noise(carriers);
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
        // Summed over the piece itself, not as a difference of running sums, which would cost a
        // deep notch carrier read on its own all its digits.
        const double mean =
            std::accumulate(raw.begin() + static_cast<std::ptrdiff_t>(segment.first),
                            raw.begin() + static_cast<std::ptrdiff_t>(segment.last), 0.0) /
            static_cast<double>(segment.last - segment.first);
        std::fill(noise.begin() + static_cast<std::ptrdiff_t>(segment.first),
                  noise.begin() + static_cast<std::ptrdiff_t>(segment.last), mean);
    }
    return noise;
}

}  // namespace ultra::phy
