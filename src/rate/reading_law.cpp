#include "rate/reading_law.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <vector>

namespace ultra::rate {
namespace {

// The prior: a quarter of a reading's say, of a spread of 1 dB (rate.md).
constexpr double kPriorWeight = 0.25;
constexpr double kPriorSpreadDb2 = 1.0;

double odds(double logit) {
    return 1.0 / (1.0 + std::exp(-logit));
}

double meanOf(std::span<const double> values) {
    return std::accumulate(values.begin(), values.end(), 0.0) / static_cast<double>(values.size());
}

// The logistic curve averaged over a normal error of variance v of its argument: the logistic of
// the same centre, wider. A logistic is close to a normal curve 1.7 wide.
double widened(double logit, double logit_variance) {
    constexpr double kProbit2 = 1.7 * 1.7;
    return logit / std::sqrt(1.0 + logit_variance / kProbit2);
}

double decibels(double ratio) {
    return 10.0 * std::log10(ratio);
}

double onMemberCurve(const ReadingLaw& law, std::span<const double> readings_db) {
    double sum = 0.0;
    for (const double x : readings_db)
        sum += odds(decodeLogit(law.member, x));
    return readings_db.empty() ? 0.0 : sum / static_cast<double>(readings_db.size());
}

// How much of the readings' spread is the channel's, 0 (steady) to 1. Few readings say little: a
// weak prior holds the channel to fade.
double fadingShare(const ReadingLaw& law, std::span<const double> readings_db) {
    if (readings_db.empty()) return 1.0;
    const double mean = meanOf(readings_db);
    double squares = kPriorWeight * kPriorSpreadDb2;
    for (const double x : readings_db)
        squares += (x - mean) * (x - mean);
    const double spread = squares / (kPriorWeight + static_cast<double>(readings_db.size()) - 1.0);
    return std::clamp(1.0 - law.noise_db2 / spread, 0.0, 1.0);
}

// The share decoded of the sends with these readings, members or pairs of them: `fading` is their
// window's share, of `members` readings.
double decodedShare(const ReadingLaw& law, std::span<const double> readings_db, double fading,
                    std::size_t members) {
    if (readings_db.empty()) return 0.0;
    const double slope = decodeLogit(law.steady, law.steady.fifty_db + 1.0);
    const double steady =
        odds(widened(decodeLogit(law.steady, meanOf(readings_db)),
                     slope * slope * law.noise_db2 / static_cast<double>(members)));
    return fading * onMemberCurve(law, readings_db) + (1.0 - fading) * steady;
}

// The reading that stands apart, or their count if none does: one member in a short fade, or one
// bad reading, further from the median than a steady channel's noise puts it. It would pass for a
// fading channel, so it is read by itself. Of three readings none can be told from the rest.
std::size_t standingApart(const ReadingLaw& law, std::span<const double> readings_db) {
    constexpr std::size_t kFewest = 4;
    constexpr double kDeviations = 3.0;
    if (readings_db.size() < kFewest) return readings_db.size();
    std::vector<double> sorted(readings_db.begin(), readings_db.end());
    std::ranges::sort(sorted);
    const double median = (sorted[(sorted.size() - 1) / 2] + sorted[sorted.size() / 2]) / 2.0;
    const auto away = [median](double x) { return std::abs(x - median); };
    const auto furthest = std::ranges::max_element(readings_db, {}, away);
    if (away(*furthest) <= kDeviations * std::sqrt(law.noise_db2)) return readings_db.size();
    return static_cast<std::size_t>(furthest - readings_db.begin());
}

}  // namespace

std::optional<OfdmReadingLaws> ofdmReadingLaws(const phy::OfdmGeometry& geometry) {
    const std::optional<OfdmAnchors> member = ofdmAnchors(geometry);
    if (!member) return std::nullopt;
    const bool wide = geometry == phy::kWideOfdm;
    OfdmReadingLaws laws{};
    for (std::size_t i = 0; i < laws.size(); ++i)
        laws[i] = {.member = (*member)[i],
                   .steady = wide ? kWideSteadyAnchors[i] : (*member)[i],
                   .noise_db2 = wide ? kWideReadingNoiseDb2[i] : 0.0};
    return laws;
}

WindowShares windowShares(const ReadingLaw& law, std::span<const double> powers,
                          std::size_t missing) {
    std::vector<double> readings;
    readings.reserve(powers.size());
    for (const double power : powers) {
        assert(std::isfinite(power) && power > 0.0);
        readings.push_back(decibels(power));
    }
    const std::size_t odd = standingApart(law, readings);
    std::vector<double> once;
    std::vector<double> twice;
    std::vector<double> with_odd;  // the odd one's pairs
    for (std::size_t a = 0; a < powers.size(); ++a) {
        if (a != odd) once.push_back(readings[a]);
        for (std::size_t b = a; b < powers.size(); ++b)
            (a == odd || b == odd ? with_odd : twice).push_back(decibels(powers[a] + powers[b]));
    }
    const double fading = fadingShare(law, once);
    const auto over = [](double sum, std::size_t count) {
        return count == 0 ? 0.0 : sum / static_cast<double>(count);
    };
    const double odd_once =
        odd < readings.size() ? odds(decodeLogit(law.member, readings[odd])) : 0.0;
    const double singles =
        static_cast<double>(once.size()) * decodedShare(law, once, fading, once.size());
    const double pairs =
        static_cast<double>(twice.size()) * decodedShare(law, twice, fading, once.size()) +
        static_cast<double>(with_odd.size()) * onMemberCurve(law, with_odd);
    return withMissing({.once = over(singles + odd_once, powers.size()),
                        .twice = over(pairs, twice.size() + with_odd.size())},
                       powers.size(), missing);
}

WindowShares withMissing(WindowShares live_shares, std::size_t live, std::size_t missing) {
    if (live == 0) return {.once = 0.0, .twice = 0.0};
    const auto pairs = [](double members) { return members * (members + 1.0) / 2.0; };
    const auto n = static_cast<double>(live);
    const auto all = static_cast<double>(live + missing);
    return {.once = n * live_shares.once / all,
            .twice = (pairs(n) * live_shares.twice +
                      n * static_cast<double>(missing) * live_shares.once) /
                     pairs(all)};
}

}  // namespace ultra::rate
