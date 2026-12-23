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

// Which readings stand apart: members in a short fade, or bad readings, further from the median
// than a steady channel's noise puts them. A few would pass for a fading channel, so each is read
// by itself. Of three readings none can be told from the rest.
std::vector<bool> standingApart(const ReadingLaw& law, std::span<const double> readings_db) {
    constexpr std::size_t kFewest = 4;
    constexpr double kDeviations = 3.0;
    std::vector<bool> apart(readings_db.size(), false);
    if (readings_db.size() < kFewest) return apart;
    std::vector<double> sorted(readings_db.begin(), readings_db.end());
    std::ranges::sort(sorted);
    const double median = (sorted[(sorted.size() - 1) / 2] + sorted[sorted.size() / 2]) / 2.0;
    for (std::size_t i = 0; i < apart.size(); ++i)
        apart[i] = std::abs(readings_db[i] - median) > kDeviations * std::sqrt(law.noise_db2);
    return apart;
}

// A window's members, or its pairs, by what they read: with the others, or by themselves.
struct Sends {
    std::vector<double> together;
    std::vector<double> apart;
};

double shareOf(const ReadingLaw& law, const Sends& sends, double fading, std::size_t members) {
    const auto together = static_cast<double>(sends.together.size());
    const auto apart = static_cast<double>(sends.apart.size());
    if (together + apart == 0.0) return 0.0;
    return (together * decodedShare(law, sends.together, fading, members) +
            apart * onMemberCurve(law, sends.apart)) /
           (together + apart);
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
    const std::vector<bool> apart = standingApart(law, readings);
    Sends once;
    Sends twice;
    for (std::size_t a = 0; a < powers.size(); ++a) {
        (apart[a] ? once.apart : once.together).push_back(readings[a]);
        for (std::size_t b = a; b < powers.size(); ++b)
            (apart[a] || apart[b] ? twice.apart : twice.together)
                .push_back(decibels(powers[a] + powers[b]));
    }
    const double fading = fadingShare(law, once.together);
    const std::size_t members = once.together.size();
    return withMissing({.once = shareOf(law, once, fading, members),
                        .twice = shareOf(law, twice, fading, members)},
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
