#include "rate/reading_law.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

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

OfdmReadingLaws lawsOf(const OfdmAnchors& member, const OfdmAnchors& steady,
                       std::span<const double, kOfdmRungCodes.size()> noise_db2) {
    OfdmReadingLaws laws{};
    for (std::size_t i = 0; i < laws.size(); ++i)
        laws[i] = {.member = member[i], .steady = steady[i], .noise_db2 = noise_db2[i]};
    return laws;
}

}  // namespace

std::optional<OfdmReadingLaws> ofdmReadingLaws(const phy::OfdmGeometry& geometry) {
    if (geometry == phy::kWideOfdm)
        return lawsOf(kWideOfdmAnchors, kWideSteadyAnchors, kWideReadingNoiseDb2);
    if (geometry == phy::kNarrowOfdm)
        return lawsOf(kNarrowOfdmAnchors, kNarrowSteadyAnchors, kNarrowReadingNoiseDb2);
    return std::nullopt;
}

double fadingShare(const ReadingLaw& law, std::span<const double> readings_db) {
    if (readings_db.empty()) return 1.0;
    const double mean = meanOf(readings_db);
    double squares = kPriorWeight * kPriorSpreadDb2;
    for (const double x : readings_db)
        squares += (x - mean) * (x - mean);
    const double spread = squares / (kPriorWeight + static_cast<double>(readings_db.size()) - 1.0);
    return std::clamp(1.0 - law.noise_db2 / spread, 0.0, 1.0);
}

double decodedShare(const ReadingLaw& law, std::span<const double> readings_db, double fading,
                    std::size_t members) {
    if (readings_db.empty()) return 0.0;
    double each = 0.0;
    for (const double x : readings_db)
        each += odds(decodeLogit(law.member, x));
    each /= static_cast<double>(readings_db.size());
    const double slope = decodeLogit(law.steady, law.steady.fifty_db + 1.0);
    const double steady =
        odds(widened(decodeLogit(law.steady, meanOf(readings_db)),
                     slope * slope * law.noise_db2 / static_cast<double>(members)));
    return fading * each + (1.0 - fading) * steady;
}

}  // namespace ultra::rate
