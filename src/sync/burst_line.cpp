#include "sync/burst_line.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <utility>

namespace ultra::sync {

namespace {

constexpr std::size_t kRefits = 4;

double squared(double x) {
    return x * x;
}

}  // namespace

bool BurstLine::fits(const Line& line, const Arrival& arrival) const {
    return std::abs(arrival.offset - line.at(arrival.nominal)) < kCapSigmas * kArrivalSigma;
}

double BurstLine::cost(const Line& line) const {
    double sum = squared(line.offset / place_sigma_) + squared(line.slope / kSlopeSigma);
    for (const Arrival& arrival : arrivals_)
        sum += std::min(squared((arrival.offset - line.at(arrival.nominal)) / kArrivalSigma),
                        squared(kCapSigmas));
    return sum;
}

BurstLine::Line BurstLine::through(std::span<const Arrival> arrivals) const {
    // The normal equations of the Gaussian posterior, in units of the arrivals' variance.
    double n = squared(kArrivalSigma / place_sigma_);
    double x = 0.0;
    double xx = squared(kArrivalSigma / kSlopeSigma);
    double y = 0.0;
    double xy = 0.0;
    for (const Arrival& a : arrivals) {
        n += 1.0;
        x += a.nominal;
        xx += a.nominal * a.nominal;
        y += a.offset;
        xy += a.nominal * a.offset;
    }
    const double determinant = n * xx - x * x;  // positive: both priors are proper
    return {.offset = (y * xx - x * xy) / determinant, .slope = (n * xy - x * y) / determinant};
}

BurstLine::Line BurstLine::refined(Line line) const {
    std::vector<Arrival> held;
    for (std::size_t refit = 0; refit < kRefits; ++refit) {
        const std::vector<Arrival> before = std::exchange(held, {});
        std::ranges::copy_if(arrivals_, std::back_inserter(held),
                             [&](const Arrival& a) { return fits(line, a); });
        if (refit > 0 && held == before) break;
        line = through(held);
    }
    return line;
}

// The capped cost has many minima: it is searched from the nominal places, from every arrival
// together and from each pair, a burst's 14 frames at most.
void BurstLine::add(double nominal, double offset) {
    arrivals_.push_back({.nominal = nominal, .offset = offset});
    Line best{};
    const auto consider = [&](const Line& start) {
        const Line line = refined(start);
        if (cost(line) < cost(best)) best = line;
    };
    consider({});
    consider(through(arrivals_));
    for (std::size_t i = 0; i < arrivals_.size(); ++i)
        for (std::size_t j = i + 1; j < arrivals_.size(); ++j)
            consider(through(std::array{arrivals_[i], arrivals_[j]}));
    line_ = best;
}

}  // namespace ultra::sync
