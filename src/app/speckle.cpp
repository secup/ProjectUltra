#include "app/speckle.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace ultra::app {

namespace {

// Up to this many times what noise alone varies by, a variation is taken for noise; from twice
// that on, wholly for a signal. Measured on noise, a carrier and a chirp (app.md).
constexpr double kNoiseUpTo = 1.5;

// The largest ratio between two levels of one line that noise alone mostly shows: 7 dB.
constexpr double kAlike = 5.0;

// How much of a difference from the average is kept.
double keptOf(double variation, double noise) {
    return std::clamp(variation / (kNoiseUpTo * noise) - 1.0, 0.0, 1.0);
}

// The variance over the squared mean of noise's power in `lines` successive lines' average. Two
// windowed transforms' powers are correlated by the square of their windows' normalised overlap.
double noiseVariation(std::span<const float> window, std::size_t lines) {
    std::vector<double> weights(kSpectrumAveraged + (lines - 1) * kSpectrumHopsPerLine);
    for (std::size_t line = 0; line < lines; ++line)
        for (std::size_t n = 0; n < kSpectrumAveraged; ++n)
            weights[line * kSpectrumHopsPerLine + n] +=
                1.0 / static_cast<double>(lines * kSpectrumAveraged);
    const auto overlap = [&window](std::size_t shift) {
        double sum = 0.0;
        for (std::size_t n = shift; n < window.size(); ++n)
            sum += static_cast<double>(window[n]) * window[n - shift];
        return sum;
    };
    const double energy = overlap(0);
    double variance = 0.0;
    for (std::size_t apart = 0; apart < weights.size(); ++apart) {
        const double alike = overlap(apart * kSpectrumHop) / energy;
        double pairs = 0.0;
        for (std::size_t n = apart; n < weights.size(); ++n)
            pairs += weights[n] * weights[n - apart];
        variance += (apart == 0 ? 1.0 : 2.0) * alike * alike * pairs;
    }
    return variance;
}

// The bins a level at `k` looks at.
struct Span {
    std::size_t from;
    std::size_t to;
};
Span binsAround(std::size_t k, std::size_t reach) {
    return {.from = k - std::min(k, reach), .to = std::min(k + reach, kSpectrumBins - 1)};
}

double meanAround(const SpectrumPowers& values, std::size_t k, std::size_t reach) {
    const Span bins = binsAround(k, reach);
    double sum = 0.0;
    for (std::size_t j = bins.from; j <= bins.to; ++j)
        sum += values.at(j);
    return sum / static_cast<double>(bins.to - bins.from + 1);
}

// Where the levels around `own` are of several kinds: the average of those like it, so that a
// carrier or an edge leaves no grain beside itself. But a level that stands out over `around`, the
// average of them all, and has few like it, is the carrier or the chirp, and stays.
double amongAlike(const SpeckleFilter::Around& lines, std::size_t k, double own, double around) {
    const Span bins = binsAround(k, SpeckleFilter::kBins);
    double sum = 0.0;
    double alike = 0.0;
    double all = 0.0;
    for (const SpectrumPowers* const line : lines) {
        if (line == nullptr) continue;
        for (std::size_t j = bins.from; j <= bins.to; ++j) {
            const double power = line->at(j);
            const double counts = power <= own * kAlike && power * kAlike >= own ? 1.0 : 0.0;
            sum += counts * power;
            alike += counts;
            all += 1.0;
        }
    }
    return alike == 0.0 || (own > around && alike < all / 2.0) ? own : sum / alike;
}

}  // namespace

SpeckleFilter::SpeckleFilter(std::span<const float> window)
    : line_(noiseVariation(window, 1)), lines_(noiseVariation(window, 2 * kLines + 1)) {}

SpectrumPowers SpeckleFilter::calmed(const Around& lines) const {
    const auto count = static_cast<double>(
        std::ranges::count_if(lines, [](const SpectrumPowers* line) { return line != nullptr; }));
    SpectrumPowers mean{};    // of each bin over the lines
    SpectrumPowers square{};  // of its square
    SpectrumPowers square_of_mean{};
    for (std::size_t k = 0; k < kSpectrumBins; ++k) {
        for (const SpectrumPowers* const line : lines) {
            if (line == nullptr) continue;
            mean.at(k) += line->at(k) / count;
            square.at(k) += line->at(k) * line->at(k) / count;
        }
        square_of_mean.at(k) = mean.at(k) * mean.at(k);
    }
    // Fewer lines average less of the noise away.
    const double lines_noise = lines_ * static_cast<double>(lines.size()) / count;

    SpectrumPowers out{};
    for (std::size_t k = 0; k < kSpectrumBins; ++k) {
        const double around = meanAround(mean, k, kBins);
        if (around <= 0.0) continue;
        const auto variation = [k](const SpectrumPowers& squares, double average,
                                   std::size_t bins) {
            return meanAround(squares, k, bins) / (average * average) - 1.0;
        };
        // Whether the bins differ, which a weak steady carrier shows best over all the lines.
        const double bins_differ = keptOf(variation(square_of_mean, around, kBins), lines_noise);
        const double calm = around + bins_differ * (mean.at(k) - around);
        const double differs = keptOf(variation(square, around, kBins), line_);
        out.at(k) = calm;
        if (differs == 0.0) continue;
        // Something is there. If it holds from line to line it shows as their average.
        const double moves =
            keptOf(meanAround(square, k, 1) / meanAround(square_of_mean, k, 1) - 1.0, line_);
        const double shown =
            mean.at(k) + moves * (amongAlike(lines, k, lines[kLines]->at(k), around) - mean.at(k));
        out.at(k) += differs * (shown - calm);
    }
    return out;
}

}  // namespace ultra::app
