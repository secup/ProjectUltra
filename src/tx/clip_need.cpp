#include "tx/clip_need.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>

#include "base/design_channel.hpp"
#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "phy/constellation.hpp"

namespace ultra::tx {

namespace {

// The fades: kFadeDraws two-path realisations per design channel, from kFadeSeed, each static over
// its frame: a static surrogate that deliberately omits the frame's time diversity and the ICI. It
// is not that the channel holds still: over a 2592-cell frame (1.17 s wideband, 6.9 s at 500 Hz)
// the Gaussian correlation exp(-(pi f dt)^2 / 2) falls to 0.94 / 0.19 / 0.001 wideband for Good,
// Moderate and Poor, and under 0.1 for all three at 500 Hz (Codex). It ranks the pairs; the
// time-varying paired FER is what checks them (tx.md, The clip ratio).
constexpr std::size_t kFadeDraws = 256;
constexpr std::uint64_t kFadeSeed = 0x66616465;  // "fade"

// The information table: per coded bit, every kTableStepDb from kTableLowDb to kTableHighDb,
// interpolated monotonically between its points (Fritsch-Carlson). Below it the information is
// proportional to the SNR (its slope at 0); above it, the table's last value.
constexpr double kTableLowDb = -20.0;
constexpr double kTableHighDb = 45.0;
constexpr double kTableStepDb = 1.0;

// The need's search: a bracket wide enough for any rung, halved to 1e-3 dB.
constexpr double kSearchLowDb = -40.0;
constexpr double kSearchHighDb = 80.0;
constexpr int kSearchSteps = 17;

double fromDb(double db) {
    return std::pow(10.0, db / 10.0);
}

// A standard normal from SplitMix64 (Box-Muller on two 53-bit uniforms in (0, 1]).
double normal(std::uint64_t& state) {
    constexpr double kUnit = 1.0 / 9007199254740992.0;  // 2^-53
    const double u1 = (static_cast<double>(splitmix64Next(state) >> 11U) + 1.0) * kUnit;
    const double u2 = static_cast<double>(splitmix64Next(state) >> 11U) * kUnit;
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * std::numbers::pi * u2);
}

// A design channel's power gains, draw-major: kFadeDraws frames of two equal paths delay_s apart
// (each of mean power 1/2), at each carrier's frequency.
std::vector<double> fadeGains(const phy::OfdmGeometry& geometry, const ItuChannel& channel,
                              std::uint64_t seed) {
    std::vector<double> gains;
    gains.reserve(kFadeDraws * geometry.carriers);
    std::uint64_t state = seed;
    for (std::size_t d = 0; d < kFadeDraws; ++d) {
        std::array<std::complex<double>, 2> path{};
        for (std::complex<double>& a : path)
            a = {0.5 * normal(state), 0.5 * normal(state)};
        for (std::size_t c = 0; c < geometry.carriers; ++c) {
            const double hz = static_cast<double>(phy::carrierBin(geometry, c)) * kSampleRateHz /
                              static_cast<double>(geometry.fft_size);
            const std::complex<double> h =
                path[0] + path[1] * std::polar(1.0, -2.0 * std::numbers::pi * hz * channel.delay_s);
            gains.push_back(std::norm(h));
        }
    }
    return gains;
}

// Each carrier's coherent power and distortion floor (D_k / P_k) at one pair.
struct CarrierPowers {
    std::span<const double> coherent;
    std::span<const double> floor;
};

// The median over the draws of a frame's mean information at x (linear), each carrier at its own
// coherent power and distortion floor.
double medianInformation(const InformationCurve& curve, std::span<const double> gains,
                         const CarrierPowers& powers, double x, std::vector<double>& frames) {
    const std::span<const double> coherent = powers.coherent;
    const std::span<const double> floor = powers.floor;
    const std::size_t carriers = coherent.size();
    const std::size_t draws = gains.size() / carriers;
    frames.resize(draws);
    for (std::size_t d = 0; d < draws; ++d) {
        double sum = 0.0;
        for (std::size_t c = 0; c < carriers; ++c) {
            const double signal = gains[d * carriers + c] * coherent[c] * x;
            sum += curve.at(1.0 / (1.0 / signal + floor[c]));
        }
        frames[d] = sum / static_cast<double>(carriers);
    }
    const auto middle = frames.begin() + static_cast<std::ptrdiff_t>(draws / 2);
    std::nth_element(frames.begin(), middle, frames.end());
    return *middle;
}

// The x in dB where the median frame meets the threshold; infinite if it never does.
double channelRequiredDb(const InformationCurve& curve, std::span<const double> gains,
                         const CarrierPowers& powers, double threshold) {
    std::vector<double> frames;
    const auto meets = [&](double db) {
        return medianInformation(curve, gains, powers, fromDb(db), frames) >= threshold;
    };
    if (!meets(kSearchHighDb)) return std::numeric_limits<double>::infinity();
    double low = kSearchLowDb;
    double high = kSearchHighDb;
    for (int step = 0; step < kSearchSteps; ++step) {
        const double mid = 0.5 * (low + high);
        (meets(mid) ? high : low) = mid;
    }
    return high;
}

}  // namespace

InformationCurve::InformationCurve(Modulation modulation) {
    const phy::Constellation constellation = phy::constellationOf(modulation);
    const auto bits = static_cast<double>(constellation.bits);
    const auto points =
        static_cast<std::size_t>(std::lround((kTableHighDb - kTableLowDb) / kTableStepDb)) + 1;
    values_.resize(points);
    for (std::size_t i = 0; i < points; ++i)
        values_[i] =
            phy::bicmInformation(constellation,
                                 fromDb(kTableLowDb + static_cast<double>(i) * kTableStepDb)) /
            bits;
    slopes_.assign(points, 0.0);
    std::vector<double> secant(points - 1);
    for (std::size_t i = 0; i + 1 < points; ++i)
        secant[i] = (values_[i + 1] - values_[i]) / kTableStepDb;
    slopes_.front() = secant.front();
    slopes_.back() = secant.back();
    for (std::size_t i = 1; i + 1 < points; ++i)
        slopes_[i] =
            secant[i - 1] * secant[i] <= 0.0 ? 0.0 : 2.0 / (1.0 / secant[i - 1] + 1.0 / secant[i]);
}

double InformationCurve::at(double snr) const {
    const double low = fromDb(kTableLowDb);
    if (snr <= low) return values_.front() * std::max(snr, 0.0) / low;
    const double db = 10.0 * std::log10(snr);
    if (db >= kTableHighDb) return values_.back();
    const double position = (db - kTableLowDb) / kTableStepDb;
    const auto i = std::min(static_cast<std::size_t>(position), values_.size() - 2);
    const double t = position - static_cast<double>(i);
    const double t2 = t * t;
    const double t3 = t2 * t;
    return (2.0 * t3 - 3.0 * t2 + 1.0) * values_[i] +
           (t3 - 2.0 * t2 + t) * kTableStepDb * slopes_[i] +
           (-2.0 * t3 + 3.0 * t2) * values_[i + 1] + (t3 - t2) * kTableStepDb * slopes_[i + 1];
}

NeedModel::NeedModel(const phy::OfdmGeometry& geometry, Modulation modulation)
    : curve_(modulation), channels_{std::vector<double>(geometry.carriers, 1.0)} {
    std::uint64_t seed = kFadeSeed;
    for (const ItuChannel& channel : {kItuGood, kItuModerate, kItuPoor})
        channels_.push_back(fadeGains(geometry, channel, splitmix64Next(seed)));
}

double NeedModel::requiredDb(std::span<const double> coherent, std::span<const double> floor,
                             double threshold) const {
    double worst = -std::numeric_limits<double>::infinity();
    for (const std::vector<double>& gains : channels_)
        worst = std::max(
            worst,
            channelRequiredDb(curve_, gains, {.coherent = coherent, .floor = floor}, threshold));
    return worst;
}

}  // namespace ultra::tx
