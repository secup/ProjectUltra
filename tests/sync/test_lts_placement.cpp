// Where a chirp-anchored burst starts by its LTS pair (docs/design/sync.md, The burst's place).
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <optional>
#include <random>
#include <span>
#include <vector>

#include "check.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sync/lts_placement.hpp"

namespace ultra::sync {

namespace {

constexpr auto kGeometry = phy::kWideOfdm;
constexpr std::size_t kFirst = 3000;  // the first path's first LTS sample

struct PathGain {
    std::size_t delay;
    double gain;
};

// The pair (each symbol its prefix and body) on each path, in complex noise of `sigma` a part.
std::vector<dsp::Complex> heard(const std::vector<PathGain>& paths, double sigma) {
    const std::vector<dsp::Complex> cells = phy::ltsCells(kGeometry);
    const std::size_t symbol = phy::symbolSamples(kGeometry);
    std::vector<dsp::Complex> stream(9000);
    for (std::size_t n = 0; n < phy::kLtsSymbols * symbol; ++n) {
        const double at =
            static_cast<double>(n % symbol) - static_cast<double>(kGeometry.cp_samples);
        std::complex<double> sum{};
        for (std::size_t c = 0; c < cells.size(); ++c)
            sum += std::complex<double>(cells[c]) *
                   std::polar(1.0, 2.0 * std::numbers::pi *
                                       static_cast<double>(phy::carrierBin(kGeometry, c)) * at /
                                       static_cast<double>(kGeometry.fft_size));
        for (const PathGain& path : paths)
            stream[kFirst + path.delay + n] += dsp::Complex(path.gain * sum);
    }
    std::mt19937_64 random(5);
    std::normal_distribution<double> noise(0.0, sigma);
    for (dsp::Complex& sample : stream)
        sample +=
            dsp::Complex(static_cast<float>(noise(random)), static_cast<float>(noise(random)));
    return stream;
}

// How far from the true first arrival the pair moves a chirp placed `late` samples after it.
std::optional<double> movedTo(const std::vector<PathGain>& paths, double late, double sigma = 0.8) {
    const LtsPlacement placement(kGeometry);
    const double truth = static_cast<double>(kFirst);
    const auto arrival = placement.firstArrival(heard(paths, sigma), 0, truth + late, 0.0);
    if (!arrival) return std::nullopt;
    return static_cast<double>(*arrival) - truth;
}

}  // namespace

// A chirp that locked on the last path, or between the two, is moved to the first, whichever is
// the stronger, down to one 9 dB under the path the chirp took.
ULTRA_TEST(aLateLockMovesToTheFirstArrival) {
    for (const double first : {1.0, 0.7, 0.35})
        for (const double late : {48.0, 96.0}) {
            const auto moved = movedTo({{0, first}, {96, 1.0}}, late);
            CHECK(moved.has_value());
            if (moved) CHECK(std::abs(*moved) <= 2.0);
        }
}

// The chirp's place stands where the window's advance absorbs its error, where the later path is
// the weaker one, and where no pair stands out of the noise.
ULTRA_TEST(aPlaceTheWindowAbsorbsStands) {
    for (const double late : {-8.0, 0.0, 20.0}) {
        CHECK(!movedTo({{0, 1.0}}, late));
        CHECK(!movedTo({{0, 1.0}, {96, 0.7}}, late));
        CHECK(!movedTo({{0, 1.0}, {24, 1.0}}, late));
    }
    CHECK(!movedTo({{0, 0.0}}, 96.0));
}

// Short of the samples the search needs, the chirp's place stands; with them, it reads the same
// whatever else the stream holds.
ULTRA_TEST(aPairNotYetHeardLeavesThePlace) {
    const LtsPlacement placement(kGeometry);
    const std::vector<dsp::Complex> stream = heard({{0, 1.0}, {96, 1.0}}, 0.8);
    const double predicted = static_cast<double>(kFirst) + 96.0;
    const auto ready = static_cast<std::size_t>(placement.readyAt(predicted));
    CHECK(ready <= stream.size());
    CHECK(!placement.firstArrival(std::span(stream).first(ready - 1), 0, predicted, 0.0));
    const auto whole = placement.firstArrival(stream, 0, predicted, 0.0);
    CHECK(whole.has_value());
    CHECK(placement.firstArrival(std::span(stream).first(ready), 0, predicted, 0.0) == whole);
    const auto from = static_cast<std::size_t>(placement.needFrom(predicted));
    CHECK(placement.firstArrival(std::span(stream).subspan(from), static_cast<SampleTime>(from),
                                 predicted, 0.0) == whole);
}

}  // namespace ultra::sync
