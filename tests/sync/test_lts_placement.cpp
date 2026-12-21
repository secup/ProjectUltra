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

// How far from the true first arrival the pair puts it, for a chirp placed `late` samples after it.
std::optional<double> movedTo(const std::vector<PathGain>& paths, double late, double sigma = 0.8) {
    const LtsPlacement placement(kGeometry);
    const double truth = static_cast<double>(kFirst);
    const auto arrival = placement.firstArrival(heard(paths, sigma), 0, truth + late, 0.0);
    if (!arrival) return std::nullopt;
    return static_cast<double>(*arrival) - truth;
}

}  // namespace

// Wherever the chirp locked, the pair shows the first path, whichever is the stronger, down to one
// 9 dB under the other.
ULTRA_TEST(thePairShowsTheFirstArrivalWhereverTheChirpLocked) {
    for (const double first : {1.0, 0.7, 0.35})
        for (const double late : {0.0, 48.0, 96.0}) {
            const auto moved = movedTo({{0, first}, {96, 1.0}}, late);
            CHECK(moved.has_value());
            if (moved) CHECK(std::abs(*moved) <= 2.0);
        }
    // A lone path, or a weaker one after it, is its own first arrival.
    for (const double late : {-8.0, 0.0, 20.0}) {
        for (const auto& paths : {std::vector<PathGain>{{0, 1.0}}, {{0, 1.0}, {96, 0.7}}}) {
            const auto moved = movedTo(paths, late);
            CHECK(moved.has_value());
            if (moved) CHECK(std::abs(*moved) <= 2.0);
        }
    }
    CHECK(!movedTo({{0, 0.0}}, 96.0));  // no pair
}

// The arrival is never further before the chirp's place than kFurthestMove, a fraction included:
// a path before that is not the channel's.
ULTRA_TEST(noArrivalLiesBeyondTheFurthestMove) {
    for (const double late : {118.0, 120.5, 140.0, 200.0}) {
        const auto moved = movedTo({{0, 0.7}, {96, 1.0}}, late);
        if (moved) CHECK(late - *moved <= static_cast<double>(LtsPlacement::kFurthestMove));
    }
}

// A span short of the samples the search needs, at either end, gives no arrival; with them, it
// reads the same whatever else the stream holds.
ULTRA_TEST(aPairNotWhollyHeldGivesNoArrival) {
    const LtsPlacement placement(kGeometry);
    const std::vector<dsp::Complex> stream = heard({{0, 1.0}, {96, 1.0}}, 0.8);
    const double predicted = static_cast<double>(kFirst) + 96.0;
    const auto ready = static_cast<std::size_t>(placement.readyAt(predicted));
    const auto from = static_cast<std::size_t>(placement.needFrom(predicted));
    const auto read = [&](std::size_t first, std::size_t last) {
        return placement.firstArrival(std::span(stream).subspan(first, last - first),
                                      static_cast<SampleTime>(first), predicted, 0.0);
    };
    const auto whole = read(0, stream.size());
    CHECK(whole.has_value());
    CHECK(read(from, ready) == whole);
    CHECK(!read(from, ready - 1));
    CHECK(!read(from + 1, ready));
    CHECK(!read(ready + 1, stream.size()));
}

// Silence shows no arrival, and a stream's place in the session changes nothing.
ULTRA_TEST(anArrivalIsTheSameAnywhereInTheSession) {
    const LtsPlacement placement(kGeometry);
    const std::vector<dsp::Complex> silence(9000);
    CHECK(!placement.firstArrival(silence, 0, 3000.0, 0.0));
    const std::vector<dsp::Complex> stream = heard({{0, 0.7}, {96, 1.0}}, 0.8);
    const double predicted = static_cast<double>(kFirst) + 96.0;
    const auto early = placement.firstArrival(stream, 0, predicted, 0.0);
    constexpr SampleTime kLater = 1'000'000;
    const auto late = placement.firstArrival(stream, kLater, predicted + 1e6, 0.0);
    CHECK(early && late);
    if (early && late) CHECK(*late == *early + kLater);
}

}  // namespace ultra::sync
