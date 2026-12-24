#include "app/spectrum.hpp"

#include <algorithm>
#include <cmath>

#include "dsp/kaiser.hpp"
#include "engine/data_geometry.hpp"
#include "phy/ofdm.hpp"

namespace ultra::app {

namespace {

// Kaiser's attenuation, for a window whose leakage stays 60 dB under a carrier (test_spectrum).
constexpr double kWindowDb = 90.0;
// The transforms a line averages reach into the line before it. More would calm the noise further
// and blur a chirp.
constexpr std::size_t kAveraged = 2 * kSpectrumHopsPerLine;
// The floor is looked for over the last 30 s: longer than a burst can last, so that a pause is
// always among them.
constexpr std::size_t kFloorLines = 600;
static_assert(kFloorLines * kSpectrumLineSamples > engine::kMaxBurstSamples);
// The share of those lines the pauses fill at least: 0.3 s of them.
constexpr std::size_t kPauseShare = 100;
constexpr double kFloorSmoothingS = 1.0;
constexpr double kAverageS = 0.3;
constexpr double kLowestRatio = 1e-3;  // of the floor: a filter's stopband

double stepOf(double time_constant_s) {
    return 1.0 - std::exp(-1.0 / (kSpectrumLinesPerSecond * time_constant_s));
}

float levelOf(double ratio) {
    return static_cast<float>(dbFromPowerRatio(std::max(ratio, kLowestRatio)));
}

}  // namespace

AudioSpan carriedSpan(Band band) {
    const phy::OfdmGeometry& geometry = phy::ofdmOf(band);
    const double spacing = phy::carrierSpacingHz(geometry);
    const auto edge = [&](std::size_t carrier, double half) {
        return (static_cast<double>(phy::carrierBin(geometry, carrier)) + half) * spacing;
    };
    return {.low_hz = edge(0, -0.5), .high_hz = edge(geometry.carriers - 1, 0.5)};
}

Spectrum::Spectrum(Band band) : work_(kSpectrumFft), band_(band), lines_(kKept) {
    const dsp::KaiserWindow kaiser(dsp::kaiserBeta(kWindowDb));
    window_.reserve(kSpectrumWindow);
    for (std::size_t n = 0; n < kSpectrumWindow; ++n)
        window_.push_back(static_cast<float>(
            kaiser(2.0 * static_cast<double>(n) / static_cast<double>(kSpectrumWindow) - 1.0)));
    average_.fill(levelOf(0.0));
}

void Spectrum::listenOn(Band band) {
    if (band == band_) return;
    band_ = band;
    medians_.clear();
}

void Spectrum::take(const HeardBlock& block) {
    if (block.gap) {
        pending_.clear();
        recent_.clear();
        deaf_until_ = 0;
        hops_ = 0;
    }
    pending_.insert(pending_.end(), block.audio().begin(), block.audio().end());
    if (block.deaf) deaf_until_ = pending_.size();
    while (pending_.size() >= kSpectrumWindow) {
        transform();
        pending_.erase(pending_.begin(), pending_.begin() + kSpectrumHop);
        deaf_until_ -= std::min(deaf_until_, kSpectrumHop);
        if (++hops_ == kSpectrumHopsPerLine) makeLine();
    }
}

double Spectrum::nextLine() const {
    constexpr std::size_t kHeld = kSpectrumWindow - kSpectrumHop;  // between two transforms
    const std::size_t further = pending_.size() - std::min(pending_.size(), kHeld);
    return static_cast<double>(hops_ * kSpectrumHop + further) /
           static_cast<double>(kSpectrumLineSamples);
}

void Spectrum::transform() {
    if (deaf_until_ != 0) {
        recent_.clear();
        return;
    }
    std::ranges::fill(work_, dsp::Complex{});
    for (std::size_t n = 0; n < kSpectrumWindow; ++n)
        work_[n] = pending_[n] * window_[n];
    fft_.forward(work_);
    if (recent_.size() == kAveraged) recent_.pop_front();
    Powers& power = recent_.emplace_back();
    for (std::size_t k = 0; k < kSpectrumBins; ++k)
        power.at(k) = static_cast<double>(std::norm(work_[k]));
}

void Spectrum::makeLine() {
    hops_ = 0;
    SpectrumLine& line = lines_.at(count_++ % kKept);
    line.deaf = recent_.empty();
    if (line.deaf) return;
    Powers power{};
    for (const Powers& one : recent_)
        for (std::size_t k = 0; k < kSpectrumBins; ++k)
            power.at(k) += one.at(k) / static_cast<double>(recent_.size());
    trackFloor(power);
    const double floor = std::pow(10.0, floor_db_ / 10.0);
    const double step = stepOf(kAverageS);
    for (std::size_t k = 0; k < kSpectrumBins; ++k) {
        const double ratio = power.at(k) / floor;
        line.levels.at(k) = levelOf(ratio);
        mean_.at(k) += step * (ratio - mean_.at(k));
    }
    for (std::size_t k = 0; k < kSpectrumBins; ++k) {
        const double beside =
            mean_.at(k == 0 ? 1 : k - 1) + mean_.at(std::min(k + 1, kSpectrumBins - 1));
        average_.at(k) = levelOf((2.0 * mean_.at(k) + beside) / 4.0);
    }
}

// The floor is the band's median power in the quietest of the recent lines. The median over
// frequency ignores a narrow signal; the quietest lines are the pauses of one that fills the band.
void Spectrum::trackFloor(const Powers& power) {
    const AudioSpan span = carriedSpan(band_);
    std::vector<double> in_band;
    for (std::size_t k = 0; k < kSpectrumBins; ++k) {
        const double hz = static_cast<double>(k) * kSpectrumBinHz;
        if (hz >= span.low_hz && hz <= span.high_hz) in_band.push_back(power.at(k));
    }
    const auto middle = in_band.begin() + static_cast<std::ptrdiff_t>(in_band.size() / 2);
    std::ranges::nth_element(in_band, middle);
    if (*middle <= 0.0) return;  // digital silence has no noise to measure
    const bool first = medians_.empty();
    medians_.push_back(dbFromPowerRatio(*middle));
    if (medians_.size() > kFloorLines) medians_.pop_front();
    std::vector<double> ordered(medians_.begin(), medians_.end());
    const auto quiet = ordered.begin() + static_cast<std::ptrdiff_t>(ordered.size() / kPauseShare);
    std::ranges::nth_element(ordered, quiet);
    floor_db_ += (first ? 1.0 : stepOf(kFloorSmoothingS)) * (*quiet - floor_db_);
}

}  // namespace ultra::app
