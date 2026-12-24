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

std::vector<float> windowOf() {
    const dsp::KaiserWindow kaiser(dsp::kaiserBeta(kWindowDb));
    std::vector<float> window;
    window.reserve(kSpectrumWindow);
    for (std::size_t n = 0; n < kSpectrumWindow; ++n)
        window.push_back(static_cast<float>(
            kaiser(2.0 * static_cast<double>(n) / static_cast<double>(kSpectrumWindow) - 1.0)));
    return window;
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

Spectrum::Spectrum(Band band)
    : window_(windowOf()), speckle_(window_), work_(kSpectrumFft), band_(band), lines_(kKept) {
    average_.fill(levelOf(0.0));
}

void Spectrum::listenOn(Band band) {
    if (band == band_) return;
    band_ = band;
    medians_.clear();
}

// Its floor, and what was measured over that. The lines made of it stay.
void Spectrum::forgetInput() {
    medians_.clear();
    raw_.clear();
    mean_.fill(0.0);
    average_.fill(levelOf(0.0));
}

void Spectrum::take(const HeardBlock& block) {
    if (block.after == After::NewInput) forgetInput();
    if (block.after != After::TheLastBlock) {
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
        if (++hops_ == kSpectrumHopsPerLine) makeRaw();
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
    if (recent_.size() == kSpectrumAveraged) recent_.pop_front();
    SpectrumPowers& power = recent_.emplace_back();
    for (std::size_t k = 0; k < kSpectrumBins; ++k)
        power.at(k) = static_cast<double>(std::norm(work_[k]));
}

void Spectrum::makeRaw() {
    hops_ = 0;
    if (raw_.size() == 2 * SpeckleFilter::kLines + 1) raw_.pop_front();
    Raw& raw = raw_.emplace_back();
    raw.deaf = recent_.empty();
    if (!raw.deaf) {
        for (const SpectrumPowers& one : recent_)
            for (std::size_t k = 0; k < kSpectrumBins; ++k)
                raw.power.at(k) += one.at(k) / static_cast<double>(recent_.size());
        trackFloor(raw.power);
        const double floor = std::pow(10.0, floor_db_ / 10.0);
        for (double& power : raw.power)
            power /= floor;
    }
    if (raw_.size() > SpeckleFilter::kLines) makeLine();
}

// The line SpeckleFilter::kLines before the newest.
void Spectrum::makeLine() {
    const std::size_t own = raw_.size() - 1 - SpeckleFilter::kLines;
    SpectrumLine& line = lines_.at(count_++ % kKept);
    line.deaf = raw_[own].deaf;
    if (line.deaf) return;
    SpeckleFilter::Around around{};
    for (std::size_t n = 0; n < raw_.size(); ++n)
        if (!raw_[n].deaf) around.at(n + SpeckleFilter::kLines - own) = &raw_[n].power;
    const SpectrumPowers power = speckle_.calmed(around);
    const double step = stepOf(kAverageS);
    for (std::size_t k = 0; k < kSpectrumBins; ++k) {
        line.levels.at(k) = levelOf(power.at(k));
        mean_.at(k) += step * (power.at(k) - mean_.at(k));
    }
    for (std::size_t k = 0; k < kSpectrumBins; ++k) {
        const double beside =
            mean_.at(k == 0 ? 1 : k - 1) + mean_.at(std::min(k + 1, kSpectrumBins - 1));
        average_.at(k) = levelOf((2.0 * mean_.at(k) + beside) / 4.0);
    }
}

// The floor is the band's median power in the quietest of the recent lines. The median over
// frequency ignores a narrow signal; the quietest lines are the pauses of one that fills the band.
void Spectrum::trackFloor(const SpectrumPowers& power) {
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
