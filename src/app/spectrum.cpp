#include "app/spectrum.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <span>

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
constexpr double kLowestDb = -30.0;      // over the floor: a filter's stopband
constexpr double kLowestSentDb = -90.0;  // the window's leakage

double stepOf(double time_constant_s) {
    return 1.0 - std::exp(-1.0 / (kSpectrumLinesPerSecond * time_constant_s));
}

float levelOf(double ratio, Sound sound) {
    const double lowest = sound == Sound::Sent ? kLowestSentDb : kLowestDb;
    return static_cast<float>(dbFromPowerRatio(std::max(ratio, powerRatioFromDb(lowest))));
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
    received_.levels.fill(levelOf(0.0, Sound::Received));
    sendAt(1.0);
}

void Spectrum::sendAt(double peak) {
    // A carrier's transform is half its amplitude times the window's sum.
    const double sum = std::accumulate(window_.begin(), window_.end(), 0.0);
    sent_reference_ = std::pow(peak * sum / 2.0, 2.0);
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
    received_.mean.fill(0.0);
    received_.levels.fill(levelOf(0.0, Sound::Received));
}

void Spectrum::take(const HeardBlock& block) {
    if (block.after == After::NewInput) forgetInput();
    if (block.after != After::TheLastBlock) {
        pending_.clear();
        recent_.clear();
        sounds_.clear();
        hops_ = 0;
    }
    pending_.insert(pending_.end(), block.audio().begin(), block.audio().end());
    sounds_.resize(pending_.size(), block.sound);
    while (pending_.size() >= kSpectrumWindow) {
        transform();
        pending_.erase(pending_.begin(), pending_.begin() + kSpectrumHop);
        sounds_.erase(sounds_.begin(), sounds_.begin() + kSpectrumHop);
        if (++hops_ == kSpectrumHopsPerLine) makeRaw();
    }
}

double Spectrum::nextLine() const {
    constexpr std::size_t kHeld = kSpectrumWindow - kSpectrumHop;  // between two transforms
    const std::size_t further = pending_.size() - std::min(pending_.size(), kHeld);
    return static_cast<double>(hops_ * kSpectrumHop + further) /
           static_cast<double>(kSpectrumLineSamples);
}

// Whose sound the next transform shows. Received only where nothing else is near. Sent from the
// first of the station's own sound to its last, with a pause shorter than the window: the window's
// middle has some on both sides.
Sound Spectrum::windowSound() const {
    if (std::ranges::all_of(sounds_, [](Sound one) { return one == Sound::Received; }))
        return Sound::Received;
    const auto sends = [](std::span<const Sound> sounds) {
        return std::ranges::find(sounds, Sound::Sent) != sounds.end();
    };
    constexpr std::size_t kHalf = kSpectrumWindow / 2;
    const std::span sounds(sounds_);
    return sends(sounds.first(kHalf)) && sends(sounds.subspan(kHalf, kHalf)) ? Sound::Sent
                                                                             : Sound::NotHeard;
}

void Spectrum::transform() {
    const Sound sound = windowSound();
    if (sound != recent_sound_) recent_.clear();
    recent_sound_ = sound;
    if (sound == Sound::NotHeard) return;
    std::ranges::fill(work_, dsp::Complex{});
    // The other's samples are silence: no transform is of both.
    for (std::size_t n = 0; n < kSpectrumWindow; ++n)
        if (sounds_[n] == sound) work_[n] = pending_[n] * window_[n];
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
    raw.sound = recent_sound_;
    if (raw.sound != Sound::NotHeard) {
        for (const SpectrumPowers& one : recent_)
            for (std::size_t k = 0; k < kSpectrumBins; ++k)
                raw.power.at(k) += one.at(k) / static_cast<double>(recent_.size());
        if (raw.sound == Sound::Received) trackFloor(raw.power);
        const double reference =
            raw.sound == Sound::Sent ? sent_reference_ : std::pow(10.0, floor_db_ / 10.0);
        for (double& power : raw.power)
            power /= reference;
    }
    if (raw_.size() > SpeckleFilter::kLines) makeLine();
}

// The line SpeckleFilter::kLines before the newest.
void Spectrum::makeLine() {
    const std::size_t own = raw_.size() - 1 - SpeckleFilter::kLines;
    const bool goes_on = newest() == raw_[own].sound;
    SpectrumLine& line = lines_.at(count_++ % kKept);
    line.sound = raw_[own].sound;
    if (line.sound == Sound::NotHeard) return;
    SpeckleFilter::Around around{};
    for (std::size_t n = 0; n < raw_.size(); ++n)
        if (raw_[n].sound == line.sound)
            around.at(n + SpeckleFilter::kLines - own) = &raw_[n].power;
    const SpectrumPowers power = speckle_.calmed(around);
    for (std::size_t k = 0; k < kSpectrumBins; ++k)
        line.levels.at(k) = levelOf(power.at(k), line.sound);
    // A transmission is not averaged with the one before it.
    const bool afresh = line.sound == Sound::Sent && !goes_on;
    average(line.sound, power, afresh ? 1.0 : stepOf(kAverageS));
}

void Spectrum::average(Sound sound, const SpectrumPowers& power, double step) {
    auto& [mean, levels] = sound == Sound::Sent ? sent_ : received_;
    for (std::size_t k = 0; k < kSpectrumBins; ++k)
        mean.at(k) += step * (power.at(k) - mean.at(k));
    for (std::size_t k = 0; k < kSpectrumBins; ++k) {
        const double beside =
            mean.at(k == 0 ? 1 : k - 1) + mean.at(std::min(k + 1, kSpectrumBins - 1));
        levels.at(k) = levelOf((2.0 * mean.at(k) + beside) / 4.0, sound);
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
