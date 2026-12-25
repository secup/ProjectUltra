#include "rx/sense_sweep.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "phy/spread.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {
namespace {

constexpr double kChipBinHz = kSenseBasebandHz / 1024.0;
// The square doubles the dial offset between the two radios.
constexpr auto kChipReach = static_cast<std::size_t>(2.0 * sync::kMaxChirpCfoHz / kChipBinHz) + 1;
constexpr std::size_t kSideReach = kLineGuardBins + kLineSideBins;
constexpr std::size_t kStripBins = 2 * (kChipReach + kSideReach) + 1;

double chirpBinsAFrame(Band band) {
    const double hop_s = static_cast<double>(kSenseBasebandHop) / kSenseBasebandHz;
    return sync::chirpOf(band).sweepRateHzPerS() * hop_s / kSenseBinHz;
}

std::size_t shiftOf(double bins_a_frame, std::size_t frame) {
    return static_cast<std::size_t>(std::lround(bins_a_frame * static_cast<double>(frame)));
}

// A Hann window times e^(-j pi rate t^2) about its middle: a sweep at `rate` leaves as a tone at
// the frequency it has there.
std::vector<dsp::Complex> turningWindow(double rate) {
    const auto window = hannWindow(kSenseBasebandFft);
    std::vector<dsp::Complex> turn(kSenseBasebandFft);
    for (std::size_t n = 0; n < turn.size(); ++n) {
        const double t =
            (static_cast<double>(n) - static_cast<double>(kSenseBasebandHop)) / kSenseBasebandHz;
        turn[n] = window[n] * dsp::Complex(std::polar(1.0, -std::numbers::pi * rate * t * t));
    }
    return turn;
}

// Turning a spectrum smears the band's edges by the sweep's reach in half a window, one hop, and a
// Hann bin's own.
SenseBins insideEdges(Band band) {
    const SenseBins sent = sentBins(band);
    const auto smear = static_cast<std::size_t>(std::ceil(chirpBinsAFrame(band))) + 1;
    return {sent.first + smear, sent.end - smear};
}

}  // namespace

SweepSense::SweepSense(Band band, std::size_t frames, double chance)
    : sent_(insideEdges(band)),
      bins_a_frame_(chirpBinsAFrame(band)),
      fft_(kSenseBasebandFft),
      work_(kSenseBasebandFft),
      power_(sent_.count()) {
    const std::size_t bins = sent_.count() - shiftOf(bins_a_frame_, frames - 1);
    ordered_.resize(bins);
    limit_ = lineThreshold(frames, sent_.count(), chance / (2.0 * static_cast<double>(bins)));
    const double rate = sync::chirpOf(band).sweepRateHzPerS();
    for (const double way : {rate, -rate})
        directions_.push_back(
            {.turn = turningWindow(way), .sum = SpectrumBlocks(bins, 1, 0, sent_.count())});
}

void SweepSense::add(std::span<const dsp::Complex, kSenseBasebandHop> phases) {
    // The tracks that stay in the band for the whole block.
    const std::size_t last = sent_.count() - directions_[0].sum.block().size();
    for (std::size_t way = 0; way < directions_.size(); ++way) {
        Direction& d = directions_[way];
        for (std::size_t n = 0; n < kSenseBasebandHop; ++n) {
            work_[n] = last_[n] * d.turn[n];
            work_[n + kSenseBasebandHop] = phases[n] * d.turn[n + kSenseBasebandHop];
        }
        fft_.forward(work_);
        // Kept bin k is bin k + kSenseFirstBin - 64 of the baseband.
        for (std::size_t k = 0; k < power_.size(); ++k)
            power_[k] =
                std::norm(work_[(sent_.first + k + kSenseFirstBin + kSenseBasebandFft - 64) %
                                kSenseBasebandFft]);
        const std::size_t shift = std::min(shiftOf(bins_a_frame_, frame_), last);
        d.sum.add(power_, way == 0 ? shift : last - shift);
    }
    std::ranges::copy(phases, last_.begin());
    ++frame_;
}

void SweepSense::close() {
    frame_ = 0;
    strength_ = 0.0;
    for (Direction& d : directions_) {
        d.sum.close();
        const auto block = d.sum.block();
        // Too few tracks for two sides (500 Hz): the median of them all, a steadier reference.
        std::ranges::copy(block, ordered_.begin());
        const auto middle = ordered_.begin() + static_cast<std::ptrdiff_t>(ordered_.size() / 2);
        std::ranges::nth_element(ordered_, middle);
        const bool sides = block.size() > 2 * kSideReach;
        for (std::size_t k = 0; k < block.size(); ++k)
            if (const float noise = sides ? noiseAbout(block, k).value_or(0.0F) : *middle;
                noise > 0.0F)
                strength_ = std::max<double>(strength_, block[k] / noise / limit_);
    }
}

void SweepSense::reset() {
    frame_ = 0;
    strength_ = 0.0;
    last_.fill({});
    for (Direction& d : directions_)
        d.sum.reset();
}

ChipSense::ChipSense(Band band, std::size_t blocks, std::size_t frames, double chance)
    // A square's spectrum of 1024 every half length: `frames` hops of 128 hold frames / 4 of them.
    // Both lines at once: each at the square root of the chance.
    : limit_(lineThreshold(blocks * frames / 4, kStripBins,
                           std::sqrt(chance / static_cast<double>(2 * kChipReach + 1)))),
      fft_(kFft),
      window_(hannWindow(kFft)),
      squares_(kFft),
      work_(kFft),
      strip_(kStripBins) {
    const double chip_hz = kSampleRateHz / static_cast<double>(phy::spreadOf(band).chip_samples);
    const auto half = static_cast<std::size_t>(std::lround(chip_hz / 2.0 / kChipBinHz));
    first_ = {kFft - half - kStripBins / 2, half + kFft - kStripBins / 2};
    for (std::size_t line = 0; line < first_.size(); ++line)
        lines_.emplace_back(kStripBins, blocks, 0, kStripBins);
}

void ChipSense::add(std::span<const dsp::Complex, kSenseBasebandHop> phases) {
    std::ranges::copy(std::span(squares_).subspan(kSenseBasebandHop), squares_.begin());
    std::ranges::transform(phases, squares_.end() - kSenseBasebandHop,
                           [](dsp::Complex z) { return z * z; });
    filled_ += kSenseBasebandHop;
    if (filled_ < kFft || filled_ % (kFft / 2) != 0) return;
    for (std::size_t n = 0; n < kFft; ++n)
        work_[n] = squares_[n] * window_[n];
    fft_.forward(work_);
    for (std::size_t line = 0; line < lines_.size(); ++line) {
        for (std::size_t k = 0; k < kStripBins; ++k)
            strip_[k] = std::norm(work_[(first_[line] + k) % kFft]);
        lines_[line].add(strip_);
    }
}

void ChipSense::close() {
    for (SpectrumBlocks& line : lines_)
        line.close();
    strength_ = 0.0;
    if (!full()) return;
    for (std::size_t k = kSideReach; k + kSideReach < kStripBins; ++k) {
        double weaker = 1e9;
        for (const SpectrumBlocks& line : lines_) {
            const auto noise = noiseAbout(line.window(), k).value_or(0.0F);
            weaker = std::min<double>(weaker, noise > 0.0F ? line.window()[k] / noise : 0.0);
        }
        strength_ = std::max(strength_, weaker / limit_);
    }
}

void ChipSense::reset() {
    filled_ = 0;
    strength_ = 0.0;
    for (SpectrumBlocks& line : lines_)
        line.reset();
}

}  // namespace ultra::rx
