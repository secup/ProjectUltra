#pragma once

// The channel sensor's front end (docs/design/rx.md, Is the frequency in use): the received audio
// as short spectra, and the band we would send in as complex baseband rebuilt from the same
// spectra.

#include <array>
#include <cstddef>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/units.hpp"
#include "dsp/fft.hpp"

namespace ultra::rx {

// A spectrum spans 43 ms under a Hann window, one every 21 ms: about a CW dit at 28 words a
// minute, its bins finer than voice's lowest pitch.
inline constexpr std::size_t kSenseFftSamples = 2048;
inline constexpr std::size_t kSenseHopSamples = kSenseFftSamples / 2;
inline constexpr double kSenseBinHz = kSampleRateHz / static_cast<double>(kSenseFftSamples);
// The bins kept, 94-2906 Hz: what a voice receiver passes at most, and the wide band's carriers.
inline constexpr std::size_t kSenseFirstBin = 4;
inline constexpr std::size_t kSenseBins = 121;

// Baseband about the channel's centre at an eighth of the card's rate: 6000 Hz holds the 2812 Hz
// kept and the lines of its square (channel_sense.cpp).
inline constexpr std::size_t kSenseDecimation = 8;
inline constexpr std::size_t kSenseBasebandFft = kSenseFftSamples / kSenseDecimation;
inline constexpr std::size_t kSenseBasebandHop = kSenseHopSamples / kSenseDecimation;
inline constexpr double kSenseBasebandHz = kSampleRateHz / static_cast<double>(kSenseDecimation);

// A range of the kept bins, [first, end).
struct SenseBins {
    std::size_t first;
    std::size_t end;
    constexpr std::size_t count() const { return end - first; }
};

constexpr double senseBinHz(std::size_t kept_bin) {
    return static_cast<double>(kSenseFirstBin + kept_bin) * kSenseBinHz;
}

// The channel's centre falls on a bin, so the baseband needs no mixer.
inline constexpr std::size_t kCentreBin = 64;
static_assert(static_cast<double>(kCentreBin) * kSenseBinHz == kChannelCentreHz);

// Where a kept bin is in the baseband's transform.
constexpr std::size_t basebandBin(std::size_t kept_bin) {
    return (kSenseFirstBin + kept_bin + kSenseBasebandFft - kCentreBin) % kSenseBasebandFft;
}

// The kept bins of the band we would send in: all of them wideband; at 500 Hz the 1250-1750 Hz a
// 500 Hz IF filter passes.
SenseBins sentBins(Band band);

std::vector<float> hannWindow(std::size_t samples);

class SenseSpectrum {
   public:
    explicit SenseSpectrum(Band band);

    // One hop of audio, kSenseHopSamples; true when a spectrum is ready (from the second hop after
    // a reset).
    bool push(std::span<const float> hop);
    void reset() { primed_ = false; }
    // Whether the baseband goes without a kept bin: the receiver's own line in it.
    void leaveOut(std::size_t bin, bool out) { left_out_[bin] = out; }

    // The last spectrum's power in each kept bin.
    std::span<const float, kSenseBins> power() const { return power_; }
    // The baseband samples the last spectrum completed, each over its own magnitude: a crash or a
    // gain step weighs no more than any other sample. Zero where the audio was.
    std::span<const dsp::Complex, kSenseBasebandHop> phases() const { return phases_; }

   private:
    void rebuild();

    SenseBins sent_;
    dsp::Fft fft_;
    dsp::Fft baseband_fft_;
    bool primed_ = false;
    std::vector<float> window_;
    std::vector<float> last_;  // the previous hop
    std::vector<dsp::Complex> work_;
    std::vector<dsp::Complex> baseband_;
    std::array<dsp::Complex, kSenseBasebandHop> tail_{};
    std::array<dsp::Complex, kSenseBasebandHop> phases_{};
    std::array<float, kSenseBins> power_{};
    std::array<bool, kSenseBins> left_out_{};
};

}  // namespace ultra::rx
