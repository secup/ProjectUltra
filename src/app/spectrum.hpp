#pragma once

// The audio heard and sent as a waterfall's lines: a picture for the operator, that nothing decides
// on (docs/design/app.md, The waterfall).

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

#include "app/heard_audio.hpp"
#include "app/speckle.hpp"
#include "app/spectrum_grid.hpp"
#include "base/band.hpp"
#include "dsp/fft.hpp"

namespace ultra::app {

// In dB: over the noise floor where received, against a carrier at the transmission's peak where
// sent.
using SpectrumLevels = std::array<float, kSpectrumBins>;

struct SpectrumLine {
    SpectrumLevels levels{};
    Sound sound = Sound::NotHeard;  // and then it has no levels
};

// The audio a band's OFDM carriers fill.
struct AudioSpan {
    double low_hz;
    double high_hz;
};
AudioSpan carriedSpan(Band band);

class Spectrum {
   public:
    static constexpr std::size_t kKept = 1024;  // lines: 51 s

    explicit Spectrum(Band band);

    // The band the station listens on. Its noise is the floor every level is over.
    void listenOn(Band band);
    // The transmission's peak as a fraction of full scale, which sent levels are against.
    void sendAt(double peak);
    void take(const HeardBlock& block);

    // Lines made so far, each 0.15 s after its audio: it is calmed by those around it
    // (speckle.hpp). The last kKept of them can be read, line `n` for n < count().
    std::uint64_t count() const { return count_; }
    const SpectrumLine& line(std::uint64_t n) const { return lines_.at(n % kKept); }
    // Whose sound the newest line is; Received before any.
    Sound newest() const { return count_ == 0 ? Sound::Received : line(count_ - 1).sound; }
    // How much of the next line's audio is in, 0 to 1: what lets a picture move between lines.
    double nextLine() const;
    // The last moments' levels, averaged: of what the station sends while it does, or else of what
    // it receives.
    const SpectrumLevels& average() const {
        return (newest() == Sound::Sent ? sent_ : received_).levels;
    }

   private:
    // A line against its reference, before it is calmed.
    struct Raw {
        SpectrumPowers power{};
        Sound sound = Sound::NotHeard;
    };
    struct Average {
        SpectrumPowers mean{};
        SpectrumLevels levels{};
    };

    void forgetInput();
    Sound windowSound() const;
    void transform();
    void makeRaw();
    void makeLine();
    void average(Sound sound, const SpectrumPowers& power, double step);
    void trackFloor(const SpectrumPowers& power);

    dsp::Fft fft_{kSpectrumFft};
    std::vector<float> window_;
    SpeckleFilter speckle_;
    std::vector<float> pending_;  // the next transform's samples, and those after it
    std::vector<Sound> sounds_;   // whose each of them is
    std::vector<dsp::Complex> work_;
    std::deque<SpectrumPowers> recent_;  // the transforms a line averages, all of one sound
    Sound recent_sound_ = Sound::NotHeard;
    std::size_t hops_ = 0;  // transforms since the last line
    Band band_;
    std::deque<double> medians_;  // each line's median power in the band, in dB
    double floor_db_ = 0.0;
    double sent_reference_ = 0.0;  // the power of a carrier at the transmission's peak
    Average received_;
    Average sent_;
    std::deque<Raw> raw_;  // the lines around the next
    std::vector<SpectrumLine> lines_;
    std::uint64_t count_ = 0;
};

}  // namespace ultra::app
