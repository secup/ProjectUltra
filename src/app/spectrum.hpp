#pragma once

// The heard audio as a waterfall's lines: a picture for the operator, that nothing decides on
// (docs/design/app.md, The waterfall).

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

#include "app/heard_audio.hpp"
#include "base/band.hpp"
#include "base/units.hpp"
#include "dsp/fft.hpp"

namespace ultra::app {

// Each transform sees 85 ms of audio, padded to twice that: the bins are closer together than the
// window resolves, so the levels between them follow a straight line.
inline constexpr std::size_t kSpectrumWindow = 4096;
inline constexpr std::size_t kSpectrumFft = 2 * kSpectrumWindow;
inline constexpr double kSpectrumBinHz = kSampleRateHz / static_cast<double>(kSpectrumFft);
inline constexpr double kSpectrumTopHz = 3000.0;
inline constexpr auto kSpectrumBins = static_cast<std::size_t>(kSpectrumTopHz / kSpectrumBinHz) + 1;
// Twenty lines a second, of three transforms each.
inline constexpr std::size_t kSpectrumHop = 800;
inline constexpr std::size_t kSpectrumHopsPerLine = 3;
inline constexpr std::size_t kSpectrumLineSamples = kSpectrumHop * kSpectrumHopsPerLine;
inline constexpr double kSpectrumLinesPerSecond =
    kSampleRateHz / static_cast<double>(kSpectrumLineSamples);

// Bin k is centred on k * kSpectrumBinHz. In dB over the noise floor.
using SpectrumLevels = std::array<float, kSpectrumBins>;

struct SpectrumLine {
    SpectrumLevels levels{};
    bool deaf = false;  // the station's own transmission reaches into it: it has no levels
};

// The audio a band's OFDM carriers fill.
struct AudioSpan {
    double low_hz;
    double high_hz;
};
AudioSpan carriedSpan(Band band);

class Spectrum {
   public:
    static constexpr std::size_t kKept = 512;  // lines: 25 s

    explicit Spectrum(Band band);

    // The band the station listens on. Its noise is the floor every level is over.
    void listenOn(Band band);
    void take(const HeardBlock& block);

    // Lines made so far. The last kKept of them can be read, line `n` for n < count().
    std::uint64_t count() const { return count_; }
    const SpectrumLine& line(std::uint64_t n) const { return lines_.at(n % kKept); }
    // How much of the next line's audio is in, 0 to 1: what lets a picture move between lines.
    double nextLine() const;
    // The last moments' levels, averaged.
    const SpectrumLevels& average() const { return average_; }

   private:
    using Powers = std::array<double, kSpectrumBins>;

    void transform();
    void makeLine();
    void trackFloor(const Powers& power);

    dsp::Fft fft_{kSpectrumFft};
    std::vector<float> window_;
    std::vector<float> pending_;  // the next transform's samples, and those after it
    std::size_t deaf_until_ = 0;  // how far into pending_ this station's transmission reaches
    std::vector<dsp::Complex> work_;
    std::deque<Powers> recent_;  // the transforms a line averages
    std::size_t hops_ = 0;       // transforms since the last line
    Band band_;
    std::deque<double> medians_;  // each line's median power in the band, in dB
    double floor_db_ = 0.0;
    Powers mean_{};  // over the floor
    SpectrumLevels average_{};
    std::vector<SpectrumLine> lines_;
    std::uint64_t count_ = 0;
};

}  // namespace ultra::app
