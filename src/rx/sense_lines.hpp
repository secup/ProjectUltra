#pragma once

// Lines over noise in a spectrum averaged over time (docs/design/rx.md, Is the frequency in use):
// every bin against its own neighbours, at the same moment. No past is needed, and no gain, crash
// or fade of the whole band moves the comparison.

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace ultra::rx {

// A bin is held against the bins 3 to 10 away on each side: past a Hann line's own three bins, and
// near enough for a filter's slope to stay a slope.
inline constexpr std::size_t kLineGuardBins = 2;
inline constexpr std::size_t kLineSideBins = 8;

// The independent spectra an average of `frames` Hann spectra half a length apart is worth, each
// over the mean of its `bins` bins.
std::size_t independentSpectra(std::size_t frames, std::size_t bins);

// What a receiver's passband may do by itself across 300-2700 Hz: 6 dB, a filter's ripple and slope
// (SSB audio is specified at 6 dB).
inline constexpr double kPassbandSpread = 4.0;

// How far over its neighbours a bin of noise reads with probability `chance` in such an average.
double lineThreshold(std::size_t frames, std::size_t bins, double chance);

// The noise about a bin: the median of its neighbours on each side, the greater of the two. At a
// filter's edge one side is the stopband and the other the noise; on a slope the higher side is
// above the bin. Nothing with fewer than kLineSideBins on both sides.
std::optional<float> noiseAbout(std::span<const float> spectrum, std::size_t bin);

// Spectra summed over the last blocks, each over its own mean so that all weigh alike: a
// crash counts as one spectrum.
class SpectrumBlocks {
   public:
    // `bins` summed; the means are taken over the spectra's bins [first, end), where the
    // receiver hears.
    SpectrumBlocks(std::size_t bins, std::size_t blocks, std::size_t first, std::size_t end);

    // One spectrum over its mean, read from bin `from` on. Returns the scale given to it, 0 (and
    // adds nothing) on silence.
    float add(std::span<const float> power, std::size_t from = 0);
    // Ends the block: block() is then this one, window() the sum of the last `blocks`.
    void close();
    void reset();

    bool full() const { return closed_ >= blocks_; }
    std::span<const float> block() const { return newest_; }
    std::span<const float> window() const { return window_; }

   private:
    std::size_t blocks_;
    std::size_t first_;
    std::size_t end_;
    std::size_t closed_ = 0;
    std::vector<float> open_;    // the block being filled
    std::vector<float> newest_;  // the last closed block
    std::vector<float> ring_;    // blocks_ rows of bins
    std::vector<float> window_;  // the rows' sum
};

}  // namespace ultra::rx
