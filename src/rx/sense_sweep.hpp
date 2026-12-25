#pragma once

// This modem's two signatures a plain spectrum smears (docs/design/rx.md, Is the frequency in
// use): the chirp every transmission starts with, a line once a short spectrum turns against its
// sweep; and the spread modem, whose square is two steady lines one chip rate apart.

#include <array>
#include <cstddef>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "dsp/fft.hpp"
#include "rx/sense_lines.hpp"
#include "rx/sense_spectrum.hpp"

namespace ultra::rx {

// A sweep of the band's chirp, up or down, seen in one block.
class SweepSense {
   public:
    // `frames`: the spectra in a block. Wrong on noise with probability `chance` a decision.
    SweepSense(Band band, std::size_t frames, double chance);

    void add(std::span<const dsp::Complex, kSenseBasebandHop> phases);
    void close();
    void reset();

    // The strongest line over what noise reaches with `chance`; above 1 is a chirp.
    double strength() const { return strength_; }

   private:
    struct Direction {
        std::vector<dsp::Complex> turn;  // the window, turning against the sweep
        SpectrumBlocks sum;
    };

    SenseBins sent_;
    double bins_a_frame_;  // the sweep's step from one spectrum to the next
    double limit_;
    std::size_t frame_ = 0;  // spectra in the open block
    double strength_ = 0.0;
    dsp::Fft fft_;
    std::array<dsp::Complex, kSenseBasebandHop> last_{};
    std::vector<dsp::Complex> work_;
    std::vector<float> power_;
    std::vector<float> ordered_;         // scratch for the median
    std::vector<Direction> directions_;  // up, down
};

// The spread modem's chip lines over the last blocks.
class ChipSense {
   public:
    ChipSense(Band band, std::size_t blocks, std::size_t frames, double chance);

    void add(std::span<const dsp::Complex, kSenseBasebandHop> phases);
    void close();
    void reset();

    bool full() const { return lines_[0].full(); }
    // The weaker of the strongest pair of lines, over what noise reaches with `chance`.
    double strength() const { return strength_; }

   private:
    // 0.17 s: a line 6 Hz wide, which the design channel's 1 Hz Doppler (2 Hz squared) keeps.
    static constexpr std::size_t kFft = 1024;

    std::array<std::size_t, 2> first_;  // the FFT bin each line's strip starts at
    double limit_;
    double strength_ = 0.0;
    dsp::Fft fft_;
    std::vector<float> window_;
    std::vector<dsp::Complex> squares_;  // the last kFft, the oldest first
    std::size_t filled_ = 0;
    std::vector<dsp::Complex> work_;
    std::vector<float> strip_;
    std::vector<SpectrumBlocks> lines_;  // the lower, the upper
};

}  // namespace ultra::rx
