#pragma once

// A rise of the whole band's level (docs/design/rx.md, Is the frequency in use): what shows a flat
// signal of no known structure, when it starts.

#include <array>
#include <cstddef>
#include <vector>

namespace ultra::rx {

class LevelSense {
   public:
    // `frames`: the spectra in a block; `bins`: the band's, whose count sets how steady noise
    // reads. Wrong on steady noise with probability `chance` a decision.
    LevelSense(std::size_t frames, std::size_t bins, double chance);

    void add(float power);  // one spectrum's band power
    // Ends the block. `quiet`: nothing else hears a signal, so the block may be the noise's.
    void close(bool quiet);
    // The listening stopped (this station keyed): what the noise was is kept.
    void pause();

    // The level of the last two blocks over the noise's highest of late and over the level a third
    // of a second before, over the threshold: above 1 is a rise that no noise makes, nor an AGC
    // creeping back.
    double strength() const { return strength_; }
    // The level just fell from the first one heard: a signal was there all along, and ended.
    bool fell() const { return fell_; }

   private:
    // Noise is remembered as the medians of 1.4 s, the last eight: 11 s, past the recovery of a
    // receiver's slowest AGC.
    static constexpr std::size_t kBlocksAStep = 8;
    static constexpr std::size_t kSteps = 8;
    // The level is of two blocks; two blocks on, it shares none with this one.
    static constexpr std::size_t kBlocksBefore = 2;

    void learn(float level);
    void forget();
    float noise() const;

    double limit_;
    std::size_t hold_blocks_;
    std::vector<float> powers_;   // the last two blocks' spectra, a ring
    std::vector<float> ordered_;  // scratch
    std::size_t count_ = 0;       // spectra since the pause
    std::array<float, kBlocksAStep> levels_{};
    std::size_t levels_held_ = 0;
    std::array<float, kSteps> steps_{};
    std::size_t steps_learned_ = 0;
    std::array<float, kBlocksBefore> before_{};  // the last levels, a ring; 0 is none
    std::size_t closed_ = 0;
    std::size_t raised_blocks_ = 0;
    double strength_ = 0.0;
    bool fell_ = false;
};

}  // namespace ultra::rx
