#pragma once

// Voice (docs/design/rx.md, Is the frequency in use): power that comes and goes by the syllable,
// each time in other parts of the band. Summed over two seconds it is found below where any one
// line or any one syllable of it shows.

#include <array>
#include <cstddef>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "rx/sense_spectrum.hpp"

namespace ultra::rx {

// The spectrum in groups of seven bins, 164 Hz: a formant's width. Wide, the whole band is asked
// for unrest. A 500 Hz station asks whether a signal wider than its band reaches into it: three
// groups in its band, three on each side. A signal wholly on one side leaves the band and the other
// side at rest, so one side is left out, then the other, and the rest has to be restless both
// times, even without its strongest group (a CW or RTTY station). Behind a filter that does not
// pass both sides there is nothing to ask.
class VoiceSense {
   public:
    // `frames`: the spectra in a block; `blocks`: the window's, 8 or more. Wrong on noise with
    // probability `chance` a decision.
    VoiceSense(Band band, std::size_t frames, std::size_t blocks, double chance);

    void add(std::span<const float, kSenseBins> power);  // one spectrum
    void close();                                        // ends the block
    void reset() { next_ = held_ = 0; }
    double strength() const { return strength_; }

   private:
    static constexpr std::size_t kGroupBins = 7;
    static constexpr std::size_t kMostGroups = kSenseBins / kGroupBins;
    static constexpr std::size_t kSide = 3;
    static constexpr std::size_t kLeastBlocks = 8;
    using Groups = std::array<float, kMostGroups>;

    // The groups [first, first + asked_) of the window: how far their rises, block by block over
    // their own mean, pass what noise reaches.
    double unrest(std::size_t first) const;

    bool wide_;
    std::size_t first_bin_;
    std::size_t groups_;  // in the spectrum
    std::size_t asked_;   // together
    std::size_t frames_;
    std::vector<double> limits_;  // by blocks held
    std::vector<Groups> levels_;  // the window's spectra, each over its own mean, a ring
    std::size_t next_ = 0;
    std::size_t held_ = 0;
    double strength_ = 0.0;
};

}  // namespace ultra::rx
