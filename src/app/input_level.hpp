#pragma once

// How strong the card's audio is against its full scale: what an operator sets the radio's output
// by. What came in while the station transmitted does not count; what it sent has a peak of its
// own.

#include <optional>

#include "app/heard_audio.hpp"
#include "base/sample_time.hpp"

namespace ultra::app {

class InputLevel {
   public:
    void take(const HeardBlock& block);

    // The peak in dB of full scale, falling 20 dB a second behind a louder one; none before any
    // sound.
    std::optional<double> peakDb() const;
    // The same of what the station sends.
    std::optional<double> sentPeakDb() const;
    // The card reached full scale within the last two seconds.
    bool clipping() const { return clipping_left_ > 0; }
    // A second and more of exact zeros: no cable, radio or converter sounds like that.
    bool silent() const { return zeros_ >= samplesFromMs(1000); }

   private:
    double peak_ = 0.0;
    double sent_peak_ = 0.0;
    SampleTime clipping_left_ = 0;
    SampleTime zeros_ = 0;
};

}  // namespace ultra::app
