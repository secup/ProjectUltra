#pragma once

// One Watterson path gain (ITU-R F.1487): a complex Gaussian process of unit mean power with a
// Gaussian Doppler spectrum. docs/design/sim.md, Fading, gives the derivations.

#include <complex>
#include <cstddef>
#include <optional>
#include <vector>

#include "sim/random.hpp"

namespace ultra::sim {

// The process at its own low rate: complex white Gaussian noise through a Gaussian filter of
// unit energy, so its values are Gaussian and its spectrum Gaussian exactly.
class DopplerProcess {
   public:
    // spread_hz: the Doppler frequency spread 2 sigma_f; must be positive.
    DopplerProcess(double spread_hz, Random random);

    // The audio samples between consecutive values: small enough that linear interpolation
    // stays within -60 dB of the process for spectral content up to 4 sigma_f.
    std::size_t intervalSamples() const { return interval_samples_; }

    std::complex<double> next();

   private:
    Random random_;
    std::size_t interval_samples_;
    std::vector<double> filter_;
    std::vector<std::complex<double>> history_;  // a ring of the filter's input
    std::size_t head_ = 0;
};

// The process at the audio rate: linear interpolation between DopplerProcess values. A spread of
// 0 gives a constant gain, one Rayleigh draw.
class FadingTap {
   public:
    FadingTap(double spread_hz, Random random);

    std::complex<double> step();  // the gain for the next audio sample
    std::complex<double> current() const { return current_; }

   private:
    std::optional<DopplerProcess> process_;  // none for a constant gain
    std::complex<double> from_;
    std::complex<double> to_;
    std::complex<double> current_;
    std::size_t position_ = 0;
};

}  // namespace ultra::sim
