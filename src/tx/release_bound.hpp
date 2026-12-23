#pragma once

#include <cstddef>
#include <span>

#include "phy/ofdm.hpp"

// The streamed burst's release invariant (docs/design/tx.md, What a local read can certify and
// Release invariant). A core's peak is read on a local transform; the audio outside that read moves
// the full burst's peak at it by at most B times C. B is the sum of the ranges of the burst's
// ordinary and alternating prefix sums (in units of the PEP, both ranges including zero), C a
// factor of the transform lengths and distances alone. A released core certifies its full peak
// within the PEP only while B stays within every checked core's allowance; B never falls, so a
// sample that would push it past the allowance is never released.

namespace ultra::tx {

// The certified read: each core of kCertifiedCore samples read with kCertifiedGuard of the burst
// (zeros past its ends) either side, in double (tx.md, Release invariant).
inline constexpr std::size_t kCertifiedCore = 16'384;
inline constexpr std::size_t kCertifiedGuard = 16'384;

// C for the radio's envelope (the infinite kernel): how far audio outside a core's local read, of
// transform length `local_length` over the core and `guard` samples either side, moves the true
// analytic signal at the core, per unit of B (tx.md: the local kernel's difference from the
// infinite one and the omitted tails past the guard).
double localReadFactor(std::size_t local_length, std::size_t core, std::size_t guard);

// The further term for comparing with a finite transform of `full_length` over `burst_samples`
// (a production whole-burst read) instead of the true envelope: its kernel's difference from the
// infinite one, the wrap mid-padding.
double finiteTransformFactor(std::size_t full_length, std::size_t burst_samples);

// The burst's B the reserve is designed for, per geometry: the B of a tone at the PEP at each edge
// of the held band (ofdmBand), the low edge's ordinary range plus the high edge's alternating
// range: about 131 wideband, 13.3 at 500 Hz. A design, not a bound (tx.md, The reserve): a burst
// whose own B exceeds it stops streaming (ReleaseBound refuses), so it sets how often a stream
// stops, never whether the PEP holds.
double spreadDesign(const phy::OfdmGeometry& geometry);

// The room a stop needs over the level the joins are limited to: its fade moves the envelope by up
// to 1.2e-4 of the PEP where the audio is already at the limiter's top (tx.md, The reserve). A
// design, as spreadDesign is: a stop past it ends a burst, never the PEP.
inline constexpr double kStopRise = 2e-4;

// The level reserve the certified read needs: spreadDesign times the certified read's C, and
// kStopRise, since a core is released only with a stop that certifies after it. The
// burst's limit level is the PEP times (1 - this), so a core its own read takes to within
// kLimitTolerance of that certifies within kLimitTolerance of the PEP.
double releaseReserve(const phy::OfdmGeometry& geometry);

// The level a burst is limited to: `peak` (the PEP) less the reserve, so each core its own read
// takes within kLimitTolerance of it certifies within kLimitTolerance of the PEP.
double limitLevel(const phy::OfdmGeometry& geometry, double peak);

// C of the certified read (localReadFactor at its transform length, core and guard).
double certifiedFactor();

// One core's certified read: audio[start, start + length) (length at most kCertifiedCore) read in
// double on itself and kCertifiedGuard either side, zeros past the audio's ends. Its envelope's
// peak over `level`, and the bound on the read's own rounding (transformErrorBound).
struct CoreRead {
    double peak;
    double error;
};
CoreRead readCore(std::span<const float> audio, std::size_t start, std::size_t length,
                  double level);

// The certified read of a whole burst, offline (the stream's reference): every core read in double
// and noted, then the burst's samples appended. Whether every core certifies its envelope within
// 1 + kLimitTolerance of `level`, the largest core peak and B.
struct Certificate {
    bool certified;
    double worst_core_peak;  // over the level
    double spread;           // B
};
Certificate certifyBurst(std::span<const float> audio, double level);

// The bound on the analytic transform's own rounding at one sample, in units of the PEP, for a
// transform of `length` (a power of two) over audio of `energy` (sum of squares in PEP units) in
// arithmetic of unit roundoff `unit_roundoff` (2^-24 single, 2^-53 double): two FFTs at the
// standard radix-2 bound (Higham, Accuracy and Stability of Numerical Algorithms, Thm 24.2), the
// 2-norm bounding any one sample.
double transformErrorBound(std::size_t length, double energy, double unit_roundoff);

class ReleaseBound {
   public:
    // `level`: the PEP the burst is limited to, the unit of every sum.
    explicit ReleaseBound(double level);

    // Whether appending `samples` (in order, after every sample appended so far) keeps B within
    // the allowance. Changes nothing.
    bool admits(std::span<const float> samples) const;
    // Appends `samples` if admitted; refused, the bound is as before and nothing is appended.
    bool append(std::span<const float> samples);

    // A checked core: its local peak over the level, the factor C of its read and the bound on its
    // read's rounding. The allowance falls to (1 + kLimitTolerance - peak - error) / C if lower; a
    // core whose own read leaves no room (peak + error past the tolerance) makes it negative, so
    // nothing more is admitted.
    void noteCore(double peak_over_level, double factor, double numerical_error);

    double spread() const;  // B
    double allowance() const;
    std::size_t appended() const { return count_; }

   private:
    struct Sums {
        double ordinary;
        double alternating;
        double ordinary_min;
        double ordinary_max;
        double alternating_min;
        double alternating_max;
    };
    Sums advanced(std::span<const float> samples) const;
    static double spreadOf(const Sums& sums);

    double level_;
    Sums sums_{};
    std::size_t count_ = 0;
    double allowance_;
};

}  // namespace ultra::tx
