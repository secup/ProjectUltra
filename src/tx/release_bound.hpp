#pragma once

#include <cstddef>
#include <span>

// The streamed burst's release invariant (docs/design/tx.md, What a local read can certify and
// Release invariant). A core's peak is read on a local transform; the audio outside that read moves
// the full burst's peak at it by at most B times C. B is the sum of the ranges of the burst's
// ordinary and alternating prefix sums (in units of the PEP, both ranges including zero), C a
// factor of the transform lengths and distances alone. A released core certifies its full peak
// within the PEP only while B stays within every checked core's allowance; B never falls, so a
// sample that would push it past the allowance is never released.

namespace ultra::tx {

// The transform geometry a core was read on: the full burst's transform (length `full_length`,
// over a burst of `burst_samples`) and the core's own (length `local_length`, the core of
// `core_samples` with `guard_samples` of real audio, or zeros past the burst, either side).
struct ReadGeometry {
    std::size_t full_length;
    std::size_t burst_samples;
    std::size_t local_length;
    std::size_t core_samples;
    std::size_t guard_samples;
};

// C: the bound on how far audio outside a core's local read moves its full-transform peak, per
// unit of B (tx.md: the full and local kernels' differences from the infinite kernel and the
// omitted tails past the guard).
double distantAudioFactor(const ReadGeometry& geometry);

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
