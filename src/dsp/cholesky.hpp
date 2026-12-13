#pragma once

// A symmetric positive-definite solve: Cholesky, then forward and back substitution. The channel
// estimate's Wiener weights solve one per cell (phy, Channel estimate).

#include <span>

namespace ultra::dsp {

// Solves a x = b in place (b becomes x) for symmetric positive-definite a, n x n, row-major, which
// is overwritten by its factor (the lower triangle; the upper is left as it was). A pivot that
// rounding takes to 0 or below is taken as 1e-300, never a NaN: the caller's diagonal holds a
// noise variance, which keeps a well-posed system positive. An a that is not b.size()^2 leaves
// both as they were.
void solveSpd(std::span<double> a, std::span<double> b);

}  // namespace ultra::dsp
