#pragma once

// A frame error rate's statistics as the FER tools report them (docs/design/tools.md): its 95 %
// interval, the SNR where a measured curve crosses a rate, and an input given back exactly.

#include <cstdint>
#include <span>
#include <string>
#include <utility>

namespace ultra::sweep {

// The 95 % Wilson score interval of a proportion of k in n (n > 0).
std::pair<double, double> wilson(std::uint64_t k, std::uint64_t n);

// The shortest text that reads back as the same double: a row's inputs given back exactly.
std::string exact(double value);

// One point of a measured FER curve.
struct FerPoint {
    double snr_db;
    std::uint64_t failures;
    std::uint64_t frames;  // > 0
};

// The SNR where the curve's FER first falls through `fer` (0 < fer < 1) from the low-SNR side:
// logit(FER) interpolated linearly in SNR between the two grid points that straddle it, each
// point's FER held half a frame inside 0 and 1 (a point with no failure is not a zero FER). The
// points in any order, one per SNR. -inf when the lowest point is already under `fer`, +inf when
// no point is; NaN for no points.
double crossingDb(std::span<const FerPoint> curve, double fer);

}  // namespace ultra::sweep
