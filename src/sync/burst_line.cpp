#include "sync/burst_line.hpp"

#include <cmath>

namespace ultra::sync {

BurstLine::BurstLine(double place_sigma) : var_offset_(place_sigma * place_sigma) {}

// The posterior of a Gaussian line after one more reading of it.
void BurstLine::add(double nominal, double offset) {
    const double with_offset = var_offset_ + cov_ * nominal;
    const double with_slope = cov_ + var_slope_ * nominal;
    const double variance = with_offset + with_slope * nominal + kArrivalSigma * kArrivalSigma;
    const double off = offset - at(nominal);
    if (std::abs(off) > kGateSigmas * std::sqrt(variance)) return;
    offset_ += with_offset / variance * off;
    slope_ += with_slope / variance * off;
    var_offset_ -= with_offset * with_offset / variance;
    cov_ -= with_offset * with_slope / variance;
    var_slope_ -= with_slope * with_slope / variance;
}

}  // namespace ultra::sync
