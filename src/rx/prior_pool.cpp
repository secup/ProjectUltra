#include "rx/prior_pool.hpp"

#include "base/units.hpp"

namespace ultra::rx {

namespace {

constexpr double kMemorySamples = kPriorMemoryS * kSampleRateHz;

}  // namespace

phy::PriorEvidence PriorPool::before(double at) const {
    phy::PriorEvidence pooled;
    for (const Frame& frame : frames_)
        if (frame.at < at && at - frame.at <= kMemorySamples) pooled.add(frame.evidence);
    return pooled;
}

void PriorPool::add(double at, const phy::PriorEvidence& frame) {
    while (!frames_.empty() && at - frames_.front().at > kMemorySamples)
        frames_.pop_front();
    frames_.push_back({.at = at, .evidence = frame});
}

}  // namespace ultra::rx
