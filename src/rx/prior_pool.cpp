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

std::shared_ptr<PriorPool> PathPools::at(const PriorPath& path) {
    if (pools_[1] && pools_[1]->path() == path) std::swap(pools_[0], pools_[1]);
    if (!pools_[0] || pools_[0]->path() != path) {
        pools_[1] = std::move(pools_[0]);
        pools_[0] = std::make_shared<PriorPool>(path);
    }
    return pools_[0];
}

const PriorPool* PathPools::find(const PriorPath& path) const {
    for (const std::shared_ptr<PriorPool>& pool : pools_)
        if (pool && pool->path() == path) return pool.get();
    return nullptr;
}

void PathPools::newCall(wire::StationHash first_caller) {
    pools_ = {};
    if (first_ && first_->path().from == first_caller) pools_[0] = std::move(first_);
    first_.reset();
}

void PathPools::clearCopies() {
    for (const std::shared_ptr<PriorPool>& pool : pools_)
        if (pool) pool->copies().clear();
}

}  // namespace ultra::rx
