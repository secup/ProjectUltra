#include "sync/sweep_leakage.hpp"

#include <algorithm>
#include <cmath>

#include "base/units.hpp"
#include "sync/sweep_tracker.hpp"

namespace ultra::sync {

namespace {

// The excess t at which a block of band noise, chi-square with `dof` degrees of freedom over its
// mean, passes 1 + t with probability exp(-log_odds) at most: the Chernoff bound
// exp(-(dof / 2) (t - ln(1 + t))), solved for t.
double noiseExcess(double dof, double log_odds) {
    const auto exponent = [dof](double t) { return dof / 2.0 * (t - std::log1p(t)); };
    double low = 0.0;
    double high = 1.0;
    while (exponent(high) < log_odds)
        high *= 2.0;
    for (int step = 0; step < 64; ++step) {
        const double middle = (low + high) / 2.0;
        (exponent(middle) < log_odds ? low : high) = middle;
    }
    return high;
}

}  // namespace

SweepLeakage::SweepLeakage(const ChirpGeometry& geometry, const ChirpCorrelator& correlator,
                           SampleTime max_spread)
    : sweep_(sweepSamples(geometry)),
      shift_(static_cast<SampleTime>(
                 std::ceil(kMaxChirpCfoHz * kSampleRateHz / geometry.sweepRateHzPerS())) +
             max_spread),
      noise_(-std::log(kFalsePathProbability)),
      rounding_(correlator.roundingShare()) {
    // The coherent length: up times conjugated down turns at pi (s / L_c)^2.
    const double coherent = kSampleRateHz / std::sqrt(2.0 * geometry.sweepRateHzPerS());
    blocks_ = std::max(1, static_cast<int>(static_cast<double>(sweep_) / coherent));
    block_ = sweep_ / blocks_;
    response_ = correlator.timeBandwidth() * kCornuChord * coherent / correlator.templateEnergy();
    const double dof =
        2.0 * correlator.noiseBandwidthHz() * static_cast<double>(block_) / kSampleRateHz;
    significance_ = 1.0 + noiseExcess(dof, noise_);
    // From the oldest sample a check can read to the newest band output: the check comes when the
    // later sweep closes, three spreads after it at most; it reads both windows, the source's
    // moved by its shift, and a block past them.
    ring_.assign(static_cast<std::size_t>(correlator.bandLead() + 3 * max_spread + sweep_ +
                                          2 * shift_ + 2 * block_),
                 0.0);
}

void SweepLeakage::add(SampleTime position, double energy) {
    newest_ = position;
    if (position >= 0) ring_[static_cast<std::size_t>(position) % ring_.size()] = energy;
}

// Blocks tile the weaker window exactly, the last taking the remainder, and run on at the block
// length either side of it.
SampleTime SweepLeakage::boundary(SampleTime origin, int block) const {
    if (block < blocks_) return origin + block * block_;
    return origin + sweep_ + (block - blocks_) * block_;
}

// Each block's band energy; false if a sample is not here yet or no longer is.
bool SweepLeakage::energies(const Grid& grid, std::vector<double>& blocks) const {
    const auto size = static_cast<SampleTime>(ring_.size());
    if (boundary(grid.origin, grid.last) - 1 > newest_ ||
        (boundary(grid.origin, grid.first) >= 0 &&
         newest_ - boundary(grid.origin, grid.first) >= size))
        return false;
    blocks.assign(static_cast<std::size_t>(grid.last - grid.first), 0.0);
    for (int block = grid.first; block < grid.last; ++block) {
        double& sum = blocks[static_cast<std::size_t>(block - grid.first)];
        const SampleTime end = boundary(grid.origin, block + 1);
        for (SampleTime n = std::max<SampleTime>(boundary(grid.origin, block), 0); n < end; ++n)
            sum += ring_[static_cast<std::size_t>(n % size)];
    }
    return true;
}

// The weaker window's typical block: its median, which content a few blocks long leaves at the
// noise.
double SweepLeakage::background(const std::vector<double>& window) const {
    std::vector<double> sorted = window;
    const auto middle = sorted.begin() + static_cast<std::ptrdiff_t>(sorted.size() / 2);
    std::ranges::nth_element(sorted, middle);
    return *middle;
}

// The source's content in the weaker window: runs of blocks above what noise reaches, inside
// where its content can be (its window moved by up to its shift either way), that touch its own
// window. A genuine partner's sweep is a separate run: the chirp's gap lies between them.
SweepLeakage::Footprint SweepLeakage::footprint(const Grid& grid, SampleTime source,
                                                const std::vector<double>& blocks,
                                                double background) const {
    std::vector<bool> mine(blocks.size(), false);
    for (int block = grid.first; block < grid.last;) {
        int end = block;
        bool touches = false;
        const auto loud = [&](int b) {
            return blocks[static_cast<std::size_t>(b - grid.first)] > significance_ * background &&
                   boundary(grid.origin, b + 1) > source - shift_ &&
                   boundary(grid.origin, b) < source + sweep_ + shift_;
        };
        for (; end < grid.last && loud(end); ++end)
            touches = touches || (boundary(grid.origin, end + 1) > source &&
                                  boundary(grid.origin, end) < source + sweep_);
        for (int b = block; b < end; ++b)
            mine[static_cast<std::size_t>(b - grid.first)] = touches;
        block = std::max(end, block + 1);
    }
    Footprint found;
    double previous = 0.0;
    for (int block = 0; block < blocks_; ++block) {
        const auto at = static_cast<std::size_t>(block - grid.first);
        const double excess = mine[at] ? std::max(blocks[at] - background, 0.0) : 0.0;
        found.total += excess;
        found.pair = std::max(found.pair, previous + excess);
        previous = excess;
    }
    return found;
}

bool SweepLeakage::explains(SampleTime source, SampleTime weaker, double strength) const {
    const Grid grid{
        .origin = weaker,
        .first = -static_cast<int>(
            (std::max<SampleTime>(weaker - (source - shift_), 0) + block_ - 1) / block_),
        .last = blocks_ +
                static_cast<int>((std::max<SampleTime>(source + shift_ - weaker, 0) + block_ - 1) /
                                 block_)};
    std::vector<double> blocks;
    if (!energies(grid, blocks)) return false;
    const std::vector<double> window(blocks.begin() - grid.first,
                                     blocks.begin() - grid.first + blocks_);
    double energy = 0.0;
    for (const double value : window)
        energy += value;
    if (energy <= 0.0) return false;
    // Digital silence holds the arithmetic's error of the loudest block near it, not 0.
    const double floor = rounding_ * *std::ranges::max_element(blocks);
    const Footprint content = footprint(grid, source, blocks, std::max(background(window), floor));
    const double coherent = std::sqrt(response_ * content.pair / energy);
    const double noise = std::sqrt(noise_ * std::max(1.0 - content.total / energy, 0.0));
    return strength <= (coherent + noise) * (coherent + noise);
}

}  // namespace ultra::sync
