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

double coherentSamples(const ChirpGeometry& geometry) {
    return kSampleRateHz / std::sqrt(2.0 * geometry.sweepRateHzPerS());
}

SweepLeakage::SweepLeakage(const ChirpGeometry& geometry, const ChirpCorrelator& correlator,
                           SampleTime max_spread)
    : sweep_(sweepSamples(geometry)),
      shift_(static_cast<SampleTime>(
                 std::ceil(kMaxChirpCfoHz * kSampleRateHz / geometry.sweepRateHzPerS())) +
             max_spread),
      noise_(-std::log(kFalsePathProbability)),
      bandwidth_hz_(correlator.noiseBandwidthHz()),
      rounding_(correlator.roundingShare()) {
    blocks_ =
        std::max(1, static_cast<int>(static_cast<double>(sweep_) / coherentSamples(geometry)));
    block_ = sweep_ / blocks_;
    response_ = correlator.timeBandwidth() * kCornuChord * coherentSamples(geometry) /
                correlator.templateEnergy();
    significance_ = significance(block_);
    // Where the crossing can be: each sweep is timed on its earliest path, up to two spreads
    // before its strongest, and the crossing moves by half of the two.
    timing_ = 2 * max_spread;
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
    const SampleTime oldest = std::max<SampleTime>(boundary(grid.origin, grid.first), 0);
    if (boundary(grid.origin, grid.last) - 1 > newest_ ||
        newest_ - oldest >= static_cast<SampleTime>(ring_.size()))
        return false;
    blocks.resize(static_cast<std::size_t>(grid.last - grid.first));
    for (int block = grid.first; block < grid.last; ++block)
        blocks[static_cast<std::size_t>(block - grid.first)] =
            bandEnergy(boundary(grid.origin, block), boundary(grid.origin, block + 1));
    return true;
}

// The band energy of samples [from, to): before the stream's first sample, silence.
double SweepLeakage::bandEnergy(SampleTime from, SampleTime to) const {
    const auto size = static_cast<SampleTime>(ring_.size());
    double energy = 0.0;
    for (SampleTime n = std::max<SampleTime>(from, 0); n < to; ++n)
        energy += ring_[static_cast<std::size_t>(n % size)];
    return energy;
}

// How far over its mean band noise summed over `length` samples gets with kFalsePathProbability:
// a chi-square of 2 B L / fs degrees of freedom.
double SweepLeakage::significance(SampleTime length) const {
    const double dof = 2.0 * bandwidth_hz_ * static_cast<double>(length) / kSampleRateHz;
    return 1.0 + noiseExcess(dof, noise_);
}

// Whether the weaker window holds content at the crossing: more band energy there than the noise
// reaches. The source's frequency meets the weaker template's at (source + weaker + N) / 2
// whatever the CFO (a CFO moves each peak as far as it moves the frequency), and a cross-response
// peaks where that instant falls inside the source's content; a genuine pair's falls in the middle
// of its gap, half the gap from either sweep. Looked for wherever the two timings put it.
bool SweepLeakage::contentAtCrossing(SampleTime source, SampleTime weaker,
                                     double background) const {
    const SampleTime crossing = (source + weaker + sweep_) / 2;
    const SampleTime from = std::max(crossing - timing_, weaker);
    const SampleTime to = std::min(crossing + timing_, weaker + sweep_);
    if (to <= from) return false;
    return bandEnergy(from, to) > significance(to - from) * background *
                                      static_cast<double>(to - from) / static_cast<double>(block_);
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
// window. Past gap k / fs of CFO (50 Hz at 500 Hz) that window reaches across the chirp's gap
// into a genuine partner, whose run touches it too: contentAtCrossing has refused such a pair.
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

// The most S * TB content with this footprint gives a window of `energy`, noise added.
double SweepLeakage::mostGiven(const Footprint& content, double energy) const {
    const double coherent = std::sqrt(response_ * content.pair / energy);
    const double noise = std::sqrt(noise_ * std::max(1.0 - content.total / energy, 0.0));
    return (coherent + noise) * (coherent + noise);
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
    const double noise_block = std::max(background(window), floor);
    if (!contentAtCrossing(source, weaker, noise_block)) return false;
    const Footprint content = footprint(grid, source, blocks, noise_block);
    return strength <= mostGiven(content, energy);
}

bool SweepLeakage::mayBeOfLater(SampleTime earliest, SampleTime weaker, double strength) const {
    std::vector<double> window;
    if (!energies({.origin = weaker, .first = 0, .last = blocks_}, window)) return false;
    double energy = 0.0;
    for (const double value : window)
        energy += value;
    if (energy <= 0.0) return false;
    const double floor = rounding_ * *std::ranges::max_element(window);
    const double noise_block = std::max(background(window), floor);
    double pair = 0.0;
    double previous = 0.0;
    for (int block = 0; block < blocks_; ++block) {
        const double value = window[static_cast<std::size_t>(block)];
        const bool later = boundary(weaker, block + 1) > earliest - shift_;
        const double excess =
            later && value > significance_ * noise_block ? value - noise_block : 0.0;
        pair = std::max(pair, previous + excess);
        previous = excess;
    }
    // Which of these blocks are the source's is not known: the most that any of them give, its two
    // loudest neighbours at most a share p and nothing else of it here (p = R / (R + z^2) is the
    // maximum of sqrt(R p) + sqrt(z^2 (1 - p))).
    const double share = std::min(pair / energy, response_ / (response_ + noise_));
    return strength <= mostGiven({.pair = share, .total = share}, 1.0);
}

}  // namespace ultra::sync
