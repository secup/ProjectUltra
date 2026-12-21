#include "sync/lts_placement.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <vector>

namespace ultra::sync {

namespace {

// The first arrival lies from the design delay before the chirp's place (a lock on the last path)
// to its own; either side also by the timing error the window is built to absorb, its advance.
SampleTime earliest(const phy::OfdmGeometry& g, double predicted) {
    return static_cast<SampleTime>(std::floor(predicted)) -
           static_cast<SampleTime>(phy::kDesignDelaySamples + phy::defaultOfdmAdvance(g));
}

SampleTime latest(const phy::OfdmGeometry& g, double predicted) {
    return static_cast<SampleTime>(std::ceil(predicted)) +
           static_cast<SampleTime>(phy::defaultOfdmAdvance(g));
}

std::size_t windowStarts(const phy::OfdmGeometry& g) {
    return phy::kDesignDelaySamples + 2 * phy::defaultOfdmAdvance(g) + 1;
}

// The start of the largest statistic in [first, last], `pair` starting at stream sample `from`.
SampleTime strongestOf(std::span<const double> pair, SampleTime from, SampleTime first,
                       SampleTime last) {
    const SampleTime low = std::max(first, from);
    const SampleTime high = std::min(last, from + static_cast<SampleTime>(pair.size()) - 1);
    SampleTime best = low;
    for (SampleTime t = low; t <= high; ++t)
        if (pair[static_cast<std::size_t>(t - from)] > pair[static_cast<std::size_t>(best - from)])
            best = t;
    return best;
}

// The largest a lone path's response can be `lag` samples off its peak, relative to it: the
// contiguous carriers' cyclic response with its ripple at 1.
double sidelobeEnvelope(const phy::OfdmGeometry& g, SampleTime lag) {
    const double turn = static_cast<double>(lag) / static_cast<double>(g.fft_size);
    const double under = static_cast<double>(g.carriers) * std::sin(std::numbers::pi * turn);
    return 1.0 / (under * under);
}

}  // namespace

// The start that most exceeds what the strongest path and the noise make there, their amplitudes
// adding: the path's sidelobe, and the null law's bar for a start that is all noise, here only for
// the share of the pair's energy the strongest path leaves.
LtsPlacement::Beside LtsPlacement::largestBeside(std::span<const double> pair, SampleTime from,
                                                 SampleTime strongest, int side) const {
    const auto at = [&](SampleTime t) { return pair[static_cast<std::size_t>(t - from)]; };
    const double peak = at(strongest);
    const double noise = std::sqrt((1.0 - peak / 2.0) * search_.pathThreshold());
    Beside best{.at = strongest, .excess = 0.0};
    for (auto lag = static_cast<SampleTime>(ltsMainLobe(geometry_));
         lag <= static_cast<SampleTime>(phy::kDesignDelaySamples); ++lag) {
        const SampleTime t = strongest + side * lag;
        if (t < from || t >= from + static_cast<SampleTime>(pair.size())) break;
        const double bar = noise + std::sqrt(sidelobeEnvelope(geometry_, lag) * peak);
        const double excess = at(t) - bar * bar;
        if (excess > best.excess) best = {.at = t, .excess = excess};
    }
    return best;
}

LtsPlacement::LtsPlacement(const phy::OfdmGeometry& geometry)
    : geometry_(geometry), search_(geometry, windowStarts(geometry)) {
    assert(resolves(geometry));
}

SampleTime LtsPlacement::needFrom(double predicted) const {
    return earliest(geometry_, predicted) - static_cast<SampleTime>(phy::kDesignDelaySamples);
}

// The search decides a peak once it has seen the pair a symbol and the design delay past it (a
// ghost's place) and the peak's own lobe; the last peak lies the design delay past the last start.
SampleTime LtsPlacement::readyAt(double predicted) const {
    const std::size_t past = search_.pairSamples() + phy::symbolSamples(geometry_) +
                             2 * phy::kDesignDelaySamples + ltsMainLobe(geometry_);
    return latest(geometry_, predicted) + static_cast<SampleTime>(past);
}

std::optional<SampleTime> LtsPlacement::firstArrival(std::span<const dsp::Complex> stream,
                                                     SampleTime offset, double predicted,
                                                     double cfo_hz) const {
    const SampleTime from = std::max(needFrom(predicted), offset);
    const SampleTime to = readyAt(predicted);
    if (to > offset + static_cast<SampleTime>(stream.size())) return std::nullopt;
    const auto span = stream.subspan(static_cast<std::size_t>(from - offset),
                                     static_cast<std::size_t>(to - from));
    const std::vector<double> pair = search_.statistic(span, from, cfo_hz);
    const SampleTime low = std::max(earliest(geometry_, predicted), from);
    const auto delay = static_cast<SampleTime>(phy::kDesignDelaySamples);
    const SampleTime strongest = strongestOf(pair, from, low, latest(geometry_, predicted) + delay);
    const auto at = [&](SampleTime t) { return pair[static_cast<std::size_t>(t - from)]; };
    if (at(strongest) < search_.threshold()) return std::nullopt;
    // One path's sidelobes are the same either side of it; an earlier path is not. The strongest
    // is the first arrival unless more stands out before it than after, beyond its own lobe.
    const Beside before = largestBeside(pair, from, strongest, -1);
    const Beside after = largestBeside(pair, from, strongest, 1);
    const SampleTime arrival = before.excess > after.excess ? before.at : strongest;
    const double late = predicted - static_cast<double>(arrival);
    if (late <= static_cast<double>(phy::defaultOfdmAdvance(geometry_))) return std::nullopt;
    return arrival;
}

}  // namespace ultra::sync
