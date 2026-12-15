#include "phy/ofdm_prior_choice.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <vector>

#include "phy/ofdm_prior.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

void PriorTermEvidence::add(const PriorTermEvidence& other) {
    cells += other.cells;
    frames += other.frames;
    frame_cells_squared += other.frame_cells_squared;
    for (std::size_t i = 0; i < kPriorSteps; ++i) {
        sums[i] += other.sums[i];
        frame_weighted[i] += other.frame_weighted[i];
    }
    for (std::size_t i = 0; i < kPairs; ++i) {
        products[i] += other.products[i];
        frame_products[i] += other.frame_products[i];
    }
}

double PriorTermEvidence::excess(std::size_t a, std::size_t b) const {
    if (cells < 2.0 || a >= kPriorSteps || b >= kPriorSteps) return 0.0;
    const auto paired = [&](const std::array<double, kPairs>& m) {
        return m[a * kPriorSteps + a] - 2.0 * m[a * kPriorSteps + b] + m[b * kPriorSteps + b];
    };
    const double sum = sums[a] - sums[b];
    // The cells': n s^2 of the paired differences. The frames': F / (F - 1) times the squared
    // deviations of each frame's paired sum from its cells' share of the mean.
    double variance = cells * (paired(products) - sum * sum / cells) / (cells - 1.0);
    if (frames >= 2.0) {
        const double mean = sum / cells;
        const double deviations = paired(frame_products) -
                                  2.0 * mean * (frame_weighted[a] - frame_weighted[b]) +
                                  mean * mean * frame_cells_squared;
        variance = std::max(variance, frames / (frames - 1.0) * deviations);
    }
    const double error = std::sqrt(std::max(0.0, variance));
    return error > 0.0 ? sum / error : (sum > 0.0 ? std::numeric_limits<double>::infinity() : 0.0);
}

void PriorEvidence::add(const PriorEvidence& other) {
    delay.add(other.delay);
    for (std::size_t i = 0; i < kPriorSteps; ++i)
        doppler[i].add(other.doppler[i]);
}

namespace {

using prior::CellEstimator;
using prior::Observation;
using prior::prepare;
using prior::Prepared;

constexpr std::size_t kDesignStep = 1;  // the design channel's own term

// A prior's leave-one-out prediction errors over the frame: each pilot and spare cell of the data
// symbols predicted from every other observation, its residual's power over its noise, in the
// observations' order (the same cells under every prior).
std::vector<double> predictionErrors(const OfdmTables& tables, const OfdmCells& cells,
                                     const ChannelInputs& inputs) {
    const Prepared prepared = prepare(tables, cells, inputs);
    CellEstimator cell(prepared.observations, prepared.r, prepared.power, inputs.observations);
    std::vector<double> errors;
    for (std::size_t i = 0; i < prepared.observations.size(); ++i) {
        const Observation& o = prepared.observations[i];
        if (o.half_symbol < 2 * kLtsSymbols) continue;  // the LTS pair's mean: not a data symbol
        std::complex<double> value;
        cell.estimate(o.half_symbol, o.carrier, value, i);
        errors.push_back(o.noise > 0.0 ? std::norm(o.value - value) / o.noise : 0.0);
    }
    return errors;
}

// One term's ladder on the frame, the other term held at `base`; none where a step's inputs do
// not fit or the steps predicted different cells.
PriorTermEvidence termEvidence(const OfdmTables& tables, const OfdmCells& cells,
                               ChannelInputs inputs, ChannelPrior base, bool doppler) {
    std::array<std::vector<double>, kPriorSteps> errors;
    for (std::size_t s = 0; s < kPriorSteps; ++s) {
        inputs.prior = base;
        (doppler ? inputs.prior.doppler_hz : inputs.prior.delay_rms_s) *= kPriorScales[s];
        if (!channelInputsFit(tables, cells, inputs)) return {};
        errors[s] = predictionErrors(tables, cells, inputs);
        if (errors[s].empty() || errors[s].size() != errors[0].size()) return {};
    }
    PriorTermEvidence e;
    e.cells = static_cast<double>(errors[0].size());
    e.frames = 1.0;
    e.frame_cells_squared = e.cells * e.cells;
    for (std::size_t a = 0; a < kPriorSteps; ++a)
        for (std::size_t c = 0; c < errors[a].size(); ++c) {
            e.sums[a] += errors[a][c];
            for (std::size_t b = 0; b < kPriorSteps; ++b)
                e.products[a * kPriorSteps + b] += errors[a][c] * errors[b][c];
        }
    for (std::size_t a = 0; a < kPriorSteps; ++a) {
        e.frame_weighted[a] = e.cells * e.sums[a];
        for (std::size_t b = 0; b < kPriorSteps; ++b)
            e.frame_products[a * kPriorSteps + b] = e.sums[a] * e.sums[b];
    }
    return e;
}

struct Step {
    std::size_t chosen = kDesignStep;
    std::size_t least = kDesignStep;  // the step whose errors summed least
};

// The term's step on `e`. Narrower than the design channel's: the widest step whose prediction
// errors sum at most one standard error above the least (Breiman's one-standard-error rule); the
// least alone favours whichever narrow step drew lucky residuals, and a prior narrower than the
// channel underprices the estimate's error and loses the fade. Wider: only where its errors sum
// more than one standard error below the design channel's (ITU Poor took the doubled Doppler on a
// tie and estimated 5 % worse).
Step stepOf(const PriorTermEvidence& e) {
    if (e.cells < 2.0) return {};
    const auto least =
        static_cast<std::size_t>(std::min_element(e.sums.begin(), e.sums.end()) - e.sums.begin());
    if (least < kDesignStep)
        return {.chosen = e.excess(kDesignStep, least) > 1.0 ? least : kDesignStep, .least = least};
    for (std::size_t i = kDesignStep; i < least; ++i)
        if (e.excess(i, least) <= 1.0) return {.chosen = i, .least = least};
    return {.chosen = least, .least = least};
}

// The term's step on the pool and the frame together, unless the frame's own errors sum more than
// one standard error above its own choice at that step, in either direction: the pool decides
// only what the frame cannot. Wider than the frame's: the channel changed, or a fade's single
// realisation (ITU Good's 0.1 Hz holds one draw over a frame) is smoother than its ensemble, which
// the frame measures and the pool does not (pooled without this, Good's estimates erred 9-11 %
// more at 500 Hz -2 dB and at 20 dB). Narrower: the fade began.
// The least is the frame's own either way: it prices this frame's estimate and residual (the fit).
// A pooled fit is stale after a change: learned on a still channel it reads a fading frame's noise
// high (Codex, white then Poor, 2000 sessions: the first Poor frames' meter 0.09-0.12 dB below the
// frame alone's, the fit carrying all of it); learned on a fading one it would read a still
// frame's noise low, the meter optimistic.
Step decide(const PriorTermEvidence& pooled, const PriorTermEvidence& frame, bool& contradicted) {
    PriorTermEvidence total = pooled;
    total.add(frame);
    const Step own = stepOf(frame);
    const Step both = stepOf(total);
    if (both.chosen != own.chosen && frame.excess(both.chosen, own.chosen) > 1.0) {
        contradicted = true;
        return own;
    }
    return {.chosen = both.chosen, .least = own.least};
}

}  // namespace

PriorChoice choosePrior(const OfdmTables& tables, const OfdmCells& cells,
                        const ChannelInputs& inputs, const PriorEvidence& pooled) {
    PriorChoice out;
    ChannelInputs read = inputs;
    read.prior = kDesignChannel;  // the caller's is not read, not even by the fit check
    read.fit = std::nullopt;
    if (!channelInputsFit(tables, cells, read)) return out;
    out.evidence.delay = termEvidence(tables, cells, read, kDesignChannel, false);
    const Step delay = decide(pooled.delay, out.evidence.delay, out.contradicted);
    out.chosen.delay_rms_s *= kPriorScales[delay.chosen];
    PriorTermEvidence& at_delay = out.evidence.doppler[delay.chosen];
    at_delay = termEvidence(tables, cells, read, out.chosen, true);
    const Step doppler = decide(pooled.doppler[delay.chosen], at_delay, out.contradicted);
    out.chosen.doppler_hz *= kPriorScales[doppler.chosen];
    out.fit = {.doppler_hz = kDesignChannel.doppler_hz *
                             kPriorScales[std::max(doppler.chosen, doppler.least)],
               .delay_rms_s =
                   kDesignChannel.delay_rms_s * kPriorScales[std::max(delay.chosen, delay.least)]};
    return out;
}

}  // namespace ultra::phy
