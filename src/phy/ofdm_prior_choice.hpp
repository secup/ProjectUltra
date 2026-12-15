#pragma once

// Each OFDM frame's channel prior, chosen by leave-one-out prediction error on the frame and the
// call's earlier frames on its path (docs/design/phy.md, Channel estimate).

#include <array>
#include <cstddef>

#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

// The ladder's steps, wide to narrow: the design channel's term doubled, then halved three times.
inline constexpr std::array<double, 5> kPriorScales{2.0, 1.0, 0.5, 0.25, 0.125};
inline constexpr std::size_t kPriorSteps = kPriorScales.size();

// One term's leave-one-out evidence over the ladder: each step's prediction errors (residual power
// over the noise) summed over the cells, the cells' products step by step, and the same per frame
// (each frame's sums' products, and its sums weighted by its cells), from which the paired
// difference of any two steps has its mean and two variances: the cells', and the frames' (a
// frame's leave-one-out predictors overlap, so its cells' errors correlate and the cells'
// variance alone understates the spread). Additive: frames of one path pool by summing.
struct PriorTermEvidence {
    static constexpr std::size_t kPairs = kPriorSteps * kPriorSteps;

    double cells = 0.0;
    double frames = 0.0;
    double frame_cells_squared = 0.0;  // sum over frames of cells^2
    std::array<double, kPriorSteps> sums{};
    std::array<double, kPairs> products{};
    std::array<double, kPairs> frame_products{};
    std::array<double, kPriorSteps> frame_weighted{};  // sum over frames of cells x sums

    void add(const PriorTermEvidence& other);
    // How far step a's errors sum above step b's, in standard errors of the paired difference
    // (cell by cell, so the noise both steps see cancels): the larger of the cells' and, over
    // two frames or more, the frames' (cluster-robust) standard error. 0 where they do not differ.
    [[nodiscard]] double excess(std::size_t a, std::size_t b) const;
};

// The delay spread's ladder (at the design Doppler) and the Doppler's, kept apart by the delay
// step it was read at: the Doppler's evidence is conditioned on the delay chosen before it, and
// pools only with evidence read at the same.
struct PriorEvidence {
    PriorTermEvidence delay;
    std::array<PriorTermEvidence, kPriorSteps> doppler{};

    void add(const PriorEvidence& other);
};

struct PriorChoice {
    ChannelPrior chosen = kDesignChannel;  // the estimate's
    // The prior whose errors summed least, each term no wider than the chosen one's: the one the
    // estimate is regressed on (ChannelInputs::fit).
    ChannelPrior fit = kDesignChannel;
    PriorEvidence evidence{};   // this frame's alone, for the call's pool
    bool contradicted = false;  // the frame's own errors refuted the pool's choice in a term
};

// The frame's channel prior, chosen by prediction error: each pilot and spare cell of the data
// symbols predicted from every other observation (leave one out) under the ladder, the delay
// spread's terms at the design Doppler, then the Doppler's at the chosen spread. On the frame's
// evidence summed with `pooled` (the call's earlier frames on this path), each term narrows to the
// widest step whose errors sum within one standard error (of the paired difference) of the least,
// and widens past the design's only where the wider step sums more than one standard error below
// it. The pool decides only what the frame cannot: a frame whose own errors sum more than one
// standard error above its own choice at the pooled one, wider or narrower, keeps its own
// (`contradicted`). The fit's least is the frame's own: the pool sets the choice, not how well
// this frame fits it. inputs.prior and inputs.fit are not read. The design channel's when the
// inputs do not fit.
// Why: one prior for every frame (the design channel's, ITU Poor) averaged a still, flat channel
// over far fewer pilots than it allows and overstated the estimate's error there, and
// understated it on Poor's own fades (Codex, 24,000 development frames: on AWGN the matched prior
// decoded 9 % more frames at 500 Hz QPSK R1/4, 9 % wideband, 19 % at wideband r11, same level).
// Why pooled: a channel's second-order statistics hold for minutes, and one frame's pilots at low
// SNR cannot resolve a slow channel's Doppler (Codex, 800 seeds at 500 Hz QPSK R1/4 white: the
// meter's +0.10 dB optimism is the 1683 of 4000 frames whose fitted Doppler stayed above an
// eighth of the design's, +0.21 dB each; the 2317 at an eighth, +0.02 dB).
PriorChoice choosePrior(const OfdmTables& tables, const OfdmCells& cells,
                        const ChannelInputs& inputs, const PriorEvidence& pooled = {});

}  // namespace ultra::phy
