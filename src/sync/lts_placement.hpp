#pragma once

// Where a chirp-anchored OFDM burst starts, read from its first LTS pair (docs/design/sync.md, The
// burst's place). The chirp locks anywhere between the channel's paths, late by up to the design
// delay when it takes the last one, and the FFT window has only its advance to spare on that side.
// The pair shows the first arrival itself.

#include <optional>
#include <span>

#include "base/sample_time.hpp"
#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"
#include "sync/lts_search.hpp"

namespace ultra::sync {

class LtsPlacement {
   public:
    // Whether the pair separates two paths the design delay apart: its lobe is shorter than that
    // (35 samples wideband, 98 at 500 Hz against 96). Required of the geometry given.
    static constexpr bool resolves(const phy::OfdmGeometry& geometry) {
        return ltsMainLobe(geometry) < phy::kDesignDelaySamples;
    }
    explicit LtsPlacement(const phy::OfdmGeometry& geometry);

    // The first arrival of the pair the chirp placed at `predicted` (analytic stream samples, the
    // first LTS symbol's CP start), read at `cfo_hz` over `stream`, whose first sample is stream
    // sample `offset`: from needFrom to the design delay past the chirp's place. None when no pair
    // stands out or the span does not hold [needFrom, readyAt). How late a lock may be before the
    // burst must move is the reader's to say: its window's advance.
    std::optional<SampleTime> firstArrival(std::span<const dsp::Complex> stream, SampleTime offset,
                                           double predicted, double cfo_hz) const;
    // The samples firstArrival reads for a pair predicted there: [needFrom, readyAt).
    SampleTime needFrom(double predicted) const;
    SampleTime readyAt(double predicted) const;

    // The furthest before its chirp's place a burst can be moved: needFrom's reach and its
    // rounding.
    static constexpr SampleTime kFurthestMove =
        static_cast<SampleTime>(phy::kDesignDelaySamples) +
        static_cast<SampleTime>(phy::kWideNominalStrideAdvance) + 1;

   private:
    // A path beside the strongest: where, and how far over what the strongest and noise make there
    // (0: none stands out).
    struct Beside {
        SampleTime at;
        double excess;
    };
    Beside largestBeside(std::span<const double> pair, SampleTime from, SampleTime strongest,
                         int side) const;

    phy::OfdmGeometry geometry_;
    LtsSearch search_;
};

}  // namespace ultra::sync
