#pragma once

// One reply window's structure search over a stream that arrives in blocks (docs/design/sync.md,
// Structure acquisition): LtsSearch::find on each block with the context it needs, every candidate
// once, and the window complete only once every origin in it is decided. A peak decides an origin
// up to the design delay before it, so the search reads past the window's end by that much (Codex
// on #357: a delayed stronger path at the window's edge was lost between blocks).

#include <limits>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "dsp/fft.hpp"
#include "sync/lts_search.hpp"

namespace ultra::sync {

class LtsWindowScan {
   public:
    // Origins in [from, to], stream samples. The search is borrowed and must outlive the scan.
    LtsWindowScan(const LtsSearch& search, SampleTime from, SampleTime to);

    // `stream` holds stream samples [offset, offset + stream.size()), from keepFrom() on where any
    // exist. Appends the candidates no earlier call returned, earliest first: each call re-reads
    // two pairs before the last peak decided, so a cluster or its ghost across the boundary is
    // judged whole, and keeps only the peaks after it.
    void advance(std::span<const dsp::Complex> stream, SampleTime offset, double cfo_hz,
                 std::vector<LtsCandidate>& found);
    // No more samples come: every origin is decided on what arrived.
    void finish() { finished_ = true; }
    // Origins from `at` on are no longer this window's (a new call from then): it ends before, and
    // keeps only bursts wholly before `at` (a peak from `at` on is the new frame's: two bursts do
    // not overlap on one channel), so no late peak is placed at its end.
    void endBefore(SampleTime at);

    // Every origin in the window has its verdict.
    bool complete() const;
    // The earliest stream sample a later advance reads.
    SampleTime keepFrom() const;
    SampleTime from() const { return from_; }
    SampleTime to() const { return to_; }

   private:
    const LtsSearch* search_;
    SampleTime from_;
    SampleTime to_;
    // endBefore's cut, exclusive: a peak from it on is not this window's, whatever `to_` admits.
    SampleTime peak_end_ = std::numeric_limits<SampleTime>::max();
    SampleTime peaks_through_;  // every peak through it judged
    bool finished_ = false;
};

}  // namespace ultra::sync
