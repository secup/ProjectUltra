#pragma once

// A sweep read with the opposite sweep's template: their frequencies cross at one instant, and the
// correlation there is a Fresnel integral over about one coherent length L_c = fs / sqrt(2k). An
// edge of a sweep (its band's ends, or a cut) facing an otherwise empty window gives the opposite
// statistic an S * TB of about 18-27, above the threshold. SweepLeakage tells such a
// cross-response from a sweep: from the band energy under the weaker one's window, it asks for
// content where the two frequencies cross, which a genuine pair's gap leaves empty, and bounds what
// the stronger one's content there can give (docs/design/sync.md, Cross-response).

#include <cstddef>
#include <vector>

#include "base/sample_time.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_correlator.hpp"

namespace ultra::sync {

// The Cornu spiral's longest chord, squared: the most |integral from a to b of e^(i pi s^2) ds|^2,
// at -a = b = 0.855 (tests/sync). Content of amplitude a correlates with the opposite sweep's
// template (amplitude 1) to at most a^2 kCornuChord L_c^2, however much of it there is.
inline constexpr double kCornuChord = 1.8014;

// A sweep's coherent length in samples, L_c = fs / sqrt(2k): up times conjugated down turns at
// pi (s / L_c)^2.
double coherentSamples(const ChirpGeometry& geometry);

class SweepLeakage {
   public:
    SweepLeakage(const ChirpGeometry& geometry, const ChirpCorrelator& correlator,
                 SampleTime max_spread);

    // The band energy |b|^2 of input sample `position`, one sample after the last.
    void add(SampleTime position, double energy);

    // How far a cross-response's window can start from its source's: one sweep, plus how far a
    // CFO and a path move the source's content from where its own peak puts it.
    SampleTime reach() const { return sweep_ + shift_; }

    // Whether the sweep starting at `weaker` (S * TB `strength`) is a cross-response of the
    // stronger opposite sweep starting at `source` plus the noise: the weaker window holds content
    // where the two frequencies cross, and its statistic is no more than the source's content can
    // give, (sqrt(response eta) + sqrt(z^2 (1 - share)))^2. False if the band energy it needs is
    // gone or not here yet.
    bool explains(SampleTime source, SampleTime weaker, double strength) const;

    // The same for a source not known yet, which starts at `earliest` or later: whether the content
    // such a sweep could have in the weaker window gives its statistic. A sweep heard for more than
    // about a tenth of its length is never one.
    bool mayBeOfLater(SampleTime earliest, SampleTime weaker, double strength) const;

   private:
    struct Footprint {
        double pair = 0.0;   // the most energy two neighbouring blocks of it hold
        double total = 0.0;  // all of it inside the weaker window
    };
    struct Grid {
        SampleTime origin;  // the weaker window's start
        int first;          // the lowest block index read
        int last;           // one past the highest
    };
    SampleTime boundary(SampleTime origin, int block) const;
    bool energies(const Grid& grid, std::vector<double>& blocks) const;
    double bandEnergy(SampleTime from, SampleTime to) const;
    Footprint footprint(const Grid& grid, SampleTime source, const std::vector<double>& blocks,
                        double background) const;
    double background(const std::vector<double>& window) const;
    double mostGiven(const Footprint& content, double energy) const;
    double significance(SampleTime length) const;
    bool contentAtCrossing(SampleTime source, SampleTime weaker, double background) const;

    SampleTime sweep_;     // N, the sweep's samples
    SampleTime shift_;     // the CFO's shift of a peak, plus a path
    SampleTime block_;     // the blocks' length: N / M, at least L_c
    SampleTime timing_;    // how far the crossing can be from where the two timings put it
    int blocks_;           // M: blocks in one window
    double response_;      // S * TB of content that fills a window and gives all its L_c can
    double noise_;         // z^2: the noise's power past which it adds with kFalsePathProbability
    double significance_;  // a block's energy over the background noise can reach that often
    double bandwidth_hz_;  // the band filter's noise bandwidth
    double rounding_;      // the arithmetic's error, as a share of the energy it acts on
    std::vector<double> ring_;
    SampleTime newest_ = -1;
};

}  // namespace ultra::sync
