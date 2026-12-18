#pragma once

// Structure acquisition (docs/design/sync.md, Structure acquisition and the CFO tracker): a
// chirpless OFDM burst found by its descriptor's LTS pair, two identical symbols, inside the reply
// window, at a CFO the receiver already holds. Each symbol's body is projected onto the LTS's own
// carrier bins: its match with the LTS cells over those bins' energy, so the statistic reads no
// level (INV-RX-LEVEL-001) and white noise gives exactly Beta(1, N - 1); the two symbols add
// without phase.

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"

namespace ultra::sync {

// First whole sample at or beyond the first null of the contiguous carriers' cyclic response.
constexpr std::size_t ltsMainLobe(const phy::OfdmGeometry& g) {
    return (g.fft_size + g.carriers - 1) / g.carriers;
}

// The null law of one symbol's rho^2 with N degrees of freedom: Beta(1, N - 1), so
// P(rho^2 > x) = (1 - x)^(N - 1).
double symbolNullTail(std::size_t degrees, double x);
// The null law of the pair's statistic, the sum of two independent symbols' rho^2.
double pairNullTail(std::size_t degrees, double x);
// The x with pairNullTail(degrees, x) == tail, 0 < tail < 1.
double pairThreshold(std::size_t degrees, double tail);

struct LtsCandidate {
    SampleTime origin;  // the first arrival: the first LTS symbol's CP start, in stream samples
    SampleTime peak;    // strongest path's peak constrained to the design delay from the origin
    double statistic;   // the pair's statistic at the peak, 0 to 2
    // The origin is the window's last start standing in for a first path faded below its bar: the
    // strongest path lay up to the design delay past the window's end.
    bool at_window_end = false;
    SampleTime raw_peak = peak;  // unshifted cluster maximum for a cut's veto
};

// Whether a candidate stays in a window cut before `at` (a new expectation from then: a logical
// boundary, not proof of another transmitter): its origin precedes the cut, unless the window's
// end stood in for its first arrival and its raw peak lies from the cut on (Codex on #357). The cut
// never places an origin; scans and pending candidates apply this one rule.
bool beforeCut(const LtsCandidate& candidate, SampleTime at);

struct LtsFind {
    std::vector<LtsCandidate> candidates;  // earliest first
    // Every peak through this start has its verdict: a later call keeps only the peaks after it.
    // Below `from` when the span held no start to decide. An origin lies up to the design delay
    // before its peak, so origins are decided only through peaks_through - kDesignDelaySamples.
    SampleTime peaks_through;
};

class LtsSearch {
   public:
    // window_starts: the origins one reply window admits; false_per_window: the false candidates
    // the null law allows in one, by a union bound over every peak that can place an origin there:
    // the window's starts and the design delay after its last.
    LtsSearch(const phy::OfdmGeometry& geometry, std::size_t window_starts,
              double false_per_window = 1e-3);

    // The candidates whose origin lies in [from, to], searched at `cfo_hz` over the analytic
    // stream `stream`, whose first sample is stream sample `offset`. A peak is decided after the
    // cluster maximum and its ghost neighbourhood, including any extra lobe context.
    LtsFind find(std::span<const dsp::Complex> stream, SampleTime offset, double cfo_hz,
                 SampleTime from, SampleTime to) const;

    // The pair's statistic at every start s of the span with s + pairSamples() <= its size
    // (a test's view of the same computation).
    std::vector<double> statistic(std::span<const dsp::Complex> stream, SampleTime offset,
                                  double cfo_hz) const;

    std::size_t degrees() const { return geometry_.carriers; }
    double threshold() const { return threshold_; }
    double pathThreshold() const { return path_threshold_; }
    double sidelobe() const { return sidelobe_; }
    std::size_t pairSamples() const { return 2 * phy::symbolSamples(geometry_); }

   private:
    void freshBins(std::span<const std::complex<double>> y, std::size_t u,
                   std::vector<std::complex<double>>& bins) const;
    std::vector<double> bodyRho2(std::span<const dsp::Complex> stream,
                                 std::span<const std::complex<double>> y) const;
    std::size_t firstArrival(std::span<const double> pair, std::size_t peak) const;
    std::optional<std::size_t> supportedPeak(std::span<const double> pair, std::size_t raw,
                                             std::size_t excess) const;

    phy::OfdmGeometry geometry_;
    std::vector<std::complex<double>> cells_;  // the LTS cells, one per carrier
    std::vector<std::complex<double>> slide_;  // each carrier's bin moved one sample later
    double threshold_;       // the window's: false_per_window over every start it holds
    double path_threshold_;  // an earlier path's: the same rate over the design delay's starts
    double sidelobe_;        // the body's largest cyclic sidelobe power, relative to its peak
    std::size_t main_lobe_;  // the first null of the body's cyclic autocorrelation, in samples
};

}  // namespace ultra::sync
