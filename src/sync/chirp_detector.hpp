#pragma once

// Finds dual chirps in received audio of any level, and reads the sender's CFO and the chirp's
// timing from the pair (docs/design/sync.md).

#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_correlator.hpp"
#include "sync/report_schedule.hpp"
#include "sync/sweep_leakage.hpp"
#include "sync/sweep_tracker.hpp"

namespace ultra::sync {

struct ChirpDetection {
    SampleTime start;       // the first sweep's first sample, the CFO's shift removed
    double start_fraction;  // and the fraction of a sample after it, 0..1
    double cfo_hz;          // the sender's signal arrives this far up
    double strength;        // the weaker sweep's S * TB
    ChirpOrder order;       // which sweep came first
};

// First sweep's start on the receiver clock, corrected for sample-rate error.
// The uncorrected detection remains the coordinate for the chirp level meter.
double chirpStartAtRatio(const ChirpDetection& detection, const ChirpGeometry& geometry,
                         double ratio);
// The furthest that is before the detection's start, at the steepest plausible clock.
SampleTime furthestClockMove(const ChirpGeometry& geometry);

// The longest spread of one arrival, 5 ms at 48 kHz, beyond ITU Poor's 2 ms.
inline constexpr SampleTime kChirpMargin = 240;

class ChirpDetector {
   public:
    // false_alarms_per_hour sets the nominal sweep threshold. See docs/design/sync.md
    // for the measured cluster and pair rates.
    // Given max_report_lag, the correlator's matched filters are as short-blocked as it needs, and
    // where that is not enough a pair is decided on the rivals known by then (until holdToBound
    // lifts it); the bound must be reachable (reportLagWithin).
    ChirpDetector(const ChirpGeometry& geometry, double false_alarms_per_hour,
                  std::optional<SampleTime> max_report_lag = std::nullopt);

    // The report lag a detector bounded by max_report_lag would have, or nothing where the bound
    // comes before a pair's second sweep is known.
    static std::optional<SampleTime> reportLagWithin(const ChirpGeometry& geometry,
                                                     SampleTime max_report_lag);

    // The most input samples between a chirp's start and chirpWaiting telling of it, no bound
    // given.
    static SampleTime pairKnownLag(const ChirpGeometry& geometry);

    // The next received audio; positions count the stream's samples from the first pushed.
    // Appends every dual chirp completed in it to `found`.
    void push(std::span<const float> audio, std::vector<ChirpDetection>& found);

    // The stream has ended: no sweep can compete any more, so every pair waiting is decided.
    void finish(std::vector<ChirpDetection>& found);

    // The per-sweep threshold on S * TB: -ln(the per-trial false-alarm probability).
    double threshold() const { return threshold_; }

    // The most input samples between a chirp's start and the push that reports it: its second
    // sweep one spacing on, that sweep's own partner window after it (pairs are decided once
    // every competing pair is known, or here if sooner: under a bound, or after a sweep whose
    // arrival came in pieces), the trackers' closing and the correlator's lag.
    SampleTime reportLag() const { return schedule_.bounded(); }
    // The most once no bound holds; reportLag() where none was given.
    SampleTime longestReportLag() const { return schedule_.full(); }

    // Whether max_report_lag holds for chirps that start from stream sample `from`: elsewhere a
    // pair waits up to longestReportLag(). A start already decided stays so.
    void holdToBound(bool held, SampleTime from) { schedule_.setBounded(held, from, taken_); }
    // The earliest start a chirp may still be reported at once `heard` samples are pushed.
    SampleTime undecidedFrom(SampleTime heard) const { return schedule_.undecidedFrom(heard); }

    // Whether a chirp from stream sample `from` on was heard whole and is not reported yet: it
    // waits for its rivals and may still lose to one. For what only shows or withholds, never a
    // decision.
    bool chirpWaiting(SampleTime from) const;

   private:
    // A sweep that may begin a pair: an up sweep an UpDown chirp, a down sweep a DownUp one.
    struct Sweep {
        SweepPeak peak;
        ChirpOrder begins;
    };
    // Two sweeps that could be one chirp, and when no sweep that competes for either can still
    // come: the second's own partner would have closed by then. It is due then, or at the bound.
    struct Pairing {
        ChirpDetection detection;
        SampleTime rivals_known;
        SweepPeak up;
        SweepPeak down;
        Sweep second;
    };

    void sweep(const SweepPeak& peak, ChirpOrder begins);
    bool crossResponse(const Sweep& heard);
    bool mayAnswerALaterSweep(const Sweep& heard, SampleTime now) const;
    void forget(const Sweep& gone);
    SampleTime dueOf(const Pairing& pairing) const;
    void decide(SampleTime now, std::vector<ChirpDetection>& found);
    bool takenAmongKnown(const Pairing& pairing) const;
    static bool shares(const Pairing& a, const Pairing& b) {
        // One sweep is one arrival of its tracker, however many clusters the arrival made.
        return a.up.arrival == b.up.arrival || a.down.arrival == b.down.arrival;
    }
    ChirpDetection detection(const SweepPeak& first, const SweepPeak& second,
                             ChirpOrder order) const;

    ChirpGeometry geometry_;
    ChirpCorrelator correlator_;
    ReportSchedule schedule_;  // from a chirp's start to its report, at most
    SampleTime taken_ = 0;     // the samples pushed
    double threshold_;
    SampleTime window_;  // how far the pair's spacing may move: CFO range, a path, the clocks
    SweepTracker up_tracker_;
    SweepTracker down_tracker_;
    SweepLeakage leakage_;
    std::vector<Sweep> heard_;      // every sweep of the last reach not a cross-response
    std::vector<Sweep> sweeps_;     // recent sweeps not in a chirp, each a possible first
    std::vector<Pairing> pending_;  // pairs not decided yet
    std::optional<Pairing> last_;   // the last chirp: later pieces of its sweeps are not others
};

}  // namespace ultra::sync
