#pragma once

// A reply window's chirpless burst (docs/design/rx.md, OFDM bursts without the anchor): the window
// searched for LTS pairs at the call's CFO (sync::LtsWindowScan), each candidate read once as the
// descriptor in airtime order, and the burst read on from the first one accepted, once no chirp
// can head it (a span a chirp resolved is the chirp's). With none accepted, the burst is read from
// the earliest candidate under two hypotheses: it is the descriptor, or the descriptor was lost
// with its LTS and it is member 0 (only if that descriptor would start inside the window). Member 0
// is read at both; the first CRC decides, and the later members follow it (with neither, the
// first). Candidates are analytic samples (the receiver's history); the window, the spans and every
// event are input samples, `filter_delay` earlier.

#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "dsp/fft.hpp"
#include "rx/decode_work.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/read_budget.hpp"
#include "rx/rx_event.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/lts_search.hpp"
#include "sync/lts_window_scan.hpp"

namespace ultra::rx {

// A stretch of the input stream, [start, end).
struct StreamSpan {
    SampleTime start;
    SampleTime end;
};

// What the step's chirps say to a window: every chirp that starts before `through` has been
// reported, and `held` are the spans of the bursts chirps armed that nothing has proven or
// cancelled yet. A candidate inside one waits, neither read nor placed: the span is settled
// either way only once one reading is proven (RobustReceiver::settleSpan; Codex on #360, a chirp
// later decoded as a control had erased the warm burst behind it).
struct ChirpClaims {
    SampleTime through;
    std::span<const StreamSpan> held;
};

class ChirplessBurst {
   public:
    // plan: an expectation with a reply window (chirplessPlan's); prior: the path's CFO at the
    // window's start; clock: the drift model's then.
    ChirplessBurst(ChirplessPlan plan, sync::CfoPrior prior, AnchorClock clock,
                   std::size_t filter_delay, std::shared_ptr<ReadLedger> ledger = nullptr);

    // Searches and reads what the history holds (analytic samples, the first at history_start)
    // and appends its events: Acquired::Structure, the burst's last marked `last`. A window with
    // no candidate ends with none. A candidate places the burst only once `claims.through` is
    // past it and no held span covers it, so no burst is read both by its chirp and by its
    // structure. True once nothing more can come.
    bool advance(std::span<const dsp::Complex> history, SampleTime history_start,
                 const ChirpClaims& claims, bool ended, std::vector<RxEvent>& events);
    // A chirp's proven burst (or another window's) over `span`: the LTS pairs inside it are that
    // burst's.
    void dropInside(StreamSpan span);
    // Could still place a burst in `span`: searching, unplaced, and the span meets the window.
    bool mayRead(StreamSpan span) const;
    // Holds a candidate whose origin lies in `span`.
    bool holdsCandidateIn(StreamSpan span) const;
    // A new acceptance from input sample `at` on (a new call, a new key): the window keeps only the
    // origins before it (Codex on #360). A burst it already placed stays: its events are out.
    void endBefore(SampleTime at);

    const ReplyWindow& window() const { return plan_.window; }
    // A frame of the burst decoded: the window has its burst.
    bool placed() const { return placed_; }
    // Once, when a frame first decodes: the burst's span on the air (a chirp inside it is its
    // payload).
    std::optional<StreamSpan> takeDecodedSpan();
    // Every frame that starts before this input sample has had its event.
    SampleTime pendingFrom() const;
    // The history it may still read (analytic samples).
    SampleTime keepFrom() const;
    // Adds its reads since the last call to `work` (DecodeWork's structure counts).
    void drainWork(DecodeWork& work);

   private:
    // A candidate and its one read as the descriptor: the verdict once that read decided.
    struct Found {
        sync::LtsCandidate candidate;
        std::optional<OfdmBurstReader> reader;
        std::optional<RxEvent> verdict;
    };
    // Member 0 of the earliest candidate under each hypothesis (its descriptor refused).
    struct Hypotheses {
        std::optional<SampleTime> origin;
        std::optional<RxEvent> first_zero;    // read on by the candidate's own reader
        std::optional<OfdmBurstReader> zero;  // the candidate is member 0
        std::optional<RxEvent> zero_zero;
    };

    SampleTime analytic(SampleTime input) const;
    SampleTime input(SampleTime analytic) const;
    // No chirp can head a burst at this candidate: every chirp before it has been reported, and
    // none holds a span over it.
    bool unheaded(const Found& found, const ChirpClaims& claims, bool ended) const;
    // The second hypothesis's descriptor would start inside the window.
    bool zeroInWindow(SampleTime origin) const;
    OfdmBurstReader reader(SampleTime origin, bool member_zero) const;
    void search(std::span<const dsp::Complex> history, SampleTime history_start, bool ended);
    void readCandidates(std::span<const dsp::Complex> history, SampleTime history_start,
                        const ChirpClaims& claims, bool ended, std::vector<RxEvent>& events);
    bool weighHypotheses(std::span<const dsp::Complex> history, SampleTime history_start,
                         bool ended, std::vector<RxEvent>& events);
    void readBurst(OfdmBurstReader& burst, std::span<const dsp::Complex> history,
                   SampleTime history_start, bool ended, std::vector<RxEvent>& events);
    OfdmBurstReader& place(OfdmBurstReader&& burst);  // the burst, now the window's
    void emit(RxEvent event, std::vector<RxEvent>& events);

    ChirplessPlan plan_;
    sync::CfoPrior prior_;
    AnchorClock clock_;
    std::size_t delay_;
    std::shared_ptr<ReadLedger> ledger_;
    sync::LtsWindowScan scan_;
    std::vector<Found> found_;              // in the window, airtime order
    std::vector<StreamSpan> dropped_;       // bursts proven by a chirp or another window
    Hypotheses lost_;                       // once every candidate was refused
    std::optional<OfdmBurstReader> burst_;  // the burst, placed
    DecodeWork work_{};                     // structure counts since drainWork
    bool placed_ = false;
    bool span_taken_ = false;
    bool done_ = false;
};

}  // namespace ultra::rx
