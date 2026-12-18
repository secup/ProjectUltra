#pragma once

// A reply window's chirpless burst (docs/design/rx.md, OFDM bursts without the anchor): the window
// searched for LTS pairs at the call's CFO (sync::LtsSearch), each candidate read as the
// descriptor in airtime order, and the burst read on from the first one accepted. With none
// accepted, the burst is read from the earliest candidate under two hypotheses: it is the
// descriptor, or the descriptor was lost with its LTS and it is member 0. Member 0 is read at
// both; the first CRC decides, and the later members follow it (with neither, the first).
// Candidates are analytic samples (the receiver's history); the window, the spans and every
// event are input samples, `filter_delay` earlier.

#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "dsp/fft.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/read_budget.hpp"
#include "rx/rx_event.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/lts_search.hpp"

namespace ultra::rx {

// A stretch of the input stream, [start, end).
struct StreamSpan {
    SampleTime start;
    SampleTime end;
};

class ChirplessBurst {
   public:
    // plan: an expectation with a reply window (chirplessPlan's); prior: the path's CFO at the
    // window's start; clock: the drift model's then.
    ChirplessBurst(ChirplessPlan plan, sync::CfoPrior prior, AnchorClock clock,
                   std::size_t filter_delay, std::shared_ptr<ReadLedger> ledger = nullptr);

    // Searches and reads what the history holds (analytic samples, the first at history_start)
    // and appends its events: Acquired::Structure, the burst's last marked `last`. A window with
    // no candidate ends with none. `chirps_through`: every chirp that starts before it has been
    // reported, and any burst it found dropped here (dropInside); the hypotheses wait for it, so
    // no burst is read both by its chirp and by its structure. True once nothing more can come.
    bool advance(std::span<const dsp::Complex> history, SampleTime history_start,
                 SampleTime chirps_through, bool ended, std::vector<RxEvent>& events);
    // A chirp found a burst over `span`: the LTS pairs inside it are that burst's.
    void dropInside(StreamSpan span);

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

   private:
    struct Hypotheses {
        std::optional<OfdmBurstReader> first;  // the candidate is the descriptor
        std::optional<RxEvent> lost;           // its refused descriptor
        std::optional<OfdmBurstReader> zero;   // the candidate is member 0
        std::optional<RxEvent> first_zero;     // member 0's verdict under each
        std::optional<RxEvent> zero_zero;
        SampleTime origin = 0;
    };

    SampleTime analytic(SampleTime input) const;
    SampleTime input(SampleTime analytic) const;
    bool searched() const;
    OfdmBurstReader reader(SampleTime origin, bool member_zero) const;
    void search(std::span<const dsp::Complex> history, SampleTime history_start, bool ended);
    void readCandidates(std::span<const dsp::Complex> history, SampleTime history_start, bool ended,
                        std::vector<RxEvent>& events);
    bool weighHypotheses(std::span<const dsp::Complex> history, SampleTime history_start,
                         bool ended, std::vector<RxEvent>& events);
    void readBurst(OfdmBurstReader& burst, std::span<const dsp::Complex> history,
                   SampleTime history_start, bool ended, std::vector<RxEvent>& events);
    void emit(RxEvent event, std::vector<RxEvent>& events);

    ChirplessPlan plan_;
    sync::CfoPrior prior_;
    AnchorClock clock_;
    std::size_t delay_;
    std::shared_ptr<ReadLedger> ledger_;
    SampleTime searched_;                     // the search's verdicts reach this analytic sample
    std::vector<sync::LtsCandidate> found_;   // in the window, airtime order
    std::vector<StreamSpan> dropped_;         // chirp-found bursts
    std::size_t next_ = 0;                    // candidates before it were refused as descriptors
    std::optional<OfdmBurstReader> reading_;  // found_[next_] read as the descriptor
    Hypotheses lost_;                         // the earliest candidate, its descriptor refused
    std::optional<OfdmBurstReader> burst_;    // the burst, placed
    bool placed_ = false;
    bool span_taken_ = false;
    bool done_ = false;
};

}  // namespace ultra::rx
