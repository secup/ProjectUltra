#pragma once

// The robust receiver: finds every dual chirp in the received stream and decodes the frame after
// it as each frame shape it expects, shortest first (docs/design/rx.md). It keeps the analytic
// signal of the last chirp and the longest frame, so its memory is bounded whatever the stream's
// length, and the events do not depend on how the stream is cut into pushes.

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "dsp/analytic.hpp"
#include "fec/codec.hpp"
#include "phy/robust.hpp"
#include "rx/acceptance.hpp"
#include "rx/chirpless_burst.hpp"
#include "rx/copy_combiner.hpp"
#include "rx/decode_work.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/read_budget.hpp"
#include "rx/rx_event.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "sync/clock_tracker.hpp"

namespace ultra::rx {

struct AckEvent;

// Bits a station knows of an expected frame before decoding it, for one code: the block as
// fec decodes it (whitened content, then the CRC), MSB-first; a mask bit of 1 marks a known bit.
// A caller awaiting its ConnectAck knows 248 of its 320 bits. Pinned bits are certain, so the
// acceptance tests only the free ones: its check (wire's CRC) must lie among them. A block known
// in full leaves it nothing to refuse, and would pass any frame of its size, of either modulation
// or a stale one: the receiver drops it, and decodes such a frame free.
struct KnownBlock {
    // Hypothesis allows another frame of this code. Required means every acceptable frame
    // of this single-pass turbo control code shares the pins. Each reading, including a
    // join, then has one constrained decode. Signatures and DATA always keep both paths.
    enum class Scope : std::uint8_t { Hypothesis, Required };

    fec::CodeSpec code{};
    std::vector<std::uint8_t> values;  // fec::infoBytes(code) bytes
    std::vector<std::uint8_t> mask;    // fec::infoBytes(code) bytes
    Scope scope = Scope::Hypothesis;
};

// A frame the receiver may meet after a chirp: its modulation and code.
struct RobustShape {
    Modulation modulation;
    fec::CodeSpec code;
};

// A burst: one chirp, then up to `members` frames of one shape back to back, each with its own
// DPSK reference (tx's burst job). Member k starts k member lengths after the chirp's end, on the
// sender's clock.
struct BurstExpectation {
    RobustShape member;       // one of the receiver's shapes
    std::size_t members = 0;  // the most the sender may send: link's window
};

// What a station expects from a frame: the acceptance it must pass, what it knows of it (at most
// one KnownBlock per code), and whether a chirp may head a burst.
struct Expectation {
    Acceptance accepts;
    std::vector<KnownBlock> known;
    std::optional<BurstExpectation> burst{};  // headed by an UpDown chirp
    // Headed by a DownUp chirp (link's mark: the sender's rung epoch); a DownUp chirp without one
    // is a lone frame.
    std::optional<BurstExpectation> down_up_burst{};
    // Bursts a chirp of either order may head although its mark names another: the sender steps
    // down on its own after unheard turns (docs/design/link.md). Each robust data shape the call
    // may send, with the sender's window at that rung. A first frame decoded as one's shape opens
    // that burst; one nothing decodes stays the named burst's.
    std::vector<BurstExpectation> other_bursts{};
    // A matching chirp may head a control frame or an OFDM burst.
    // An accepted control frame cancels the provisional descriptor and all members.
    std::optional<OfdmBurstExpectation> ofdm_burst{};
    // The station's time to read (rx.md, Read budget), robust frames and OFDM members alike;
    // none: every read runs.
    std::optional<ReadBudget> read_budget{};
    // The station named a short chirp for the frame (docs/design/sync.md, Short chirps): one that
    // starts under this expectation heads a frame too, read at this CFO prior and its bound unless
    // its own are tighter. Full chirps are read always. Only on a receiver built with a short one.
    std::optional<sync::CfoPrior> short_chirp{};
    std::optional<std::vector<fec::CodeSpec>> controls{};  // all `accepts` can take; none: any
};

class RobustReceiver {
   public:
    // shapes: every frame a chirp may carry (codes isValid, air bits whole symbols). accepts: the
    // acceptance of every frame until setExpectation says otherwise. max_report_lag: a station that
    // answers a short call reports a chirp within it (session::maxReportLag over the shortest
    // call, which the engine computes), at 2.2 times the matched filters' work per sample
    // (sync.md); it must be reachable (sync::ChirpDetector::reportLagWithin). Without it, the
    // detector keeps its default lag. short_chirp: the band's short chirp (sync::chirpOf(band,
    // Short)), found under expectations that name it; none: full chirps only.
    RobustReceiver(const sync::ChirpGeometry& geometry, std::span<const RobustShape> shapes,
                   Acceptance accepts, std::optional<SampleTime> max_report_lag = std::nullopt,
                   std::optional<sync::ChirpGeometry> short_chirp = std::nullopt);

    // How long after a chirp's start the detectors report it, either length: within
    // max_report_lag, if given.
    SampleTime chirpReportLag() const { return detection_span_; }

    // A decoded tone ACK holds its own span as a decoded frame does. Supply the verdict before
    // pushing the audio that completes it. Chirps already found but still pending see the hold.
    void noteAck(const AckEvent& event);

    // Frames whose chirp starts at or after stream sample `from` are judged by `expected`. A frame
    // whose first shape was already tried or put off keeps the expectation it was tried with: set
    // it before the frame can arrive (a station sets its reply's when it sends). A shape with a
    // known block's code is decoded with those bits pinned first. By default a refusal gets a free
    // decode (a crossed Connect where a ConnectAck is awaited). Under a burst expectation, a chirp
    // whose frame decodes as the burst's shape, or as no shape (a lost first member), is followed
    // by its later members, each read as the burst's shape at its place and reported in turn with
    // its index; one that decodes as another shape (a control frame) has none. An OFDM burst
    // expectation with a reply window also searches the window for a chirpless burst, at the path's
    // CFO (rx.md, OFDM bursts without the anchor); a window it replaces whose burst no frame has
    // placed is dropped. With no CFO on the path yet (no chirp), there is no search.
    void setExpectation(Expectation expected, SampleTime from);
    // The peer's next frame named Short at `prior` from stream sample `from` (none: not named),
    // under the acceptance in force there until the next; a span already passed changes nothing.
    // Naming ends no exchange: no new epoch, so receptions refused before it still join their
    // copies (a resend after an ACK naming Short joins its first). A short chirp found from `from`
    // and not yet read is read at the new prior, or dropped without one, as under setExpectation.
    void nameShortChirp(std::optional<sync::CfoPrior> prior, SampleTime from);
    // chirplessEligible (below) at this receiver's tracker for `expected`'s path; false when it
    // has none. Only for the thread that owns the receiver: another thread judges the snapshot
    // on the burst's last event (RxEvent::path_cfo).
    bool chirplessEligible(const Expectation& expected) const;
    // Every frame whose chirp starts before this stream sample has had its event: a frame expected
    // to start by then with no event is missing, not late. Never decreases. A reply window being
    // searched holds it before the window, its burst (once found) at the burst's start.
    SampleTime decidedThrough() const;
    // A robust frame accepted as a shape whose last symbol ends at stream sample e has its event by
    // the push that takes the stream to e + its read's tail (phy::RobustReader::tailSamples, 0
    // unless the read searches) + decisionLag(): the analytic filter's delay, one decision step,
    // and a sample for the fractional start. One read behind a control frame (rx.md, one ledger)
    // waits for that control's end and tail instead. A refused frame's FrameFailed comes only once
    // its longest shape has been tried, and whether a frame is missing is decidedThrough()'s to
    // say. Stream samples only; the decode's CPU time is the caller's. OFDM decisions also wait for
    // the chirp report and the last possible control shape, and after a lost descriptor for the
    // longest robust DATA shape the expectation lists (a burst headed in the OFDM order by a sender
    // that stepped down across the boundary); with the chirp's own frame refused there too, until a
    // member of either burst decodes, for the members of the robust burst its order names (its last
    // `last` event then by that burst's E + closureLag, below).
    SampleTime decisionLag() const;
    // Every chirp found ends in exactly one event marked `last`, a burst nothing decoded included;
    // a chirp inside a decoded frame (its own payload) ends in none. A burst of `burst`'s geometry
    // whose chirp starts at stream sample s (its evidence.start) ends its last place at
    // E = s + (chirp + members x member span) x its evidence.clock_ratio; its `last` event comes
    // by the push that takes the stream to E + closureLag(burst). That covers the first frame
    // tried as every shape (a longer one than the burst included), the chirp's report, the chirp's
    // own stretch on the card's clock (rx lays members from its nominal span: up to 29 samples on
    // the wide chirp at 500 ppm), the rounding of a place and the widest read's tail; the decode's
    // CPU time and the caller's push cadence are the caller's.
    SampleTime closureLag(const BurstExpectation& burst) const;

    // The next received audio. Appends an event for each frame whose last shape has arrived.
    void push(std::span<const float> audio, std::vector<RxEvent>& events);

    // The stream has ended (a recording's last sample): decides every frame on what arrived, the
    // symbols that did not counting as no evidence.
    void finish(std::vector<RxEvent>& events);
    // The robust decoding the last push or finish ran, every frame's (its events' or one still
    // waiting for its longer shapes).
    const DecodeWork& work() const { return work_; }

    // A new session, whose peer's frames start at or after stream sample `from` (the chirp of the
    // frame that made it): its peer's sound card is another, so the drift model starts again, and
    // no burst whose chirp starts before `from` teaches it, wherever that burst is when the call
    // comes (still being read, or found later). Its frames join no reception refused before it: the
    // acceptance in force opens a fresh epoch at `from`, so a call renewed under an unchanged
    // acceptance starts clean too. `first`: the new caller's burst that made the call
    // (RxEvent::first_burst), whose failed members then join its resend.
    void newSession(SampleTime from, FirstBurstId first = kNoFirstBurst);
    // Receiver samples per sender sample, the session's drift model (sync::ClockTracker) as the
    // decoded burst members taught it: a frame's symbols are read at 1024 times it, and a burst's
    // members are placed by it, never re-timed one by one. 1 until it is significant.
    double clockRatio() const { return clock_.ratio(); }

    // The analytic samples held: at most two of the longest chirp-and-frame (or burst) spans.
    std::size_t bufferedSamples() const { return history_.size(); }
    // Refused receptions held for later copies. A frame that decodes withdraws those its codeword
    // proves its copies (provenSameCodeword); the rest wait for their epoch's capacity or their
    // age.
    std::size_t heldReceptions() const { return combiner_.size(); }
    // The OFDM frames whose channel evidence the call's pool holds (prior_pool.hpp).
    // The latest path's.
    std::size_t channelEvidenceFrames() const { return pools_.evidenceFrames(); }
    // The pass loop's workspace, each buffer's capacity in soft bits (robust_decode.cpp): reserved
    // at construction for the largest frame whose passes run, so no decode allocates.
    std::array<std::size_t, 5> demapCapacities() const;

    // The receiver decides at the end of every step of the stream, counted from its first sample,
    // so its events do not depend on how the stream is cut into pushes.
    static constexpr SampleTime kStepSamples = 1024;

   private:
    struct Candidate {
        // Its chirp: a short one's CFO is the prior it is read at (Expectation::short_chirp).
        sync::ChirpDetection chirp;
        sync::ChirpLength length = sync::ChirpLength::Full;
        // How far its frames' CFO may lie from chirp.cfo_hz: the full chirp's phantom bound, or
        // the prior's (or the short chirp's own) bound.
        double cfo_span_hz = 0.0;
        // The detector's own CFO reading: a short chirp's read returns to it when a new
        // expectation's prior is looser than its phantom bound (readShortAt).
        double own_cfo_hz = 0.0;
        Expectation expected;
        std::size_t epoch = 0;       // which expectation: refused readings join only within one
        std::size_t next_shape = 0;  // shapes before it were tried and refused, but for these
        std::vector<std::size_t> postponed{};  // until the controls are read (postpones)
        // The refused attempt it is reported as: the named burst's shape, else the likeliest.
        std::optional<RxEvent> best;
        std::vector<ShapeReading> tried{};  // the readings of every shape refused so far
        std::vector<std::size_t> held;      // its refused readings, held provisionally
        bool first_decided = false;         // the chirp's own frame has had its event
        // A frame decoded at the named burst's member shape: the burst was that shape on the air.
        bool burst_proven = false;
        // Capture significance with the ratio even if a later expectation arms the burst.
        bool clock_significant = false;
        std::size_t next_member = 1;    // later members before it have been read
        std::size_t members = 1;        // its frames: more once its first reads as a burst's
        std::size_t burst_members = 1;  // the most its expectation allows (1: no burst)
        std::size_t member_shape = 0;   // the burst's shape in shapes_, under a burst expectation
        std::vector<RxEvent> ahead{};   // members read while the first frame awaits a longer shape
        std::vector<std::size_t> member_held{};  // the refused member readings not yet final
        double clock_ratio = 1.0;                // the drift model's when its chirp was found
        double clock_span = sync::ClockTracker::kMaxPlausibleSlope;  // and its ratioSpan()
        std::vector<sync::ClockPoint> timed{};                       // its decoded members' places
        std::optional<OfdmBurstReader> ofdm{};
        bool span_settled = false;  // its burst's span is its own (settleSpan)
        // Every read's time, with a read budget (rx.md); it limits them once an anchor was armed.
        std::shared_ptr<ReadLedger> ledger{};
        bool ledger_limits = false;
        // The descriptor lost and the chirp's own frame refused as every robust DATA shape: the
        // robust burst its order names is read on beside the anchor's (holdRobustHypothesis).
        bool robust_hypothesis = false;
        std::vector<RxEvent> robust_ahead{};  // its members read so far, their holds member_held
    };
    struct Occupied {  // a decoded frame on the air: its chirp's start to its last symbol's end
        SampleTime start;
        SampleTime end;
    };
    struct ScheduledAcceptance {
        SampleTime from;
        Expectation expected;
        std::size_t epoch;  // counts setExpectation calls
        std::shared_ptr<OfdmBurstDecoder> ofdm{};
    };

    std::shared_ptr<PriorPool> priorPool(const Expectation& expected);
    void takeChirps();
    void armBurst(Candidate& candidate, const std::shared_ptr<OfdmBurstDecoder>& decoder) const;
    bool readableUnderAnchor(const Candidate& candidate, const RobustShape& shape) const;
    void readOfdm(Candidate& candidate, bool ended);
    void decideBurst(Candidate& candidate);
    bool advanceOfdm(Candidate& candidate, std::vector<RxEvent>& events);
    void holdRobustHypothesis(Candidate& candidate) const;
    bool weighHypotheses(Candidate& candidate, bool ended, std::vector<RxEvent>& events);
    void dropRobustHypothesis(Candidate& candidate);
    bool insideDecodedFrame(SampleTime start) const;
    const ScheduledAcceptance& acceptanceAt(SampleTime start) const;
    SampleTime undetectedFrom() const;  // the earliest start of a chirp not yet reported
    bool advance(Candidate& candidate, bool ended, std::vector<RxEvent>& events);
    bool advanceClosing(Candidate& candidate, bool ended, std::vector<RxEvent>& events);
    bool advanceFirst(Candidate& candidate, bool ended, std::vector<RxEvent>& events);
    void tryFirstShape(Candidate& candidate, std::size_t tried, std::vector<RxEvent>& events);
    bool tryPostponed(Candidate& candidate, std::vector<RxEvent>& events);
    bool advanceMembers(Candidate& candidate, bool ended, std::vector<RxEvent>& events);
    bool readAhead(Candidate& candidate, bool ended, std::vector<RxEvent>& events);
    std::optional<RxEvent> readMember(Candidate& candidate, bool ended);
    void releaseAhead(Candidate& candidate, std::vector<RxEvent>& events);
    static void reportFirstFailed(Candidate& candidate, std::vector<RxEvent>& events);
    static const std::optional<BurstExpectation>& namedBurst(const Candidate& candidate);
    void expectBurst(Candidate& candidate) const;
    void openBurst(Candidate& candidate, const RxEvent* decoded);
    // Every burst the expectation names or lists is of a shape this receiver reads.
    bool burstsAreShapes(const Expectation& expected) const;
    std::optional<BurstExpectation> burstShaped(const Candidate& candidate,
                                                const RobustShape& shape) const;
    void timeMember(Candidate& candidate, const RxEvent& decoded, std::size_t member);
    void selectKnown(const Candidate& candidate, std::size_t shape);
    RxEvent attempt(Candidate& candidate, std::size_t shape, std::size_t member);
    RxEvent tryShape(Candidate& candidate, std::size_t shape, std::size_t member);
    void releaseCopies(std::size_t epoch, std::size_t shape, std::span<const std::uint8_t> info);
    RxEvent decodeAt(const Candidate& candidate, std::size_t shape, phy::ResidualCfo residual,
                     std::size_t member);
    std::optional<RxEvent> join(const Candidate& candidate, std::size_t shape,
                                const phy::SoftSymbols& symbols, std::span<const float> llrs,
                                const RxEvent& refused);
    // One hypothesis's known bits, first decode (on llrs_) and LLRs for the next pass.
    struct DecodeChain {
        fec::KnownBits known{};
        fec::DecodeOutcome first{};
        std::span<float> posterior;
    };
    void reserveDemapping();
    void armChirpless(const std::shared_ptr<OfdmBurstDecoder>& decoder, const Expectation& expected,
                      SampleTime from);
    // Who reads a span a chirp armed as an OFDM burst and a reply window may both claim.
    enum class SpanOwner : unsigned char { Undecided, Chirp, Window };
    SpanOwner settleSpan(Candidate& candidate);
    static StreamSpan chirpSpan(const Candidate& candidate);
    void advanceChirpless(bool ended, std::vector<RxEvent>& events);
    std::size_t passesOf(std::size_t shape) const;
    void startAllowance(const Candidate& candidate, std::size_t shape, std::size_t member);
    SampleTime readyAt(const Candidate& candidate, std::size_t shape, std::size_t member) const;
    Reservation controlReads(const Candidate& candidate, std::size_t from) const;
    bool postpones(const Candidate& candidate, std::size_t shape) const;
    SampleTime worstWork(std::size_t shape, const RobustReadCosts& costs) const;
    fec::DecodeOutcome decodeBlock(std::size_t shape, phy::Rereader& rereader,
                                   std::span<std::uint8_t> info);
    fec::DecodeOutcome decodeAgain(std::size_t shape, phy::Rereader& rereader,
                                   const DecodeChain& chain, std::size_t passes,
                                   std::span<std::uint8_t> info);
    FrameEvidence measure(const Candidate& candidate, const phy::FrameQuality& quality, double end,
                          double information);
    double frameFirst(const Candidate& candidate) const;                       // in history_
    double memberFirst(const Candidate& candidate, std::size_t member) const;  // in history_
    phy::RobustFrameRead frameRead(const Candidate& candidate, std::size_t member,
                                   phy::ResidualCfo residual) const;
    // The samples past member `member`'s frame a read of it as `shape` takes (its tail).
    double readTail(const Candidate& candidate, std::size_t shape, std::size_t member) const;
    double widestTail(const BurstExpectation& burst) const;
    SampleTime closureLag(const BurstExpectation& burst, sync::ChirpLength length) const;
    const sync::ChirpGeometry& geometryOf(sync::ChirpLength length) const;
    SampleTime reportLagOf(sync::ChirpLength length) const;  // that length's detector's
    void takeChirp(const sync::ChirpDetection& chirp, sync::ChirpLength length);
    // A short chirp's candidate read under `expected`: false where it does not name the short
    // chirp; else its CFO and span the tighter of the prior and its own reading.
    bool readShortAt(Candidate& candidate, const Expectation& expected) const;
    SampleTime memberSpan(const Candidate& candidate) const;  // a member's samples, as heard
    SampleTime historyEnd() const;
    void trimHistory();

    sync::ChirpGeometry geometry_;
    std::optional<sync::ChirpGeometry> short_geometry_;
    PathPools pools_;                               // the call's prior evidence on its OFDM paths
    std::vector<RobustShape> shapes_;               // shortest on the air first
    std::vector<fec::Codec> codecs_;                // one per shape
    const Acceptance* accepts_ = nullptr;           // the candidate being tried's acceptance
    const KnownBlock* known_ = nullptr;             // and what it knows of the shape tried
    std::vector<ScheduledAcceptance> acceptances_;  // ascending from, the first from the start
    std::size_t next_epoch_ = 1;
    sync::ChirpDetector detector_;
    std::optional<sync::ChirpDetector> short_detector_;
    dsp::AnalyticFilter analytic_;
    std::vector<std::unique_ptr<phy::RobustReader>> readers_;  // one per shape
    CopyCombiner combiner_;
    sync::ClockTracker clock_;
    SampleTime session_from_ = std::numeric_limits<SampleTime>::min();  // newSession's `from`
    std::vector<float> reference_;          // a decoded member as phy modulates it, for its timing
    SampleTime keep_;                       // the history a new chirp may need
    SampleTime detection_span_;             // a chirp's start to its report, at most
    std::shared_ptr<FormatCache> formats_;  // every expectation's rung tables and codes, built once
    std::vector<dsp::Complex> history_;     // analytic samples, the first at history_start_
    SampleTime history_start_ = 0;
    std::vector<Candidate> candidates_;
    std::vector<ChirplessBurst> chirpless_;  // reply windows being searched or read
    std::vector<Occupied> occupied_;         // decoded frames a later chirp may still lie inside
    std::vector<sync::ChirpDetection> found_;
    std::vector<sync::ChirpDetection> short_found_;
    std::vector<dsp::Complex> block_;
    std::vector<float> llrs_;  // the frame's soft bits as read: every decode's first pass
    // The pass loop's workspace (reserveDemapping): the free and the pinned chain's a-posteriori
    // LLRs, a pass's soft bits and the next's; the joined receptions' passes.
    std::vector<float> posterior_;
    std::vector<float> pinned_posterior_;
    std::vector<float> input_;
    std::vector<float> next_input_;
    phy::SymbolReread joined_reread_{0};
    std::optional<std::size_t> copies_epoch_{};  // a first reading's: where to seek its copies
    bool no_copies_ = false;                     // sought, none held
    SampleTime pass_reserve_ = 0;                // what later passes leave free
    phy::FrameQuality quality_{};                // the last frame demodulated (decodeAt)
    DecodeWork work_{};                          // the current push's or finish's (work())
    FrameAllowance allowance_;  // the frame being tried's (startAllowance), at costs_
    RobustReadCosts costs_{};
};

// Whether a burst under `expected` may come without its anchor (the ACK's anchor_optional,
// link.md, The anchor): an OFDM burst expectation with a reply window, on the wide geometry (the
// only one the cost study measured), with `path_cfo`'s bound at the window's last start within
// sync::kChirplessPriorBoundHz. `path_cfo` must be the tracker of `expected`'s path (the call's
// last burst's RxEvent::path_cfo). The rung's own floor is the sender's (link.md).
bool chirplessEligible(const Expectation& expected, const sync::CfoTracker& path_cfo);

}  // namespace ultra::rx
