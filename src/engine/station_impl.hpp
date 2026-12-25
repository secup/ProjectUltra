#pragma once

// StationCore's insides, shared by its two threadings (docs/design/engine.md). One control step
// serves both: Inline feeds it in the card's period, Threads from the receiver's queue. They
// differ only in how work reaches it, and in latency.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <thread>
#include <vector>

#include "audio/newest_slot.hpp"
#include "audio/playout.hpp"
#include "audio/recorder.hpp"
#include "audio/spsc_queue.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/burst_pump.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_reducers.hpp"
#include "engine/data_sender.hpp"
#include "engine/duty_meter.hpp"
#include "engine/frequency_watch.hpp"
#include "engine/frontend_events.hpp"
#include "engine/member_points.hpp"
#include "engine/received_items.hpp"
#include "engine/receiver_request.hpp"
#include "engine/render_ahead.hpp"
#include "engine/station_core.hpp"
#include "engine/station_items.hpp"
#include "engine/station_status.hpp"
#include "link/file_stream.hpp"
#include "link/queued_content.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/band_receiver.hpp"
#include "rx/channel_sense.hpp"
#include "session/call_control.hpp"
#include "tx/ofdm_render_cache.hpp"

namespace ultra::engine {

inline constexpr std::size_t kQueuedKeyDowns = 4;
inline constexpr SampleTime kReceiverStep = 1024;
// The VOX lead-in a key-down starts with under `keying`; 0 under PTT.
SampleTime leadInOf(const audio::KeyingTiming& keying);
// What a short call's chirp report may take past the call's end (session::maxReportLag): over the
// receiver's analytic delay, and under what answerLateness charges for the call's read.
inline constexpr SampleTime kAnalyticDelayBound = 2048;
// A wish for an Ident older than this no longer answers the command: the Ident stays owed.
inline constexpr SampleTime kIdentWish = samplesFromMs(60'000);

struct StationCore::Impl {
    explicit Impl(const StationSettings& s);

    // The control step, either threading.
    void startSession(SampleTime period);
    void controlStep(std::span<RxItem> items, SampleTime from, SampleTime take_until);
    // The duty meter (station_duty.cpp): a key-down's audio on the air, then the reading at `now`.
    void meterKeyDown(const audio::KeyDownReport& report);
    void readDuty(SampleTime now);
    std::optional<CallWait> callWait() const;
    void publishStatus();  // the frontend's snapshot, at the end of each control step
    void deliver(const rx::RxEvent& event, SampleTime at);
    void followAcceptance(SampleTime from);
    std::optional<sync::CfoPrior> shortChirpPrior(SampleTime from) const;
    // The data receiver's expectation from `from`, to the receiver side (with the first burst's
    // Short prior while it holds).
    void requestDataExpectation(SampleTime from, rx::FirstBurstId first = rx::kNoFirstBurst);
    void request(ReceiverRequest&& request);
    std::optional<Band> callBand() const;

    // The data path (station_data.cpp).
    void installSetups(SampleTime from, rx::FirstBurstId first = rx::kNoFirstBurst);
    void retireSides(const session::DataSetup& next);
    void installSender(const session::DataSetup& setup, SampleTime at);
    // The turn hand-over (station_turns.cpp).
    bool itemsForPeer() const;
    bool batchOver();
    void driveTurn(SampleTime from);
    void answerGrant(SampleTime from);
    void holdTurn(SampleTime from);
    void grantAgain();
    bool mayKeyBurst(SampleTime on_air) const;
    SampleTime grantedBurst() const;
    void abandonDial(SampleTime at, TransferEnd why = TransferEnd::LinkLost);
    void emitCallEvents(SampleTime at);
    bool deliverFirstBurst(const rx::RxEvent& event);
    void dropStaleData();
    void dropSender();
    void reportFailure(SampleTime at, TransferEnd why);
    void peerEndedTransfer(SampleTime at);
    void failTransfer(SampleTime at, TransferEnd why);
    void emitReceipts(SampleTime at);
    void deliverIdentified(SampleTime at);
    void emitIdentification(std::uint32_t before, SampleTime at);
    void identifyPrefix(DataOutcome& outcome, SampleTime at);
    void deliverData(const rx::RxEvent& event, SampleTime at);
    void noteBurst(const DataOutcome& outcome, SampleTime air);
    void deliverAck(const rx::AckEvent& event, std::uint32_t turn, SampleTime at);
    bool senderEnded(SampleTime at);
    void flushRequests();
    std::optional<RxItem> receiverApply(const ReceiverRequest& request);
    void reportControl(const session::ControlJobInfo& info, const audio::KeyDownReport& report);
    void reportData(const KeyedJob& job, const audio::KeyDownReport& report);
    void reportAck(const KeyedJob& job, const audio::KeyDownReport& report);
    void reportAsk(const audio::KeyDownReport& report);
    void repeatAck(SampleTime asked_at, SampleTime not_before);
    std::optional<audio::KeyDown> ackKeyDown(const AckJob& ack, SampleTime take_until) const;
    void submitData(SampleTime from, SampleTime take_until);
    std::optional<tx::TxJob> nextBurst(SampleTime from, SampleTime take_until);
    bool namesFirst(SampleTime next);
    void renderStep(SampleTime now);
    void checkLinkLost(SampleTime decided_through);
    void linkLost(SampleTime at);
    bool pastLinkLost(SampleTime air) const;
    void noteEvidence(SampleTime air);
    void hangUpCall(bool operator_command);
    bool leaveCall();
    void abortCall(std::uint32_t cut);
    void keyWishedIdent(SampleTime take_until);
    void tellIdentSettled(SampleTime at);
    session::CallClose lostCallClose();
    void releaseTeardown(const KeyedJob& job, const audio::KeyDownReport& report);
    void takeReports(SampleTime from);
    // A receiver's hang-up (station_close.cpp, docs/design/link.md Close).
    void enterClosing();
    void closingAnswered(const rx::AckEvent& event, std::uint32_t turn, SampleTime at);
    void endClosing();
    session::TurnKeeper& whoseTurn() { return closing ? closing_turns : calls->turns(); }
    void turnHeard();
    void closeEarly(SampleTime take_until);
    bool closingHeard(const session::Heard& heard);
    bool closingTurnWord(const wire::ControlFrame& frame, SampleTime end);
    bool deliverSignature(const rx::RxEvent& event,
                          const std::optional<wire::Signature>& signature);
    bool closingHolds(SampleTime decided_through);
    bool jobsLeft() const;
    void takeCommands();
    void noteControlCfo(const HeardChirp& frame);
    // A peer frame's chirp as rx measured it, in air time; and the bound of the prior a Short
    // chirp named from it is read at (station_receive.cpp).
    HeardChirp heardChirpOf(const rx::RxEvent& event) const;
    double namedPriorBound(const HeardChirp& frame, SampleTime samples) const;
    bool mayKey(SampleTime take_until) const;
    void submitJobs(SampleTime take_until);
    void senseChannel(std::span<const float> samples);
    void noteChannel(const RxItem& progress);
    bool mayUseAir(const session::ControlJobInfo& job);
    bool keysNow(SampleTime not_before, SampleTime end) const;
    audio::KeyDown keyDownAt(SampleTime not_before, SampleTime take_until,
                             std::optional<SampleTime> streamed = std::nullopt) const;
    SampleTime streamedStart(SampleTime decision, SampleTime ready);
    // The next streamed burst's render: a frame's bound (streamedFrameBound), the margin, the wait.
    RenderRoom renderRoom() const;
    // A streamed burst's key-down and its audio's start, its frames' render beginning at `from`
    // (the decision, or where a missed head replans it), within `room`; `late`: its schedule
    // passed the answer envelope and was held at the latest legal start.
    struct StreamPlan {
        audio::KeyDown key_down;
        SampleTime audio_start = 0;
        bool late = false;
    };
    StreamPlan streamPlan(const tx::TxJob& job, const tx::OfdmJobFeed& feed, SampleTime take_until,
                          SampleTime from, const RenderRoom& room);
    // A data burst's key-down: an OFDM burst streamed (BurstPump), any other rendered whole.
    audio::KeyDown dataKeyDown(const tx::TxJob& job, SampleTime take_until);
    void emit(StationEvent event);
    // The call trace (station_trace.cpp): each records nothing with the trace off or finished.
    void trace(CallTrace record);
    void traceFor(CallTrace record, std::uint32_t generation);
    void traceRetirement();
    void traceCancelled(std::uint32_t generation, std::uint32_t turn, SampleTime at);
    void traceBurst(const DataSender::SentBurst& burst, const audio::KeyDownReport& report,
                    std::uint32_t generation, std::uint32_t turn);
    void traceAck(const KeyedJob& job, const audio::KeyDownReport& report);
    void traceAnswer(std::uint32_t turn, SampleTime at, TraceDisposition disposition,
                     const rx::AckEvent& event);
    void traceReceived(const DataOutcome& outcome, SampleTime at);
    void traceRead(const MemberRead& read, std::uint32_t rx_burst, SampleTime at);
    void traceSpan(const KeyedJob& job, const audio::KeyDownReport& report);
    void traceLateAck(const rx::AckEvent& event, SampleTime at);
    bool command(Command given);  // frontend: queues it and wakes control
    bool nobodyHeard();
    void appendItem(const wire::Callsign& to, link::FileStream file);
    void dropQueued(const wire::Callsign& to);
    void dial(const wire::Callsign& to, std::uint32_t number, bool keep_open);
    SampleTime airOf(SampleTime stream) const { return stream - settings.keying.input_latency; }
    bool hears(SampleTime stream) const { return !playout.deaf(airOf(stream)); }

    // Inline: the whole period.
    bool periodInline(std::span<const float> heard, std::span<float> played);
    void receiveInline(SampleTime at, std::span<const float> heard);
    void hold(RxItem&& item, SampleTime end);
    // One receive step, either mode's: `samples` (the stream's next) through the frame and ACK
    // receivers; `step` then holds their events, then the ACKs, then the step's progress, each
    // stamped `at`. Only the receiving side (the period in Inline, the receiver thread) calls it.
    void receiveStep(std::span<const float> samples, SampleTime at);

    // Threads (station_threads.cpp).
    bool periodThreads(std::span<const float> heard, std::span<float> played);
    void receiverLoop();
    void controlLoop();
    void controlThreaded();
    void wakeControl();

    StationSettings settings;
    wire::StationHash me;
    audio::Playout playout;
    // The process's shared set (built here by the first station), which outlives every reader
    // that borrows one.
    const DataReducers& reducers = DataReducers::shared();
    rx::BandReceiver receiver;
    std::unique_ptr<session::CallControl> calls;  // built once the period size is known
    // The receiver side's, beside `receiver`: one a band (indexOf), so a call on either starts with
    // its history.
    std::array<rx::AckReceiver, kBands.size()> acks{rx::AckReceiver(Band::Wide),
                                                    rx::AckReceiver(Band::Narrow)};
    std::deque<KeyedJob> keyed;  // handed to Playout, not yet reported
    // The data path: the call's generation and its one side (M3 sends one way), the CFO of the
    // peer frame its setup rests on, the file queued for the next call, the ACKs to key, and the
    // air time of the peer's latest qualifying evidence.
    std::optional<std::uint32_t> data_generation;
    Band data_band = Band::Wide;  // that call's, kept while it closes behind a redial
    std::unique_ptr<DataSender> data_tx;
    // OFDM bursts' frames rendered alone and kept: a resend reuses its members, and the next
    // burst's new members and head render while this burst is on the air (station_render.cpp).
    tx::OfdmRenderCache render_cache;
    std::optional<BurstPump> burst_pump;  // the OFDM burst being streamed, until it is all out
    std::optional<RenderAhead> ahead;     // optional work after a whole burst is published
    // The longest frame render the last streamed burst measured (BurstPump::slowestRender): the
    // next burst is scheduled at it when it exceeds the declared frame_render_bound. The last
    // burst's, not the session's worst: a one-off stall costs one burst's lead.
    std::atomic<SampleTime> measured_render{0};
    std::size_t streamed_bursts = 0;  // the station's streamed bursts so far (RenderStall's count)
    std::unique_ptr<DataReceiver> data_rx;
    // The input stream sample data_rx was installed from: a DATA event that started before it
    // belongs to no call of this receiver (a late read of an older chirp) and changes no state.
    SampleTime data_rx_from = 0;
    // The chirp of the first burst that made this call, before data_rx_from, and that of another
    // caller's opened under the same offer: none of the call's.
    std::optional<SampleTime> first_burst_at;
    std::optional<SampleTime> foreign_burst_at;
    double data_cfo_hz = 0.0;
    // A later queue command can replace only the pending stream. The current dial owns
    // exactly the bytes it announced, through retries and short-to-long fallback.
    std::optional<link::FileStream> pending_file;
    std::deque<PeerQueue> queues;
    std::optional<Dialled> dialled;
    // The batch of a later turn than the call's first, frozen when that turn began: each attempt
    // of its grant sends it from its start.
    std::optional<link::PreparedBatch> turn_batch;
    std::uint16_t data_turn = 0;        // the transfer's turn
    std::uint16_t data_seq = 0;         // and its call's seq
    bool link_lost = false;             // the hang-up under way is the link-lost timer's
    std::uint8_t taken_attempt = 0;     // Granted: the attempt this station's batch was set up for
    SampleTime turn_decided = 0;        // everything on the air until then is decided
    SampleTime content_at = 0;          // the call's last content either way, or its start
    std::optional<SampleTime> poll_at;  // Holding behind an Empty: the next Grant with no items
    std::deque<AckJob> acks_due;
    // The answer to the call's first burst, until the caller goes on: it may ask for it again.
    std::optional<AckJob> first_burst_ack;
    SampleTime last_evidence = 0;
    // The sender took items and not all have a receipt, nor their failure been told.
    bool outcome_due = false;
    std::uint32_t data_dial = 0;  // the transfer's dial number; 0 for one this station receives
    wire::StationHash data_peer = wire::kNoStation;  // the transfer's, whatever session says now
    bool file_received = false;  // all announced bytes through a complete record
    std::optional<std::vector<link::DeliveredItem>> file_unidentified;
    bool data_heard = false;    // the receiver heard DATA of the call: a transfer is under way
    SampleTime peer_ready = 0;  // when the peer hears again, for the call's Disconnect
    // A hang-up while the call's DATA burst was committed and its end unreported: the Disconnect
    // waits for that burst's report (its generation and the call's announced deaf-afters).
    struct HeldTeardown {
        std::uint32_t generation;
        link::PeerTiming timing;
        SampleTime ack_samples;  // the held burst's ACK, as rendered (its rung's shape)
        SampleTime late_by;      // its answer's latest key past its end (DataSender::lateBy)
    };
    std::optional<HeldTeardown> held_teardown;
    std::optional<SampleTime> ident_wished_until;  // sendOwedIdent()'s, until it is queued
    bool ident_asked = false;                      // and until its IdentSettled
    FrequencyWatch watch;
    std::atomic<SampleTime> frequency_from{0};  // the frontend's last change of frequency
    bool call_anyway = false;                   // the operator's word on the call being placed
    std::uint32_t aborted_cut = 0;              // the last abort carried out (Playout::cut)
    // This station hung up where only the peer may start (station_close.cpp): session's call is
    // over, its side of the transfer stays for the peer's word, and its Disconnect is held.
    bool closing = false;
    std::uint16_t closing_seq = 0;  // the closing call's seq: its Disconnect's
    session::TurnKeeper closing_turns{session::DataRole::Receiver};  // whose turn it was
    std::optional<wire::Callsign> closing_peer;  // its peer's callsign, if known
    link::PeerTiming closing_timing{};
    SampleTime closing_until = 0;        // the peer surely gave up (air time; fixed at the hang-up)
    bool closing_between_polls = false;  // the turn's holder listens until its next Grant,
    std::optional<SampleTime> closed_early;          // and got the Disconnect then
    SampleTime empty_end = 0;                        // this station's latest Empty's, on the air
    std::optional<session::AwaitedAsk> closing_ask;  // the closing call still answers this frame 3
    // Recent control frames heard from a peer, what a data setup's CFO and a Short chirp this
    // station named are read at.
    std::deque<HeardChirp> control_cfo;
    // The next DATA burst this station named Short (the call's setup for the first, each ACK
    // keyed for the next): the prior its chirp is read at, until an ACK names it no more.
    std::optional<sync::CfoPrior> named_data_short;
    std::uint32_t ack_turn = 0;              // reported DATA bursts, including retired ones
    std::optional<std::uint32_t> open_turn;  // the window whose event control waits for
    // The station's own turn runs to its last data burst's announced end (KeyDownReport::
    // planned_end): a burst stopped early leaves its air silent to there, and nothing else of
    // ours keys in it (tx.md, The safe stop).
    SampleTime turn_held_until = 0;
    std::uint32_t rx_ack_turn = 0;     // the receiver side's: the window it holds
    Band rx_ack_band = Band::Wide;     // and its band: the other's receiver answers nothing
    bool rx_in_call = false;           // the receiver side's: the last request had a call's band
    bool reapply_acceptance = false;   // the receiver holds a data expectation control dropped
    SampleTime step_from = 0;          // the control step's `from`
    ReceivedItems received;            // control -> frontend, each with its FileReceived
    AcceptanceRequest applied{};       // the acceptance last handed to the receiver
    std::optional<Band> applied_band;  // and the band it was to follow
    SampleTime period_size = 0;        // the first period's; every period has it
    SampleTime render_allowance = 0;   // renderAllowance at that period

    audio::SpscQueue<Command> commands{64};  // frontend -> control
    FrontendEvents events_out{4096};         // control -> frontend
    // The call trace: control -> frontend, when settings.trace_capacity is not 0.
    std::unique_ptr<audio::SpscQueue<CallTrace>> traces;
    std::atomic<bool> trace_overflowed{false};
    bool trace_finished = false;
    std::atomic<SampleTime> card_now{0};  // samples the card has delivered
    std::vector<RxItem> items;            // control's batch

    // The receive step's, touched only by the receiving side.
    std::vector<rx::RxEvent> fresh;
    std::vector<rx::AckEvent> fresh_acks;
    std::vector<rx::AckEvent> stale_acks;  // an ended call's, on the other band
    std::vector<RxItem> step;
    audio::NewestSlot<MemberPoints> constellation;  // receiver -> frontend
    std::optional<rx::ChannelSense> sense;          // while listen_first
    SampleTime sensed_from = 0;                     // what it heard before was another frequency
    SampleTime rx_consumed = 0;  // the stream position of the receiver's next sample

    // Inline.
    std::vector<float> masked;
    std::deque<RxItem> held;  // waiting for their `at`

    // Threads.
    audio::SpscQueue<float> heard_ring{
        static_cast<std::size_t>(samplesFromMs(10'000))};  // callback -> receiver
    audio::SpscQueue<RxItem> rx_out{1024};                 // receiver -> control
    audio::SpscQueue<ReceiverRequest> requests_out{64};    // control -> receiver
    std::deque<ReceiverRequest> requests_waiting;          // control's, while requests_out is full
    std::atomic<SampleTime> first_period{0};               // set by the first callback
    std::atomic<SampleTime> heard_written{0};              // samples into heard_ring
    // After a sample heard_ring had no room for, nothing more goes in: the receiver never sees a
    // gap inside its stream. A fault the frontend shows (droppedSamples).
    bool overflowed = false;                // the callback's
    std::atomic<std::uint64_t> dropped{0};  // samples heard_ring had no room for
    // Key-downs whose audio ran out before its end (KeyDownReport::first_missing): a render that
    // missed its deadline without stopping. A streamed burst stops instead; any is a fault.
    std::atomic<std::uint64_t> underruns{0};
    std::unique_ptr<audio::Recorder> recorder;  // StationSettings::record_to
    StatusKeeper shown;                         // what the frontend shows (station_status.cpp)
    bool receiving = false;                     // the last progress item's
    // The transmitter's duty (station_duty.cpp): every key-down's audio, the reading the frontend
    // shows, and whether the limit's warning stands.
    DutyMeter duty_meter;
    std::atomic<double> duty_now{0.0};
    bool duty_over = false;
    std::atomic<std::uint64_t> rx_wake{0};        // the receiver's work counter
    std::atomic<std::uint64_t> wake{0};           // control's work counter
    std::atomic<SampleTime> control_through{0};   // stream control has taken all results of
    std::atomic<SampleTime> control_card{0};      // the card position of control's last step
    std::atomic<std::uint64_t> commands_sent{0};  // commands queued by the frontend
    std::atomic<std::uint64_t> commands_done{0};  // commands control has carried out
    std::atomic<bool> jobs_left{false};           // session held a job after control's last step
    // std::thread and a flag, not jthread: Apple's libc++ has no jthread.
    std::atomic<bool> stopping{false};
    std::thread receiver_thread;
    std::thread control_thread;
};

// The most a short-call station's chirp detector may lag a signature (session::maxReportLag of
// the call's length): rx's bound, none while short calls are off (it costs the detector work).
std::optional<SampleTime> shortCallReportLag(const StationSettings& settings, Band band);
// The longest the receiver takes from the last sample of a frame this station answers to its
// decision: rx::frameDecisionLag over the control and short-call frames and a full window of each
// robust rung, on the worse band the station listens on. An OFDM read has no tail past its frame.
SampleTime answeredFrameLag(const StationSettings& settings);
// The turn's holder grants an idle peer the turn again after this, no content sent for `idle`.
SampleTime pollAfter(SampleTime idle);
std::vector<rx::RobustShape> controlShapes();
std::vector<rx::RobustShape> shortCallShapes();
// Only a control decode on the call waveform can reach closing or session state.
std::optional<wire::ControlFrame> decodedControl(const rx::RxEvent& event);

}  // namespace ultra::engine
