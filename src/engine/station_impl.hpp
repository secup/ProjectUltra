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

#include "audio/playout.hpp"
#include "audio/spsc_queue.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/burst_pump.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_reducers.hpp"
#include "engine/data_sender.hpp"
#include "engine/duty_meter.hpp"
#include "engine/frontend_events.hpp"
#include "engine/render_ahead.hpp"
#include "engine/station_core.hpp"
#include "link/file_stream.hpp"
#include "link/queued_content.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/robust_receiver.hpp"
#include "session/call_control.hpp"
#include "tx/ofdm_render_cache.hpp"

namespace ultra::engine {

inline constexpr std::size_t kQueuedKeyDowns = 4;
inline constexpr SampleTime kReceiverStep = 1024;
// The VOX lead-in a key-down starts with under `keying`; 0 under PTT.
SampleTime leadInOf(const audio::KeyingTiming& keying);
// A bound on the receiver's analytic filter delay, until rx publishes its decision lag as a
// constant.
inline constexpr SampleTime kAnalyticDelayBound = 2048;
// Link lost (docs/design/link.md): 180 s, v1's bound, with nothing of the call from the peer.
inline constexpr SampleTime kLinkLostSamples = samplesFromMs(180'000);

// A receiver result for control: a frame's event, or the receiver's progress after a push (air
// time) and the stream it has consumed. `at` is when control may see it, in period-END
// coordinates: Inline stamps it the decode bound after its period's end, and the callback that
// starts at t (its input period [t, t + P) already buffered, the card's contract) delivers what
// is stamped at or before t + P. Control then decides at that callback's start, t.
struct RxItem {
    std::optional<rx::RxEvent> event;
    std::optional<rx::AckEvent> ack;  // an ACK window's outcome
    SampleTime decided_through = 0;
    SampleTime at = 0;
    // The progress item's alone: queued after its push's events, it proves they all reached
    // control.
    SampleTime consumed = 0;
    // The ACK event's: the turn of the window it answers (the window the receiver side held when
    // it came, or a window installed too late, as a miss).
    std::uint32_t ack_turn = 0;
    // The progress item's: its push's decode work (rx::RobustReceiver::work).
    rx::DecodeWork work{};
};

// What session accepts now, for the receiver thread to apply at its next push.
struct AcceptanceRequest {
    session::Acceptance kind = session::Acceptance::None;
    wire::StationHash peer = wire::kNoStation;
    SampleTime from = 0;         // the stream sample from which it holds
    std::uint16_t call_seq = 0;  // FromPeer: the call's seq, with the peer its identity
    // The short call's frame awaited, at its code (session::CallControl::acceptanceCode).
    std::optional<wire::ControlCode> short_code = std::nullopt;
    // The short call's signatures awaited (session::SignatureCheck): a call to this station, and
    // the callee whose answer is awaited (kNoStation: none).
    bool signature_calls = false;
    wire::StationHash answer_from = wire::kNoStation;
    session::CallKeys keys{};  // the station's and its call's (session::CallControl::keys)
};

// Anything else control asks of the receiver side, applied in order before its next push: a call's
// data expectation (from a stream sample) or an ACK window.
struct ReceiverRequest {
    enum class Kind : std::uint8_t { Acceptance, Expectation, AckWindow };
    Kind kind = Kind::Acceptance;
    AcceptanceRequest acceptance{};
    rx::Expectation expectation{};
    SampleTime from = 0;
    rx::AckWindow window{};
    std::uint32_t turn = 0;  // the window's: its one event answers this turn alone
};

// A key-down handed to Playout, in order: whose report it is. A data or ACK key-down of another
// generation than the call's drains without effect.
struct KeyedJob {
    enum class Kind : std::uint8_t { Control, Data, Ack };
    Kind kind = Kind::Control;
    std::uint32_t generation = 0;
    // An ACK's, for the call trace: the word keyed and the burst it answers.
    wire::AckWord word{};
    std::uint32_t rx_burst = 0;
    std::optional<session::ControlJobInfo> control = std::nullopt;  // a control job's kind, code
    std::uint32_t data_frames = 0;  // a data job's DATA frames (its descriptor apart)
    RungCode rung = kNoRung;        // a data job's rung
    // Only a traced DATA job that outlives its sender needs a copy of the plan.
    std::optional<DataSender::SentBurst> retired = std::nullopt;
};

// Whether two acceptances are the same session's: the kind and peer, and while FromPeer the
// call's seq too (a renewed call keeps both of the others).
bool sameAcceptance(const AcceptanceRequest& a, const AcceptanceRequest& b);

// An operator command, carried out in the order given.
struct Command {
    enum class Kind : std::uint8_t { Call, HangUp, TakeCalls, RefuseCalls, SendFile, QueueItem };
    Kind kind = Kind::HangUp;
    wire::Callsign to{};    // Call or QueueItem
    link::FileStream file;  // prepared content
};

struct PeerQueue {
    wire::Callsign peer;
    link::ContentQueue items;
};

// A held Disconnect's time until the engine sets it: never, in any call's span. Jobs queued
// behind it wait too.
inline constexpr SampleTime kHeldJob = std::numeric_limits<SampleTime>::max() / 4;

struct StationCore::Impl {
    explicit Impl(const StationSettings& s);

    // The control step, either threading.
    void startSession(SampleTime period);
    void controlStep(std::span<RxItem> items, SampleTime from, SampleTime take_until);
    // The duty meter (station_duty.cpp): a key-down's audio on the air, then the reading at `now`.
    void meterKeyDown(const audio::KeyDownReport& report);
    void readDuty(SampleTime now);
    void deliver(const rx::RxEvent& event, SampleTime at);
    void followAcceptance(SampleTime from);
    void request(ReceiverRequest&& request);

    // The data path (station_data.cpp).
    void installSetups(SampleTime from);
    void installSender(const session::DataSetup& setup);
    void dropStaleData();
    void peerEndedTransfer(SampleTime at);
    void failTransfer(SampleTime at, TransferEnd why);
    void emitReceipts(SampleTime at);
    void deliverIdentified(SampleTime at);
    void emitIdentification(std::uint32_t before, SampleTime at);
    void identifyPrefix(DataOutcome& outcome, SampleTime at);
    void deliverData(const rx::RxEvent& event, SampleTime at);
    void deliverAck(const rx::AckEvent& event, std::uint32_t turn, SampleTime at);
    bool senderEnded(SampleTime at);
    void flushFiles(SampleTime at);
    void flushRequests();
    std::optional<RxItem> receiverApply(const ReceiverRequest& request);
    void reportData(const KeyedJob& job, const audio::KeyDownReport& report, SampleTime from);
    void reportAck(const KeyedJob& job, const audio::KeyDownReport& report);
    void submitData(SampleTime from, SampleTime take_until);
    void renderStep(SampleTime now);
    void checkLinkLost(SampleTime decided_through);
    void linkLost(SampleTime at);
    bool pastLinkLost(SampleTime air) const;
    void noteEvidence(SampleTime air);
    void hangUpCall(bool operator_command);
    void releaseTeardown(const KeyedJob& job, const audio::KeyDownReport& report);
    void takeReports(SampleTime from);
    // A receiver's hang-up (station_close.cpp, docs/design/link.md Close).
    void enterClosing();
    void endClosing();
    bool closingHeard(const session::Heard& heard);
    bool deliverSignature(const rx::RxEvent& event,
                          const std::optional<wire::Signature>& signature);
    bool closingHolds(SampleTime decided_through);
    bool jobsLeft() const;
    void takeCommands();
    void noteControlCfo(SampleTime air_start, double cfo_hz);
    void submitJobs(SampleTime take_until);
    bool keysNow(SampleTime not_before, SampleTime end) const;
    audio::KeyDown keyDownAt(SampleTime not_before, SampleTime take_until,
                             std::optional<SampleTime> streamed = std::nullopt) const;
    SampleTime streamedStart(SampleTime decision, SampleTime ready);
    // A streamed burst's key-down and its audio's start, its frames' render beginning at `from`
    // (the decision, or where a missed head replans it), at `bound` a frame; `late`: its schedule
    // passed the answer envelope and was held at the latest legal start.
    struct StreamPlan {
        audio::KeyDown key_down;
        SampleTime audio_start = 0;
        bool late = false;
    };
    StreamPlan streamPlan(const tx::TxJob& job, const tx::OfdmJobFeed& feed, SampleTime take_until,
                          SampleTime from, SampleTime bound);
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
    void appendItem(const wire::Callsign& to, link::FileStream file);
    void dial(const wire::Callsign& to);
    SampleTime airOf(SampleTime stream) const { return stream - settings.keying.input_latency; }

    // Inline: the whole period.
    bool periodInline(std::span<const float> heard, std::span<float> played);
    void receiveInline(SampleTime at, std::span<const float> heard);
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
    std::vector<rx::RobustShape> shapes;
    // The process's shared set (built here by the first station), which outlives every reader
    // that borrows one.
    const DataReducers& reducers = DataReducers::shared();
    rx::RobustReceiver receiver;
    std::unique_ptr<session::CallControl> calls;  // built once the period size is known
    rx::AckReceiver acks;                         // the receiver side's, beside `receiver`
    std::deque<KeyedJob> keyed;                   // handed to Playout, not yet reported
    // The data path: the call's generation and its one side (M3 sends one way), the CFO of the
    // peer frame its setup rests on, the file queued for the next call, the ACKs to key, and the
    // air time of the peer's latest qualifying evidence.
    std::optional<std::uint32_t> data_generation;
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
    double data_cfo_hz = 0.0;
    // A later queue command can replace only the pending stream. The current dial owns
    // exactly the bytes it announced, through retries and short-to-long fallback.
    std::optional<link::FileStream> pending_file;
    std::deque<PeerQueue> queues;
    // The accepted dial's batch: its callsign's first `items` queued, taken only as the caller's
    // setup installs the sender. A dial that ends first leaves them queued, in order.
    struct Dialled {
        wire::Callsign peer;
        std::size_t items = 0;
    };
    std::optional<Dialled> dialled;
    std::deque<AckJob> acks_due;
    SampleTime last_evidence = 0;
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
    // The receiver hung up: session's call is over and its Disconnect held, but the data receiver
    // stays, answering the call's bursts with Close until the sender's Disconnect or the sender
    // surely gave up; the held one never keys (station_close.cpp).
    bool closing = false;
    std::uint16_t closing_seq = 0;  // the closing call's seq: its Disconnect's
    SampleTime closing_until = 0;   // the sender surely gave up (air time; fixed at the hang-up)
    std::deque<std::pair<SampleTime, double>> control_cfo;  // recent control frames' air start, CFO
    std::uint32_t ack_turn = 0;              // reported DATA bursts, including retired ones
    std::optional<std::uint32_t> open_turn;  // the window whose event control waits for
    // The station's own turn runs to its last data burst's announced end (KeyDownReport::
    // planned_end): a burst stopped early leaves its air silent to there, and nothing else of
    // ours keys in it (tx.md, The safe stop).
    SampleTime turn_held_until = 0;
    std::uint32_t rx_ack_turn = 0;    // the receiver side's: the window it holds
    bool reapply_acceptance = false;  // the receiver holds a data expectation control dropped
    SampleTime step_from = 0;         // the control step's `from`
    // Received files, kept until the frontend's queue takes them (FileReceived then).
    std::deque<ReceivedItem> files_waiting;
    audio::SpscQueue<ReceivedItem> files_out{4};  // control -> frontend
    AcceptanceRequest applied{};                  // the acceptance last handed to the receiver
    SampleTime period_size = 0;                   // the first period's; every period has it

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
    std::vector<RxItem> step;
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
std::optional<SampleTime> shortCallReportLag(const StationSettings& settings);
std::vector<rx::RobustShape> controlShapes();
std::vector<rx::RobustShape> shortCallShapes();
std::vector<rx::RobustShape> stationShapes();
// Only a control decode on the call waveform can reach closing or session state.
std::optional<wire::ControlFrame> decodedControl(const rx::RxEvent& event);

// The station whose receiver applies a request: who it is, and its time to read (readBudget; rx.md,
// Read budget).
struct ReadingStation {
    wire::StationHash me;
    rx::ReadBudget budget{};
};
// Outside DATA, the acceptance judges each frame. A signature can name an expected station.
// Only a caller awaiting the short answer knows its header and padding at the selected code.
// It uses one constrained read within the same budget as the ordinary read.
rx::Expectation callExpectation(const AcceptanceRequest& request, const ReadingStation& station);
// Sets the request's expectation (callExpectation) on the receiver from its `from`. A FromPeer
// request opens a session (control sends one only on a change: a call begun, a call answered,
// another peer), so the receiver's drift model starts again there: the peer's sound card is
// another, and no burst whose chirp starts before `from` (the previous acceptance's) teaches it
// (rx::newSession).
void applyAcceptance(rx::RobustReceiver& receiver, const AcceptanceRequest& request,
                     const ReadingStation& station);
// Applies `request` on the receiver side, whose stream has reached `consumed`. Returns false for an
// ACK window the stream already passed by more than AckReceiver::kIdleHistory, which is not set: it
// could not be searched whole, and its burst's answer is a miss (Codex on 90b2681a).
bool applyRequest(rx::RobustReceiver& receiver, rx::AckReceiver& acks,
                  const ReceiverRequest& request, const ReadingStation& station,
                  SampleTime consumed);

}  // namespace ultra::engine
