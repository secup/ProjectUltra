#pragma once

// StationCore: one station's modem, the only interface a frontend, a tool or the simulator sees
// (docs/design/engine.md). It builds the modules and runs them on the audio's sample clock.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "audio/playout.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/call_trace.hpp"
#include "engine/member_points.hpp"
#include "engine/ofdm_wishes.hpp"
#include "engine/station_settings.hpp"
#include "engine/station_status.hpp"
#include "fec/codec.hpp"
#include "link/file_stream.hpp"
#include "link/item_metadata.hpp"
#include "link/turns.hpp"
#include "rate/ofdm_controller.hpp"
#include "rx/decode_work.hpp"
#include "rx/read_budget.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

// The first seven are session's call events, the same values (stationEventOf).
enum class StationEventKind : std::uint8_t {
    Calling = static_cast<std::uint8_t>(session::CallEventKind::Calling),      // a CONNECT went out
    Connected = static_cast<std::uint8_t>(session::CallEventKind::Connected),  // the call is up
    // The calls went unanswered, `peer` refused, or the station was not idle when it read the
    // command (then a call of another dial number may be up, and goes on).
    CallFailed = static_cast<std::uint8_t>(session::CallEventKind::CallFailed),
    Disconnected = static_cast<std::uint8_t>(session::CallEventKind::Disconnected),  // it ended
    // Answering::Ask: a station calls and waits for acceptCall (`incoming`), once for each Connect
    // heard from it; and it no longer waits.
    IncomingCall = static_cast<std::uint8_t>(session::CallEventKind::IncomingCall),
    IncomingGone = static_cast<std::uint8_t>(session::CallEventKind::IncomingGone),
    // This station's own call gave way: it answers the one the peer placed at the same time, whose
    // Connected follows with no dial number. Items not taken stay queued.
    Yielded = static_cast<std::uint8_t>(session::CallEventKind::Yielded),
    FrameHeard,  // any frame the receiver demodulated, decoded or not (monitoring, tests)
    FrameSent,   // a key-down left the air: `at` is its frames' end on the air
    // A call's sender took the first `items` queued items of `peer`: from here on they may be on
    // the air, and each ends in its FileSent or all of the rest in one TransferFailed. Never sent
    // again.
    ItemsTaken,
    // dropItems was carried out: the last `items` of those queued for `peer` until then are gone.
    // One for each drop, in their order.
    ItemsDropped,
    // One FileSent per acknowledged logical item. One FileReceived per item available
    // to takeItem or takeFile. A subsequent failure does not revoke earlier receipts.
    FileSent,
    FileReceived,
    TransferFailed,
    // The sender's verdict on each ACK window of its transfer (monitoring, sweeps: the ACK's loss
    // rate). frame_kind: a word decoded in the window or not; ack_answered: it answered the burst
    // (decoded, accepted under the call's key, usable by ARQ). evidence: start (the ACK's timed
    // sync start in the capture stream, not the rendered audio's; 0 with carrier_snr_db -inf for a
    // window set too late to search, a local fault, no RF reading), carrier_snr_db and
    // chirp_strength (the sync's tone energy over the noise), and the receiver's path to it
    // (ack_early, ack_attempts); the rest unset. No modulation.
    AckHeard,
    // A control frame left the air (`at` is its end): its kind (`control`), the station it went to
    // (`peer`, as queued: a Disconnect still on its way after a redial names the old call's), and
    // for frames 3 and 4 the code it went at (`short_code`); one per frame, FrameSent following for
    // the same key-down. A sweep counts retries and re-keys here.
    ControlSent,
    // The peer's callsign was accepted once in this call. On a short call carrying content
    // the answerer verifies the caller's stream prefix before its first DATA ACK.
    // `seq` names the call: on a renewed call it is emitted at the decode, ahead of the old
    // call's Disconnected and the new one's Connected, so match it by seq, not by order.
    PeerIdentified,
    // What one receiver push decoded (`work`, rx::RobustReceiver::work): its reads and rereads.
    // One per push that did any, chirp or not, in push order; `at` is when control took it (a
    // study counts the decoder's work per transmission here, monitoring its load).
    DecodeWork,
    // A streamed burst's schedule, at the render time this station measured on its last burst,
    // would start it past the protocol's answer envelope (renderAllowance): its machine renders
    // slower than its settings allow. The burst starts at the latest legal time instead, and
    // underruns() counts it. A configuration fault for the operator: no other field.
    RenderLate,
    // With a duty limit set: the duty over the window (`duty`) went past the limit's fraction, and,
    // once, back to or under it. Duty is the operator's to set; the station never holds the sender.
    DutyExceeded,
    DutyCleared,
    // With a duty limit set: a key-down's audio (`key_down` samples, `at` its end) was on the air
    // longer than the limit's longest.
    KeyDownTooLong,
    // The Ident sendOwedIdent() asked for is settled, once for all asked for until then: it left
    // the air whole, or it stays owed (`ident_owed`).
    IdentSettled,
};

// Why a transfer failed (TransferFailed's transfer_end; None on every other event), each end its
// own: a sweep classifies on it rather than on event timings.
enum class TransferEnd : std::uint8_t {
    None,
    SendsSpent,  // the sender: a frame went kMaxSends times unacknowledged (link's ArqSender)
    NoProgress,  // the sender: kMaxBurstsWithoutProgress answered bursts, no frame newly acked
    LinkLost,    // either end: nothing from the peer for kLinkLostSamples (signal starts, strict >)
    FileCorrupt,       // the receiver: the assembled file failed its check
    PeerClosed,        // the peer ended the call: a Close answer (its operator hung up), or its
                       // Disconnect or new Connect heard mid-transfer (either end)
    HungUp,            // the sender: this station's operator ended the call mid-transfer
    PeerUnidentified,  // the receiver: the file arrived whole, but the call ended before the
                       // peer proved its callsign (session::CallControl::peerIdentified)
};

struct StationEvent {
    StationEventKind kind;
    SampleTime at;           // on this station's clock
    wire::StationHash peer;  // the call's other station, by its hash
    // The frame behind the event, where there is one: decoded or failed, its modulation and its
    // measurements.
    rx::RxEventKind frame_kind;
    Modulation modulation;
    rx::FrameEvidence evidence;
    bool ack_answered;  // AckHeard's
    // AckHeard's: decided before the window's latest (at a sync's word end), and the window's
    // decodes (rx::AckEvent's early and attempts).
    bool ack_early;
    std::uint32_t ack_attempts;
    TransferEnd transfer_end;           // TransferFailed's
    session::CallFailure call_failure;  // CallFailed's
    fec::CodeSpec code;                 // FrameHeard's: the code rx read it at, decoded or not
    // FrameHeard's, a decoded short-call frame that names the next one's code: the answer
    // signature names frame 3's, frame 3 names frame 4's. Empty otherwise.
    std::optional<wire::ControlCode> named;
    // FrameHeard's, a decoded call or answer signature: its fields (kind, station, deaf-after
    // class, reply code), so a study can tell the wanted signature from one at the wrong fields.
    std::optional<wire::Signature> signature;
    session::ControlJob control;  // ControlSent's
    // FrameSent's: the DATA frames the key-down carried, repeats included, a burst missed whole too
    // (0 for control and ACK key-downs); FrameHeard's: those its decoded descriptor announces.
    std::uint32_t data_frames;
    // Connected's and PeerIdentified's call seq. With it, Connected's setup, the same at both
    // ends: the first DATA rung and a short call's frame 4 code (short_call: it came up through
    // the short exchange).
    // ControlSent's short_code: the code a ShortConnect or ShortConnectAck went at.
    std::uint16_t seq;
    // A DATA rung: Connected's the call's first; FrameSent's the data burst's (kNoRung for control
    // and ACK key-downs); FrameHeard's the rung a decoded descriptor announces (kNoRung for any
    // other frame).
    RungCode data_rung;
    std::optional<wire::ControlCode> short_code;
    bool short_call;
    rx::DecodeWork work;  // DecodeWork's
    double duty;          // DutyExceeded's and DutyCleared's: the duty over the window
    SampleTime key_down;  // KeyDownTooLong's
    bool ident_owed;      // IdentSettled's
    // FileSent and FileReceived: exclusive stream end of this item in the call named by seq.
    std::uint32_t item_end = 0;
    std::uint32_t items = 0;  // ItemsTaken's and ItemsDropped's
    // IncomingCall's and IncomingGone's.
    std::optional<session::IncomingCall> incoming = std::nullopt;
    // The number call() was given, on every call and transfer event of that call: Calling,
    // ItemsTaken, FileSent, TransferFailed, and Connected, then one end: CallFailed, Disconnected
    // or Yielded. 0 on a call that came in, and on every other event.
    std::uint32_t dial = 0;
    // The transfer's turn in its call, on ItemsTaken, FileSent, FileReceived and TransferFailed: 0
    // the caller's first. A call kept open has one ItemsTaken for each batch this station sends,
    // on either side of it, and seq and turn name that batch.
    std::uint16_t turn = 0;
    // PeerIdentified's: the callsign proven.
    std::optional<wire::Callsign> callsign = std::nullopt;
};

struct ReceivedItem {
    wire::StationHash peer{};
    std::uint16_t seq = 0;
    link::DeliveredItem content{};
    std::uint16_t turn = 0;
    wire::Callsign from{};  // the peer's, proven in that call: an item may be taken long after it
};

// Control's completed work and the targets it sees. The pairs are sampled independently.
struct WorkerProgress {
    SampleTime control_card;
    SampleTime card_now;
    SampleTime control_through;
    SampleTime heard_written;
    std::uint64_t commands_done;
    std::uint64_t commands_sent;
    bool caughtUp() const;
};

class StationCore {
   public:
    explicit StationCore(const StationSettings& settings);
    ~StationCore();
    StationCore(const StationCore&) = delete;
    StationCore& operator=(const StationCore&) = delete;

    // The sound card's callback, every period: `heard` was recorded, `played` is to fill. Returns
    // the PTT line. Real-time safe in both threadings' audio work; Inline adds the receiver and
    // control steps for the period. Every period has the first one's size, `heard` and `played`
    // alike (the announced deaf-after is derived from it). heard[i] was captured at card position
    // now() + i, and left the air keying.input_latency earlier.
    bool period(std::span<const float> heard, std::span<float> played);
    // The callback's thread, before period(): whether the radio could hear when it gave the card
    // sample `at`, now() + i for heard[i]. Not while it transmits, nor until it hears again. The
    // station reads silence there, and a display should show none of it.
    bool hears(SampleTime at) const;

    // Threads only: starts and stops the receiver and control threads. If the system refuses a
    // thread, start() throws with neither running; stop() is safe at any point.
    void start();
    void stop();

    // Frontend commands, from one frontend thread; queued to the control thread. False when the
    // command queue is full.
    // `dial`: the frontend's own number for this call, never 0 (StationEvent::dial).
    // `keep_open`: once its items are received the call stays up and the turn passes between the
    // stations, each sending what it has queued for the other, until either hangs up or both have
    // been idle for ten minutes (link.md, Turn hand-over).
    bool call(const wire::Callsign& to, std::uint32_t dial = 1, bool keep_open = false);
    bool hangUp();
    // The operator's stop: off the air by the card's next period, in the middle of whatever is
    // being sent. The call ends without a word to the peer, which finds it lost by its own timer.
    // The station goes on listening and keys nothing by itself: it answers no call until takeCalls
    // (StationStatus::answering), and a callsign it still owes the air waits for sendOwedIdent
    // (StationStatus::ident_owed).
    bool abort();
    // A station that listens first (StationSettings::listen_first): the call it is placing keys
    // whatever is on the frequency, this time and every later one. Nothing for any other call.
    bool callAnyway();
    // The radio was just tuned elsewhere: what was heard until now says nothing of the frequency it
    // is on, and a call asked for after this listens anew. Nothing for a call that is up.
    bool frequencyChanged();
    // Keys that Ident once the air it may still owe a peer is over and nothing is being heard (a
    // frame; with listen_first, the frequency in use), never into a call; after a minute without
    // its chance it stays owed. IdentSettled tells which.
    bool sendOwedIdent();
    // What an incoming call gets (StationSettings::answering, until changed or abort()).
    bool takeCalls(session::Answering answering);
    // The operator's word on an IncomingCall, by its caller, seq and band: accepted, the station's
    // next Connect is answered, and Connected or IncomingGone follows; refused, it stays unanswered
    // while it goes on calling. Nothing for a call that no longer waits, even when its caller has
    // called anew.
    bool acceptCall(const wire::Callsign& caller, std::uint16_t seq, Band band);
    bool refuseCall(const wire::Callsign& caller, std::uint16_t seq, Band band);
    // Prepare the stream here on the caller's thread, ahead of any radio deadline.
    // Replaces the pending file. The next accepted dial takes it even if setup later fails.
    // Queuing a file during setup leaves the active dial's stream and advertised size intact.
    // False above link::kMaxFileBytes, on encoder failure or for a full command queue.
    bool sendFile(std::vector<std::uint8_t> file);

    // Append one finite item to this exact callsign's queue. A later call(to) takes as
    // many as fit, in order. Preparation runs here on the frontend, before any dial.
    bool queueItem(const wire::Callsign& to, const link::ItemMetadata& metadata,
                   std::span<const std::uint8_t> bytes);
    // Drops what is queued for this exact callsign and no call has taken, but for the batch a
    // dial under way has announced: that dial still sends it whole. ItemsDropped says how many
    // went.
    bool dropItems(const wire::Callsign& to);
    // The oldest received item, with its metadata, peer, call sequence and receipt offset.
    bool takeItem(ReceivedItem& item);

    // Frontend: the oldest file received whole and not yet taken (after FileReceived).
    bool takeFile(std::vector<std::uint8_t>& file);

    // Frontend, one thread: the constellation of the newest OFDM DATA member read since the last
    // take, decoded or failed; false when there was none. One not taken in time is replaced by the
    // next: the receiver never waits for a look.
    bool takeConstellation(MemberPoints& points);

    // Any thread: a key-down is on the air or waiting in the playout.
    bool transmitting() const;
    // Any thread: every command carried out, all key-downs reported, nothing left to send
    // (including an Ident owed behind a held Disconnect), the PTT line returned
    // low, and the card past the radio's last release - its last frame has left the card and the
    // transmitter is down. What a frontend waits for after hangUp() before it stops the card.
    bool settled() const;

    // Frontend, one thread: moves the events since the last poll into `events`; returns how many.
    // Control retries call and item results on later steps if the frontend falls behind.
    // Monitoring events can be lost when the queue fills. After stop() it goes on giving what is
    // left, as takeItem does: poll until it returns 0.
    std::size_t poll(std::span<StationEvent> events);

    // The call trace (StationSettings::trace_capacity), frontend thread: moves the records since
    // the last take into `records`; returns how many. Taking never decides anything.
    std::size_t takeTraces(std::span<CallTrace> records);
    // A record was lost to a full trace: the run's trace is incomplete.
    bool traceOverflowed() const;
    // Ends the trace: an ACK window still open gets its Pending verdict, then takeTraces drains
    // what is left. For a tool's forced end, with the station no longer running (Threads: after
    // stop()); the station records nothing after it.
    void finishTrace();

    // Any thread: the call as control's last step left it, one consistent copy. Control never
    // waits for a reader.
    StationStatus status() const;
    // The highest level heard since the last take, 1 at full scale, the station's own key-downs
    // left out. One consumer: each take starts over.
    float takeHeardPeak();

    // Samples the card has delivered: the station's clock.
    SampleTime now() const;

    // Threads: every sample delivered so far has been through the receiver, and every result and
    // command through control. For tools and tests that drive the card faster than real time.
    // Inline: always true.
    bool caughtUp() const;
    // The counters behind caughtUp(). Inline has no workers and returns zeros.
    WorkerProgress workerProgress() const;

    // Threads: heard samples the receiver's 10 s ring had no room for (the receiver fell behind);
    // any is a fault the frontend should show.
    std::uint64_t droppedSamples() const;
    // Key-downs whose audio ran out before its end, the card finding a sample missing (a render
    // late past its deadline), and streamed bursts whose measured render the protocol's answer
    // envelope could not schedule (RenderLate). Any is a fault the frontend should show: a
    // streamed burst that falls behind otherwise stops whole.
    std::uint64_t underruns() const;
    // Any thread, with StationSettings::record_to: samples missing from the recording, and that it
    // stopped (the folder cannot be written, the disk is full). The station runs on either way.
    std::uint64_t recordingLost() const;
    bool recordingFailed() const;
    // The render bound of one frame the next streamed burst is scheduled at: the declared
    // frame_render_bound, or the longest frame render the last burst measured if longer.
    SampleTime streamedFrameBound() const;
    // The transmitter's key-down duty over settings' duty_window, as of control's last step: the
    // operator's meter, shown always.
    double duty() const;

   private:
    friend struct ReceiverGate;
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace ultra::engine
