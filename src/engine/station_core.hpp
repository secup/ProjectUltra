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
#include "engine/ofdm_wishes.hpp"
#include "fec/codec.hpp"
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

enum class Threading : std::uint8_t {
    // period() runs the receiver and the control step itself, on the period's audio: a run is a
    // pure function of the audio in and the settings, so the simulator is exact and runs faster
    // than real time.
    Inline,
    // period() only moves samples; start() runs the receiver and control threads (SPEC, Threads
    // and clock). For a real sound card.
    Threads,
};

// The most a station takes, in samples of real time, at worst: rx's own costs, an OFDM member's
// read and re-read, and each robust modem's read and further pass (its row of the robust-modem
// table).
struct DecodeCosts {
    rx::OfdmReadCosts ofdm{};
    rx::RobustCostTable robust{};
};

// The slowest supported station's (a Pi 5), measured loaded and scaled to its throttled clock
// (engine.md, Decode costs). Robust rows follow phy::kRobustModulations, DQPSK then spread.
inline constexpr DecodeCosts kSlowestStationDecodeCosts{
    .ofdm = {.read = 18'144, .reread = 19'152},
    .robust = {{{.read = 2'816, .pass = 963}, {.read = 13'838, .pass = 785}}}};

// A harness's one stalled render (a preemption; never the app's): frame `frame` (0 the head) of
// the station's streamed burst `burst` (0 its first) takes `cost` instead. Inline models it;
// Threads holds the render until the card has moved `cost` samples.
struct RenderStall {
    std::size_t burst = 0;
    std::size_t frame = 0;
    SampleTime cost = 0;
};

// What rendering one OFDM frame alone (a member, or a burst's head) takes this machine, in samples
// of real time: Inline's model of the renderer, as DecodeCosts is of the receiver; the declared
// worst case is StationSettings::frame_render_bound. Threads measures real time and ignores
// `frame`; a stall it honours on the card's clock.
struct RenderCosts {
    SampleTime frame = 0;
    std::optional<RenderStall> stall;
};

// The slowest supported station's (a Pi 5): its declared bound until its measured render cost
// lands (engine.md, Streaming a burst).
inline constexpr RenderCosts kSlowestStationRenderCosts{.frame = 12'000, .stall = std::nullopt};

// A rig's duty rating as its operator enters it (engine.md, Duty): the largest fraction of the
// duty window its transmitter may be keyed, and the longest single key-down. The station warns past
// it and never holds the sender.
struct DutyLimit {
    double fraction = 1.0;  // in (0, 1]
    SampleTime longest = 0;
};

// The duty meter's window: five minutes, a heatsink's time scale and how rigs are rated ("X % over
// N minutes"); a rating over another window sets its own.
inline constexpr SampleTime kDefaultDutyWindow = SampleTime{300} * 48'000;

struct StationSettings {
    wire::Callsign callsign;
    double peak = 0.5;  // the transmit analytic envelope's largest value, in full scale
    audio::KeyingTiming keying;
    // The duty meter's window, and the rig's limit if its operator entered one. None by default:
    // the operator's power setting is the real control (data runs at about half power, where a PA
    // rated 50 % at full power runs near continuously), and a default limit would fire on every
    // file transfer.
    SampleTime duty_window = kDefaultDutyWindow;
    std::optional<DutyLimit> duty_limit;
    Threading threading = Threading::Inline;
    // The longest the receiver may take to emit a frame's event after the frame's last sample
    // arrived (C_max). Inline holds every RxEvent this long before control sees it, so a reply
    // timed too tightly for a real station's threads fails in the simulator too.
    SampleTime decode_bound = 0;
    // The longest this station takes to render one OFDM frame alone (a member, or a burst's head),
    // in samples of real time, at worst: what rendering ahead may spend is budgeted from it
    // (data_geometry.hpp, framesRenderedAhead). The default is the slowest supported station's
    // (a Pi 5, ~3-4x the Windows desktop's 30-90 ms per frame), with margin.
    SampleTime frame_render_bound = 12'000;
    // R: the longest this station takes from a key-down's decision to the first prefix of its
    // frames that can play, in samples of real time, at worst (engine.md, Turn timing). Inline
    // holds every key-down's frames that long after its decision, rounded up to a callback start,
    // as it holds the receiver's events decode_bound; a VOX lead-in grows to fill the wait.
    // answerLateness charges the longer of R and the key-up. 0, the default, renders at once.
    SampleTime render_bound = 0;
    // The call trace's room (call_trace.hpp): 0, off, records nothing. A tool sizes it for what it
    // drains between takeTraces calls; a record finding it full is lost, latching traceOverflowed.
    std::size_t trace_capacity = 0;
    // This platform's decode costs (docs/design/engine.md, Decode costs): rx runs a member's
    // alternate CFO read and its re-read only while they fit its budget. The default costs
    // nothing (the simulator's station, which reads everything); a real station sets its own.
    DecodeCosts decode_costs{};
    // This machine's render cost (RenderCosts): Inline renders a streamed burst's frames at it,
    // against the deadlines frame_render_bound sets. The default costs nothing; a station that
    // renders slower than it declares stops its burst early (engine.md, Streaming a burst).
    // validStationSettings checks only that it is not negative, never that frame_render_bound
    // covers it: a machine slower than its declaration is the fault this models, unlike
    // decode_costs, where a bound below the costs is the configuration's own error.
    RenderCosts render_costs{};
    bool take_calls = true;  // answer a Connect addressed to this station
    // The session's back-off and seq draws: a simulated run replays exactly. A real station seeds
    // it from its clock: a restart on the same seed repeats its calls' seqs, and so their ACK keys.
    std::uint64_t seed = 0;
    // The operator's band (session::CallSettings::band): every call this station makes or answers
    // runs on it. Wide only until a 500 Hz call is built (engine.md, The 500 Hz call).
    Band band = Band::Wide;
    // The operator's data rung (session::CallSettings::data_rung), kNoRung or a catalog rung: a
    // call's Connect forces it on the answerer; with kNoRung, the default, it picks on its reading.
    RungCode data_rung = kNoRung;
    // The lowest rung operating SNR at which an OFDM burst may drop its anchor when the answer says
    // so (link.md, The anchor): the production floor unless a test sets its own (-inf: any rung).
    double chirpless_floor_db = link::kChirplessFloorDb;
    // Short calls tried before the full Connect series (session::CallSettings::short_attempts):
    // one, then the full series; 0 keys the full series only (a station whose detector cannot
    // report a signature in time to answer it, or a test of the full exchange alone).
    int short_attempts = 1;
    // The OFDM rung command at the receiver (docs/design/engine.md, The OFDM rung command): the
    // controller's measured H, C_sr and bound. Absent (the default), the OFDM controller wishes
    // nothing; the sender still steps down on its own and the robust controller still commands
    // (receiver_commands turns both off). No value exists in src: the app's is set from the
    // campaigns (rate.md).
    std::optional<rate::OfdmRatePolicy> ofdm_rate;
    // Whether this station, receiving, commands the sender's rung (both sides' controllers). Off,
    // a study's hold arm: the ACKs carry no wish but a script's, and the sender moves only on its
    // own recovery (steps down on lost answers).
    bool receiver_commands = true;
    // A harness's scripted wishes (campaign C_sr, never the app's): see ScriptedWish.
    std::vector<ScriptedWish> scripted_ofdm_wishes;
};

// The first four are session's call events, the same values (stationEventOf).
enum class StationEventKind : std::uint8_t {
    Calling = static_cast<std::uint8_t>(session::CallEventKind::Calling),      // a CONNECT went out
    Connected = static_cast<std::uint8_t>(session::CallEventKind::Connected),  // the call is up
    // The calls went unanswered, or `peer` refused.
    CallFailed = static_cast<std::uint8_t>(session::CallEventKind::CallFailed),
    Disconnected = static_cast<std::uint8_t>(session::CallEventKind::Disconnected),  // it ended
    FrameHeard,  // any frame the receiver demodulated, decoded or not (monitoring, tests)
    FrameSent,   // a key-down left the air: `at` is its frames' end on the air
    // A transfer (M3: the caller sends, the answerer receives; docs/design/engine.md, The data
    // path). The sender's file was acknowledged whole; the receiver's arrived whole and checked
    // (takeFile); either end's failed: its send limits ran out, the file did not check, or nothing
    // came from the peer for kLinkLostSamples. The call ends after each.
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
    // The call's peer proved its callsign (its Connect, ConnectAck or Ident), once per call: a
    // short call's callee hears its caller's Ident, which must come before its first DATA ACK.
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
    TransferEnd transfer_end;  // TransferFailed's
    fec::CodeSpec code;        // FrameHeard's: the code rx read it at, decoded or not
    // FrameHeard's, a decoded short-call frame that names the next one's code: the answer
    // signature names frame 3's, frame 3 names frame 4's. Empty otherwise.
    std::optional<wire::ControlCode> named;
    // FrameHeard's, a decoded call or answer signature: its fields (kind, station, deaf-after
    // class, reply code), so a study can tell the wanted signature from one at the wrong fields.
    std::optional<wire::Signature> signature;
    session::ControlJob control;  // ControlSent's
    // FrameSent's: the DATA frames the key-down carried, repeats in leftover slots included (0
    // for control and ACK key-downs), so a burst missed whole still counts its frames as sent.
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
};

// How late after its not_before this station's answer can start its chirp on the air, at worst,
// for a card period of `period` samples: the chirp reaches the card input_latency late, the
// receiver decides it a step and the analytic delay after its end, control sees it decode_bound
// and up to a period later; Playout keys in the next period, the frames wait for the longer of the
// radio's key-up (its PTT lead or the VOX lead-in) and their render (render_bound), and the audio
// its output latency. A station must keep it within session::kMaxAnswerLateness, the protocol's
// envelope: check it when settings are chosen (validStationSettings with the period). The plain
// sum, for settings whose terms are each within the envelope.
SampleTime answerLateness(const StationSettings& settings, SampleTime period);

// The longest its frames' render may take, from the control step that keys them, for an answer
// still to start within the protocol's envelope: the envelope less the path's other terms (the
// radio's key-up runs alongside the render). A streamed burst's schedule (engine.md, Streaming a
// burst) is held within it.
SampleTime renderAllowance(const StationSettings& settings, SampleTime period);

// Whether a station with these settings and card period answers within the protocol's envelope:
// no term negative and the sum within it, each term compared with what is left before it is
// added, so settings far beyond it cannot wrap. A frontend checks it before it builds the station.
bool withinAnswerEnvelope(const StationSettings& settings, SampleTime period);

// Whether `settings` can build a station: decode costs not negative, a decode bound that covers
// one read of either kind (rx always runs an OFDM member's primary read and a robust frame's first
// decode, so a shorter bound answers late), scripted wishes as validScriptedWishes accepts, and a
// policy the controller accepts, a render bound not negative and a frame render bound positive, a
// duty window positive and a duty limit, if any, with its fraction in (0, 1] and its longest
// positive. A tool checks before constructing; StationCore asserts it.
bool validStationSettings(const StationSettings& settings);
// Those, an answer within the protocol's envelope for card periods of `period` samples
// (withinAnswerEnvelope), no keying span negative, and a deaf-after (audio::deafAfterBound) a
// frame can announce (session::kMaxDeafAfter): what a station must hold before it starts.
bool validStationSettings(const StationSettings& settings, SampleTime period);

// The read budget every data frame this station expects carries (rx.md, Read budget): its decode
// bound and both modems' decode costs. The default station's costs nothing, so it reads
// everything.
rx::ReadBudget readBudget(const StationSettings& settings);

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

    // Threads only: starts and stops the receiver and control threads. If the system refuses a
    // thread, start() throws with neither running; stop() is safe at any point.
    void start();
    void stop();

    // Frontend commands, from one frontend thread; queued to the control thread. False when the
    // command queue is full.
    bool call(const wire::Callsign& to);
    bool hangUp();
    // Whether an incoming call is answered (StationSettings::take_calls, until changed).
    bool takeCalls(bool on);
    // The file this station sends once its next call (as the caller) connects; false for one
    // longer than link::kMaxFileBytes (the stream offset's 24 bits) or a full command queue.
    bool sendFile(std::vector<std::uint8_t> file);

    // Frontend: the oldest file received whole and not yet taken (after FileReceived).
    bool takeFile(std::vector<std::uint8_t>& file);

    // Any thread: a key-down is on the air or waiting in the playout.
    bool transmitting() const;
    // Any thread: every command carried out, all key-downs reported, nothing left to send
    // (including an Ident owed behind a held Disconnect), the PTT line returned
    // low, and the card past the radio's last release - its last frame has left the card and the
    // transmitter is down. What a frontend waits for after hangUp() before it stops the card.
    bool settled() const;

    // Frontend, one thread: moves the events since the last poll into `events`; returns how many.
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
