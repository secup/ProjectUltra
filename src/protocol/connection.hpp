#pragma once

#include "frame_v2.hpp"
#include "selective_repeat_arq.hpp"
#include "connection_policy.hpp"
#include "link_control_plan.hpp"
#include "waveform_agreement.hpp"
#include "data_turn.hpp"
#include "close_state.hpp"
#include <algorithm>
#include <atomic>
#include "waveform/tone_burst_ack/tone_burst_ack_monitor.hpp"
#include "latent_rate_controller.hpp"
#include "evm_rate_selector.hpp"
#include "file_transfer.hpp"
#include "ultra/types.hpp"
#include "fec/soft_combine.hpp"
#include <cmath>
#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <utility>

namespace ultra {
namespace protocol {

// Connection states
// The values are what the GUI log prints ("Connection state changed: N") and the replay bundle maker
// reads back (tools/make_replay_bundle.sh STATE_VALUE): 1 was PROBING (the PING phase, removed
// 2026-12-10) and stays unused, so a recorded log still reads right.
enum class ConnectionState {
    DISCONNECTED = 0,
    CONNECTING = 2,    // Sending CONNECT, waiting for CONNECT_ACK (the CONNECT opens the call)
    CONNECTED = 3,
    DISCONNECTING = 4
};

const char* connectionStateToString(ConnectionState state);

// Live "a burst is arriving" status for the GUI — surfaced BEFORE a file transfer is
// established (FILE_START), so the operator can see the modem is actually working: the
// group number advances and the per-group decoded-frame count climbs, instead of a dead
// UI that only wakes up once metadata finally decodes. Once a real file transfer is
// RECEIVING, the GUI swaps this flashing indicator for the file progress bar (and can
// still show the group # alongside it).
struct BurstActivity {
    bool active = false;          // a burst is currently being received
    uint32_t group_seq = 0;       // latest burst group number (advances = progress)
    uint8_t frames_decoded = 0;   // frames that decoded in the latest group (X)
    uint8_t frames_in_group = 0;  // group size from the burst descriptor (Y)
    uint32_t groups_seen = 0;     // running count of group receptions (liveness)
};

// Connection configuration
struct ConnectionConfig {
    ARQConfig arq;
    uint32_t disconnect_timeout_ms = 30000;
    // CONNECT attempts per call. The CONNECT opens the call (no presence probe since 2026-12-10), so
    // this budget is also what a call to an absent station keys: 6 attempts, ~30 s of air over
    // ~2.5 min wideband (5.05 s frames, 20.2 s + 0..10.1 s retry interval) - the order of the five
    // PINGs it replaced (100-150 s), and never the 10 x 5 s that would load a frequency for 4 min.
    int connect_retries = 6;
    // Answer an inbound CONNECT at once. Off ("Ask before accepting calls", TNC LISTEN ASK): the
    // CONNECT is parked and the operator answers it with acceptCall() / rejectCall().
    bool auto_accept = true;
    // Take calls: an idle station answers (or parks) a CONNECT addressed to it. A station that
    // takes no calls must not key its transmitter for one: a TNC host's LISTEN OFF clears this
    // with auto_accept (BUG-TNC-ANSWERS-WHILE-NOT-LISTENING); its CONNECTs go unanswered, as an
    // absent station's do. The GUI leaves it on (its operator can accept a call by hand).
    bool answer_calls = true;

    uint8_t mode_capabilities = ModeCapabilities::ALL | ModeCapabilities::PHY_MASK_V1;
    WaveformMode preferred_mode = WaveformMode::AUTO;  // Forced waveform (0xFF=AUTO)

    // Forced data mode - operator can override SNR-based selection
    // 0xFF (AUTO) = let responder decide based on SNR
    // Any other value = force that specific mode
    Modulation forced_modulation = Modulation::AUTO;
    CodeRate forced_code_rate = CodeRate::AUTO;
    int fixed_frame_codewords = v2::kDefaultFixedFrameCodewords;
    int mc_dpsk_num_carriers = 8;
    int mc_dpsk_samples_per_symbol = 1024;
};

// Connection statistics
struct ConnectionStats {
    ARQStats arq;
    int connects_failed = 0;
    int disconnects = 0;
    uint32_t connected_time_ms = 0;
    // DESC-SWITCH telemetry: descriptor-committed
    // rate/mod moves — sender commits + receiver adopts.
    int descriptor_mode_switches = 0;
};

// Exact counterfactual wire tuple used by the outcome-fitted rate selector: the
// candidate rung's CW count, frame budget and airtime alongside the scored value.
struct LatentRateCandidateGeometry {
    LatentRateController::RungGeometry value;
    int cw_count = 0;
    size_t frames_per_cycle = 0;
    uint32_t burst_airtime_ms = 0;
    bool force_full_group_start = false;
};

/**
 * Connection Manager
 *
 * Handles connection establishment and teardown with callsign addressing.
 * Wraps ARQ controller for reliable data transfer once connected.
 * Uses v2 frame format exclusively.
 */
class Connection {
    friend struct ConnectionAdaptiveTestAccess;
public:
    // Callback types - all use serialized Bytes (v2 frames)
    using TransmitCallback = std::function<void(const Bytes&)>;
    using TransmitInfoCallback =
        std::function<void(const Bytes&, bool expect_full_ofdm_anchor_after_tx)>;
    // Tone-burst ACK emit path, the burst transport's ACK. Carries the decoded
    // payload, not raw bytes — the modem layer encodes it to audio via
    // StreamingEncoder::encodeToneBurstAck() and queues the samples on the
    // audio output.
    // `inbound_group_complete` is a physical-egress provenance bit. True means
    // this ACK was emitted synchronously by endGroupReceiveAndAck(), after the
    // decoder declared the inbound burst complete; false covers timer/standalone
    // ACKs whose descriptor may have been lost and which therefore require the
    // front end's conservative listen-before-talk guard.
    using TransmitToneBurstAckCallback = std::function<void(
        const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&,
        bool inbound_group_complete)>;
    using LegacyTransmitToneBurstAckCallback = std::function<void(
        const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&)>;
    // Arm-the-monitor callback. Fires right after a
    // data burst is queued for transmission so the receiver-side tone-
    // burst ACK monitor wakes up for the duration of the expected ACK
    // window. window_ms = the ack_timeout duration (sender's RTO).
    using ArmToneBurstAckMonitorCallback = std::function<void(uint32_t window_ms)>;
    using ConnectedCallback = std::function<void()>;
    using DisconnectedCallback = std::function<void(const std::string& reason)>;
    // Explicit wire-teardown phase.  This differs from ConnectionState because a
    // responder deliberately remains CONNECTED for a bounded grace period after
    // ACKing DISCONNECT so it can hear and react to a duplicate request.  Hosts use
    // this signal to switch the modem to control-only acquisition and to quarantine
    // any application DATA already queued outside Connection.
    using DisconnectTeardownCallback = std::function<void(bool active)>;
    using MessageReceivedCallback = std::function<void(const std::string& text)>;
    enum class MessageTxStatus {
        SUBMITTED,
        DELIVERED,
        FAILED
    };
    struct MessageTxStatusEvent {
        MessageTxStatus status = MessageTxStatus::SUBMITTED;
        uint16_t first_seq = 0;
        uint16_t last_seq = 0;
        bool sequence_valid = false;
        std::string remote_call;
        std::string text;
        uint32_t elapsed_ms = 0;
        bool binary = false;  // a binary block (sendBinary), not a text message (sendMessage)
    };
    using MessageTxStatusCallback = std::function<void(const MessageTxStatusEvent& event)>;
    // A call parked for the operator (auto_accept off). remote_call is the caller's callsign, or
    // its hash as "0x" + 6 hex digits for a hash-only CONNECT. An EMPTY remote_call means the
    // parked call was withdrawn - expired (the caller stopped retrying), answered, rejected, or
    // dropped by this station's own call or a session reset: the front end clears its prompt.
    // Its retries of the same CONNECT notify nothing.
    using IncomingCallCallback = std::function<void(const std::string& remote_call)>;
    // The peer closed the session: its DISCONNECT arrived and this station entered its re-ACK grace.
    // The session is over for the host now; the grace only answers a retransmitted DISCONNECT.
    using PeerClosedCallback = std::function<void()>;
    // A station identified itself on the air (INV-STATION-ID-001): an IDENT, a DISCONNECT or the
    // close's ACK carrying its callsign (v2::stationIdOf), addressed to this station. Display only.
    using StationIdCallback = std::function<void(const std::string& callsign)>;
    // Station identification, transmit side (INV-STATION-ID-001): the frontend renders this IDENT
    // frame on the session waveform and keys it at the head of the next audio it sends (the data
    // burst, or the tone ACK), returning the rendered airtime in ms (0: nothing will be sent).
    // An empty frame withdraws a rendered, unsent one.
    using StationIdLeadCallback = std::function<uint32_t(const Bytes& ident)>;
    // The tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001, protocol/connect_ack_tone.hpp).
    // Responder: key `payload` (CRC in `crc_domain`) on the call's band if it is shorter on the air
    // than the CONNECT_ACK frame it replaces (robust / FAST airtimes; the frontend knows which form
    // the reply mirrors). True when the tone was queued; false sends the frame.
    using TransmitConnectAckToneCallback = std::function<bool(
        const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload, uint16_t crc_domain,
        uint32_t robust_frame_ms, uint32_t fast_frame_ms, bool narrowband)>;
    // Initiator: listen for it in `crc_domain` on the call's band for window_ms; domain 0 ends it.
    using ExpectConnectAckToneCallback =
        std::function<void(uint16_t crc_domain, uint32_t window_ms, bool narrowband)>;
    // The interval at which each station sends its callsign (an IDENT at the head of its next
    // transmission once this long has passed since its last). Ten minutes is the usual legal bound
    // (e.g. 47 CFR 97.119(a)); 8 min leaves one transmit cycle of margin. A tone ACK takes the ID only
    // where it costs the ACK no staircase rung, until kStationIdHardLimitMs; then it takes it anyway.
    static constexpr uint32_t kStationIdIntervalMs = 8u * 60u * 1000u;
    static constexpr uint32_t kStationIdHardLimitMs = 9u * 60u * 1000u + 30u * 1000u;
    // This station's host closes the session (CONNECTED -> DISCONNECTING), fired before the teardown
    // edge and before the DISCONNECT is handed to the transmitter: what this station still owes the
    // peer for data it has received goes on the air first.
    using LocalCloseCallback = std::function<void()>;
    using DataReceivedCallback = std::function<void(const Bytes& data, bool more_data)>;

    // A call of this station's own starts (connect()): the frontend begins the modem's per-call
    // state afresh (ModemEngine::beginOutboundCall) before the first CONNECT is built.
    using OutboundCallStartCallback = std::function<void()>;

    // State change callback (internal state transitions)
    using StateChangedCallback = std::function<void(ConnectionState state, const std::string& info)>;

    // File transfer callbacks
    using FileProgressCallback = FileTransferController::ProgressCallback;
    using FileReceivedCallback = FileTransferController::ReceivedCallback;
    using FileSentCallback = FileTransferController::SentCallback;

    explicit Connection(const ConnectionConfig& config = ConnectionConfig{});
    ~Connection();

    // --- Configuration ---

    void setLocalCallsign(const std::string& call);
    std::string getLocalCallsign() const { return local_call_; }

    void setAutoAccept(bool auto_accept) { config_.auto_accept = auto_accept; }
    bool getAutoAccept() const { return config_.auto_accept; }
    void setAnswerCalls(bool answer) { config_.answer_calls = answer; }

    // --- Connection Control ---

    bool connect(const std::string& remote_call);
    // The operator's answer to the parked call (auto_accept off). While the caller still listens
    // for the CONNECT it last sent (parkedCallAnswerWindowMs) the answer goes at once, through the
    // auto-accept answer path (accept) or as a CONNECT_NAK by hash (reject); later it waits for
    // the caller's next CONNECT and answers that on reception, as auto-accept does. False when no
    // call is parked.
    bool acceptCall();
    bool rejectCall();
    // How long after hearing a parked CONNECT an answer still reaches its caller before the
    // caller's next retry, and how long the caller may stay silent before the parked call is taken
    // as abandoned (connection_session.cpp derives both from the CONNECT retry timing).
    uint32_t parkedCallAnswerWindowMs() const;
    uint32_t parkedCallSilenceLimitMs() const;
    bool hasParkedCall() const { return parked_call_.has_value(); }
    // The station stops taking calls (TNC LISTEN OFF): a parked call is dropped unanswered.
    void dropParkedCall() { releaseParkedCall("this station stopped taking calls"); }
    void disconnect();
    void abort();  // hard: no DISCONNECT handshake, DISCONNECTED in any state
    void abortTxNow();

    // --- Data Transfer ---

    bool sendMessage(const std::string& text);
    bool sendBinary(const Bytes& data);
    // The largest payload sendMessage / sendBinary take: an object of kMaxObjectWireBytes, its
    // {type, object_id} prefix included (BUG-REASSEMBLY-UNBOUNDED). A larger one is refused.
    static constexpr size_t kMaxPayloadObjectBytes = kMaxObjectWireBytes - kMessageObjectPrefixBytes;
    static constexpr bool payloadFitsObject(size_t bytes) { return bytes <= kMaxPayloadObjectBytes; }
    bool isReadyToSend() const;
    size_t getTxBacklogBytes() const;

    // --- File Transfer ---

    bool sendFile(const std::string& filepath);
    void setReceiveDirectory(const std::string& dir);
    void cancelFileTransfer();
    bool isFileTransferInProgress() const;
    FileTransferProgress getFileProgress() const;
    // Live burst-arrival status (group #, X/Y frames) for the "incoming burst" GUI
    // indicator, valid before a file transfer is established.
    BurstActivity getBurstActivity() const { return burst_activity_; }

    // --- Frame Processing ---

    // Process received frame data (v2 serialized bytes)
    void onFrameReceived(const Bytes& frame_data,
                         bool physical_turn_complete = false);
    void onAcceptedOFDMDataSync(float sync_correlation);

    // §14.27 / §SR-ARQ: a decoded burst delivered by the decoder (group_seq, ordered
    // serialized DATA frames that decoded, all-logical-frames-decoded flag, per-frame
    // SACK mask, group size, geometry-proven flag). Each decoded frame goes back through
    // the ARQ window, which delivers in order and emits the tone-burst ACK carrying the
    // per-frame mask, so the sender resends only the frames that failed.
    void onBurstGroupReceived(uint16_t group_seq, const std::vector<Bytes>& frames,
                              bool all_ok, float quality, uint16_t frame_mask = 0xFFFF,
                              uint8_t group_size = 0,
                              bool geometry_proven = false);

    // §14.36 GUI observability: decode headroom of the most recent burst
    // group [0,1] (<0 = none yet) and a short human-readable adaptive action
    // ("rate R3/4 -> R2/3 (q=0.18)" / "hold R3/4 (q=0.85)").
    float lastGroupQuality() const { return last_group_quality_; }

    // Enable half-duplex INTERACTIVE (bidirectional) data: the TNC/B2F path where
    // both stations alternately transmit. Keeps the ISS/IRS turn gate on burst
    // file sends so the two directions serialize instead of colliding. See the
    // half_duplex_interactive_ member for the full rationale.
    void setHalfDuplexInteractive(bool v) { half_duplex_interactive_ = v; }
    const std::string& lastAdaptiveAction() const { return last_adaptive_action_; }

    void tick(uint32_t elapsed_ms);

    // --- Callbacks ---

    void setTransmitCallback(TransmitCallback cb);
    void setTransmitInfoCallback(TransmitInfoCallback cb);
    // BUG-MC-RETRY-SPURIOUS: host-provided "is our TX keyed right now"
    // predicate (the app's tx_in_progress_ atomic). While WE are transmitting we
    // physically cannot have decoded the peer's control ACK (half-duplex), so the
    // MODE_CHANGE retry deadline HOLDS during own TX instead of ticking — the timer
    // effectively anchors at key-UP of the burst that carried the frame. Unwired
    // (headless/tests) => nullptr => request-anchored deadline.
    void setTxActiveProvider(std::function<bool()> provider) {
        tx_active_provider_ = std::move(provider);
    }

    // The clock the connection reads its wall time from (the sender's burst-end model, the
    // crossing launch window, message timing). Unset: std::chrono::steady_clock. A protocol harness
    // that runs faster than real time sets its own (N3, docs/ARCHITECTURE_PLAN.md step 1).
    using SteadyClockFn = std::function<std::chrono::steady_clock::time_point()>;
    void setSteadyClock(SteadyClockFn clock) { steady_clock_ = std::move(clock); }
    // The configuration the connection was built with (the engine trace's first record).
    const ConnectionConfig& config() const { return config_; }
    std::chrono::steady_clock::time_point steadyNow() const {
        return steady_clock_ ? steady_clock_() : std::chrono::steady_clock::now();
    }

    // Channel-busy query: returns true when a burst is currently arriving / the
    // channel is busy, so control retries never key over an inbound burst. Both the
    // GUI and the TNC set it from the modem (channelBusyForTx ||
    // burstAirSamplesRemaining>0). Unwired (tests) => nullptr.
    void setChannelBusyQuery(std::function<bool()> query) {
        channel_busy_query_ = std::move(query);
    }
    // Decoder evidence of an incoming transmission within the last `within_ms` (a chirp lock): the
    // carrier sense for the handshake, where the peer sits at or below the noise floor and the
    // energy query reports idle (it is OFDM-only). Protocol mutex held: must be lock-free.
    void setRxActivityQuery(std::function<bool(uint32_t within_ms)> query) {
        rx_activity_query_ = std::move(query);
    }

    void setTransmitToneBurstAckCallback(TransmitToneBurstAckCallback cb) {
        on_transmit_tone_burst_ack_ = std::move(cb);
        arq_.setToneBurstSackTransportReady(
            static_cast<bool>(on_transmit_tone_burst_ack_));
    }
    void setTransmitToneBurstAckCallback(LegacyTransmitToneBurstAckCallback cb) {
        setTransmitToneBurstAckCallback(
            [cb = std::move(cb)](
                const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload,
                bool /*inbound_group_complete*/) {
                cb(payload);
            });
    }
    void setArmToneBurstAckMonitorCallback(ArmToneBurstAckMonitorCallback cb) {
        on_arm_tone_burst_ack_monitor_ = std::move(cb);
    }

    // Burst mode TX callback - transmits multiple frames as single audio burst.
    // Used for OFDM connected mode and MC-DPSK DATA file-window bursts.
    // group_seq is the 16-bit word the burst descriptor's header seq carries: the sender's
    // window anchor (INV-DESC-WINDOW-001, protocol/descriptor_window_anchor.hpp - bit 15
    // present, bits 13-14 move epoch, bits 0-12 tx base mod 8192), or 0 for none.
    // anchor_reason selects descriptor and DATA-group anchor ownership for this exact
    // physical request: RESEND (the RTO path, transmitFrameBatch: no ACK evidence) and
    // MODE_SWITCH (a 500 Hz switch to a low rung, rateSwitchCarriesAnchor) anchor both the
    // descriptor and the following DATA group on a full chirp+LTS; NONE sends a warm group.
    static constexpr uint8_t kAnchorReasonNone = 0;
    static constexpr uint8_t kAnchorReasonResend = 1;
    static constexpr uint8_t kAnchorReasonModeSwitch = 2;
    // OR-ed into the anchor reason (the low bits keep their meaning): the peer's last ACK reported a
    // steady channel (kDriveAdvisorySteadyHold), so a steady 500 Hz burst may omit its descriptor
    // (sync/acquisition_mode.hpp, StreamingEncoder::encodeBurstLight). The sender's own clean
    // streak is no predictor: fades of seconds swallow whole 9 s groups after any run of clean
    // rounds (GUI Good 15 dB: 3 of 7 descriptor-less groups lost whole, each a 17 s ACK timeout
    // instead of an empty ACK).
    static constexpr uint8_t kAnchorFlagSteadyDelivery = 0x80;
    static constexpr uint8_t kAnchorReasonMask = 0x7F;
    using TransmitBurstCallback =
        std::function<void(const std::vector<Bytes>&, uint16_t group_seq,
                           uint8_t anchor_reason)>;
    void setTransmitBurstCallback(TransmitBurstCallback cb);

    void setConnectedCallback(ConnectedCallback cb);
    void setDisconnectedCallback(DisconnectedCallback cb);
    void setDisconnectTeardownCallback(DisconnectTeardownCallback cb);
    void setMessageReceivedCallback(MessageReceivedCallback cb);
    void setMessageTxStatusCallback(MessageTxStatusCallback cb);
    void setIncomingCallCallback(IncomingCallCallback cb);
    void setPeerClosedCallback(PeerClosedCallback cb) { on_peer_closed_ = std::move(cb); }
    void setStationIdCallback(StationIdCallback cb) { on_station_id_ = std::move(cb); }
    void setStationIdLeadCallback(StationIdLeadCallback cb) { on_station_id_lead_ = std::move(cb); }
    void setTransmitConnectAckToneCallback(TransmitConnectAckToneCallback cb) {
        on_transmit_connect_ack_tone_ = std::move(cb);
    }
    void setExpectConnectAckToneCallback(ExpectConnectAckToneCallback cb) {
        on_expect_connect_ack_tone_ = std::move(cb);
    }
    bool connectAckToneExpected() const { return connect_ack_tone_expected_; }
    // Shorter interval for tests and gates (never longer than kStationIdIntervalMs); the hard limit
    // scales with it.
    void setStationIdIntervalMs(uint32_t ms) {
        station_id_interval_ms_ = std::min(ms, kStationIdIntervalMs);
    }
    uint32_t stationIdIntervalMs() const { return station_id_interval_ms_; }
    // The IDENT airtime keyed ahead of the tone ACK being built (0: none). Lock-free for the
    // frontend's ACK callback, which takes it into its measured resend cap.
    uint32_t toneAckStationIdLeadMs() const {
        return tone_ack_station_id_lead_ms_.load(std::memory_order_acquire);
    }
    // The frontend dropped audio that carried this station's IDENT (a deferred ACK dropped or
    // superseded): the ID is due again. Lock-free, any thread.
    void noteStationIdLeadUnsent() { station_id_lead_unsent_.store(true, std::memory_order_release); }
    uint32_t stationIdsSent() const { return station_ids_sent_; }
    void setLocalCloseCallback(LocalCloseCallback cb) { on_local_close_ = std::move(cb); }
    void noteRxFrameMcDpsk(bool mcdpsk, Modulation mcdpsk_mod = Modulation::AUTO) {
        last_rx_frame_mcdpsk_ = mcdpsk;
        last_rx_frame_mcdpsk_mod_ = mcdpsk ? mcdpsk_mod : Modulation::AUTO;
    }
    // The longest tone-ACK symbol duration whose ACK still ends before the sender resends the group
    // this ACK answers (published before every tone ACK; lock-free for the frontend's ACK callback).
    uint32_t toneAckMaxSymbolMs() const {
        return tone_ack_max_symbol_ms_.load(std::memory_order_acquire);
    }
    // The resend deadline (ms after the sender's key-up) that cap was derived from, 0 when unknown:
    // the frontend re-checks it against the audio time measured since the group's anchor
    // (connection_policy::toneAckSymbolMsCapSinceAnchor, BUG-ACK-OUTLIVES-RESEND).
    uint32_t toneAckPeerRtoMs() const {
        return tone_ack_peer_rto_ms_.load(std::memory_order_acquire);
    }
    // In the responder's re-ACK grace after the peer's DISCONNECT (still CONNECTED on the wire).
    bool peerClosedGraceActive() const {
        return close_.grace && state_ == ConnectionState::CONNECTED;
    }
    // In a close grace of either kind: the peer's DISCONNECT is in hand (the responder's, or a crossed
    // close's) and this station only re-acknowledges a repeat of it. The station hears calls there
    // too (INV-CLOSE-GRACE-CALL-001).
    bool closeGraceActive() const { return close_.grace; }
    // A responder whose CONNECT_ACK the initiator has not yet confirmed: it replays the cached ACK to a
    // repeated CONNECT from its caller (INV-HANDSHAKE-HALFOPEN-001).
    bool awaitingConnectAckConfirmation() const {
        return state_ == ConnectionState::CONNECTED && !is_initiator_ && !connect_ack_frame_.empty();
    }
    // A CONNECT addressed to this station heard during that grace (the idle receiver beside the
    // session decodes it): its sender is idle - a peer still owed our DISCONNECT ACK repeats its
    // DISCONNECT, it does not call - so the grace ends here, and the CONNECT is answered as an idle
    // station answers one. True when this station is idle now (DISCONNECTED).
    bool endCloseGraceForCall(uint32_t dst_hash);
    void setDataReceivedCallback(DataReceivedCallback cb);

    void setOutboundCallStartCallback(OutboundCallStartCallback cb) { on_outbound_call_start_ = cb; }
    void setStateChangedCallback(StateChangedCallback cb) { on_state_changed_ = cb; }

    // Hand a decoded tone-burst ACK to the protocol. No
    // OFDM frame parse — the payload is already decoded by the receiver's
    // ToneBurstAckMonitor. Safe to call from the audio thread; method
    // resolves group_seq against the in-flight burst (lower-6-bit match)
    // and advances burst_transport_ if the ACK is for the expected group.
    // Returns true iff the detection matched an in-flight group; false if
    // the detection was stale/out-of-context (silently dropped).
    bool onToneBurstAck(
        const ultra::waveform::tone_burst_ack::ToneBurstAckDetection& detection);
    bool isToneBurstAckCandidatePlausible(
        const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload) const;
    // Frames in flight when the tone-ACK monitor was last armed, for its candidate floor
    // (tone_ack_false_alarm.hpp). Read lock-free on the audio thread every detection pass; the
    // sender arms after every burst and the span only shrinks until the next one, so the armed
    // value bounds it. SIZE_MAX (never armed) keeps the widest floor.
    size_t toneBurstAckInFlightSpan() const {
        return tone_ack_armed_span_.load(std::memory_order_relaxed);
    }

    void setFileProgressCallback(FileProgressCallback cb);
    void setFileReceivedCallback(FileReceivedCallback cb);
    void setFileSentCallback(FileSentCallback cb);

    // --- State ---

    ConnectionState getState() const { return state_; }
    std::string getRemoteCallsign() const { return remote_call_; }
    bool isConnected() const { return state_ == ConnectionState::CONNECTED; }
    bool isDisconnectTeardownActive() const {
        return disconnect_teardown_active_;
    }
    ConnectionStats getStats() const;
    void resetStats();

    // --- Waveform Mode ---

    WaveformMode getNegotiatedMode() const { return negotiated_mode_; }
    bool isInitiator() const { return is_initiator_; }
    void setPreferredMode(WaveformMode mode) { config_.preferred_mode = mode; }
    void setModeCapabilities(uint8_t caps) { config_.mode_capabilities = caps; }
    bool isPhyMaskV1Negotiated() const { return phy_mask_v1_negotiated_; }

    // Session-scoped narrowband override (cleared on disconnect/reset)
    // Set when responder detects narrowband chirp — overrides config_.preferred_mode for this session only
    void setNarrowbandOverride(WaveformMode mode) { narrowband_override_ = mode; }
    // A CONNECT to this station heard idle or while calling opens the call on its chirp's bandwidth
    // (BUG-STICKY-NARROWBAND-DETECTION: a narrowband call negotiates OFDM_NARROW, a wideband one does
    // not, whatever an earlier call was). Any other frame, or a CONNECT inside a session, changes
    // nothing: a stray call must not re-price a handshake or a session.
    void noteInboundCallBandwidth(const Bytes& frame, bool narrowband);

    // Forced data mode - operator can override SNR-based selection
    // A value the protocol has no mode for (a hand-edited settings.ini) means AUTO: forced onto the
    // wire it would make every CONNECT malformed (v2::isRequestableModulation / CodeRate).
    void setForcedModulation(Modulation mod);
    void setForcedCodeRate(CodeRate rate);
    Modulation getForcedModulation() const { return config_.forced_modulation; }
    CodeRate getForcedCodeRate() const { return config_.forced_code_rate; }

    // Half-duplex airtime ceiling for ONE key-down: bound the per-burst frame count
    // so a single transmission can't run too long (PA duty/thermal, T/R turnaround,
    // and ack latency — the burst must not outlive its own tone-burst ack window).
    // FULLY DERIVED, not a per-mode constant: the frame count falls out of the live
    // per-frame airtime (wideOFDMBurstAirtimeMs at the active modulation/rate/cw/
    // fading), so it adapts across the whole rung family by construction. Returns a
    // count in [1, max_frames]. The only fixed input is the ~6 s airtime ceiling.
    size_t burstAirtimeBudgetFrames(size_t max_frames,
                                    bool force_full_group_start = false) const;

    // ACK timeout for the unified group-ack burst path, sized to the ACTUAL physical
    // frame count rather than the maximum window. The shared policy includes DATA
    // airtime, the peer's receive/SACK hold, decode jitter, ACK return, turnaround and
    // resend-anchor reserve, all scaled by modulation/rate/CW/Z.
    uint32_t unifiedBurstAckTimeoutMs(size_t burst_frames) const;

    // Prepare ONE wide-OFDM unified burst window, SHARED by the file (sendNextFileChunk) and
    // message (sendNextFragment) paths so both key down as one budget-sized group:
    // returns only the per-burst frame cap (= airtime budget). Physical egress later
    // commits the exact timer once padding and the final frame vector are known. Returns
    // SIZE_MAX (no cap) off the unified wide-OFDM path.
    size_t prepareUnifiedBurstWindow();

    // Commit a wide-OFDM deadline derived from the physical frame vector that will actually go
    // on air (including interleave pads) plus any modeled audio queue delay. Only exact
    // matching ARQ slots are re-armed; pads affect geometry but cannot match a slot.
    // Other live holes are timeout-suspended until a later physical round emits them.
    // The return value drives the same monitor window.
    uint32_t finalizeUnifiedBurstWindow(const std::vector<Bytes>& transmitted_frames,
                                        uint32_t queue_delay_ms = 0,
                                        bool force_full_group_start = false);

    // Arm the receiver-side tone-burst ACK monitor for the ack of a data burst we just
    // (re)sent. Must fire on EVERY burst that expects an ack — the INITIAL send AND each
    // timeout RESEND — or the listen window expires after the first send and the sender
    // goes deaf to every subsequent ack (the original burst sender re-armed per group).
    void armToneBurstAckListenWindow(uint32_t explicit_timeout_ms = 0);

    void setSoftCombiningHARQ(bool enable);
    fec::SoftCombineBuffer* softCombineBuffer() { return &soft_combine_harq_; }

    using ModeNegotiatedCallback = std::function<void(WaveformMode mode)>;
    void setModeNegotiatedCallback(ModeNegotiatedCallback cb) { on_mode_negotiated_ = cb; }

    // Waveform follow: the connected session crossed between MC-DPSK and
    // wideband OFDM. The modem must switch its waveform FIRST and then take the data mode (a
    // queued OFDM reconfiguration must not outlive a switch to MC-DPSK); mc_dpsk_num_carriers /
    // mc_dpsk_samples_per_symbol are the MC-DPSK geometry (0 for OFDM). Fired before the
    // data-mode callback of the same change; protocol mutex held (no re-entry).
    using WaveformCrossingCallback =
        std::function<void(WaveformMode mode, Modulation mod, CodeRate rate, int cw_count,
                           int mc_dpsk_num_carriers, int mc_dpsk_samples_per_symbol)>;
    // Dual-listen (waveform follow): a frame or group arrived on `mode` while this session
    // ran the other wideband waveform - the peer switched; follow it before the frame is processed.
    void noteRxWaveform(WaveformMode mode);
    void setWaveformCrossingCallback(WaveformCrossingCallback cb) {
        on_waveform_crossing_ = std::move(cb);
    }
    // The next frame this connection transmits goes out on the robust waveform (MC-DPSK at the
    // dual-listen listener's geometry) instead of the session's OFDM: the last DISCONNECT retry
    // (BUG-DISCONNECT-LOST-IN-FADE). Protocol mutex held (no re-entry).
    // The argument is the MC-DPSK constellation the peer's MC-DPSK decoder runs (robustControlModulation).
    void setRobustControlOnceCallback(std::function<void(Modulation)> cb) {
        on_robust_control_once_ = std::move(cb);
    }
    // The next frame this connection transmits is a turn token to a peer that is warm: it decoded
    // one of our frames moments ago (a TURNOVER answering its TURN_REQUEST) or we just decoded
    // its (a first-try TURN_REQUEST). Wideband OFDM sends it behind the light preamble.
    void setLightControlOnceCallback(std::function<void()> cb) {
        on_light_control_once_ = std::move(cb);
    }
    // Transmit release (INV-TX-RELEASE-001): how long a radio stays keyed - deaf - after its audio
    // ends (a VOX delay, or the PTT tail plus T/R switching). This station announces its own in
    // CONNECT / CONNECT_ACK; the peer's announcement goes to the modem, which then never starts
    // audio inside the peer's release.
    void setOwnTxReleaseMs(uint32_t ms) { own_tx_release_ms_ = ms; }
    uint32_t ownTxReleaseMs() const { return own_tx_release_ms_; }
    void setPeerTxReleaseCallback(std::function<void(uint32_t)> cb) {
        on_peer_tx_release_ = std::move(cb);
    }
    uint8_t txRelease10ms() const {
        return static_cast<uint8_t>(std::min<uint32_t>(255u, (own_tx_release_ms_ + 9u) / 10u));
    }

    // Callback when handshake is confirmed (safe to switch to negotiated waveform)
    // For initiator: called immediately after CONNECT_ACK received
    // For responder: called when first frame received after sending CONNECT_ACK
    using HandshakeConfirmedCallback = std::function<void()>;
    void setHandshakeConfirmedCallback(HandshakeConfirmedCallback cb) { on_handshake_confirmed_ = cb; }

    // Callback when the protocol has just emitted an OFDM ACK that makes the
    // peer's next DATA turn likely to begin with a full OFDM anchor.
    using FullOFDMAnchorExpectedCallback = std::function<void()>;
    void setFullOFDMAnchorExpectedCallback(FullOFDMAnchorExpectedCallback cb) {
        on_full_ofdm_anchor_expected_ = std::move(cb);
    }

    // Callback when this station has just ACQUIRED the half-duplex DATA turn
    // (received a TURNOVER → now ISS). The new sender's first burst must carry a
    // FULL chirp+LTS anchor: the new receiver has been tracking only the PREVIOUS
    // sender's timing and cannot warm-sync to us, so without this it logs endless
    // "burst marker timing retry" and never decodes (BUG-TNC-B2F-001). The TNC
    // wires this to ModemEngine::forceNextFrameFullPreamble(); the peer that
    // yielded already armed expectFullOFDMAnchorOnce() (expectsFullOFDMAnchorAfterTx
    // returns true for TURNOVER/TURN_REQUEST), so the two sides meet.
    using DataTurnAcquiredCallback = std::function<void()>;
    void setDataTurnAcquiredCallback(DataTurnAcquiredCallback cb) {
        on_data_turn_acquired_ = std::move(cb);
    }

    // Callback when the connection-attempt waveform changes.
    using ConnectWaveformChangedCallback = std::function<void(WaveformMode mode)>;
    void setConnectWaveformChangedCallback(ConnectWaveformChangedCallback cb) { on_connect_waveform_changed_ = cb; }

    using PhyMaskV1NegotiatedCallback = std::function<void(bool enabled)>;
    void setPhyMaskV1NegotiatedCallback(PhyMaskV1NegotiatedCallback cb) {
        on_phy_mask_v1_negotiated_ = cb;
    }

    // INV-DESC-RUNG-PRIOR-001: fired with every tone ACK this end keys in an OFDM session - the
    // rung that ACK commands and the codeword count the sender's rule gives it on this channel
    // (valid = false: the ACK commands no OFDM rung). The modem tries that rung first on a frame
    // whose burst descriptor it lost. Host MUST NOT call back into ProtocolEngine (mutex held).
    using RxRungPriorCallback =
        std::function<void(bool valid, Modulation mod, CodeRate rate, int cw_count)>;
    void setRxRungPriorCallback(RxRungPriorCallback cb) { on_rx_rung_prior_ = std::move(cb); }

    // Get current waveform being used for connection attempts
    WaveformMode getConnectWaveform() const { return connect_waveform_; }

    // Set initial waveform for next connection tests.
    void setInitialConnectWaveform(WaveformMode mode) { connect_waveform_ = mode; }

    // --- Data Mode (modulation + code rate) ---

    Modulation getDataModulation() const { return data_modulation_; }
    CodeRate getDataCodeRate() const { return data_code_rate_; }

    // MC-DPSK rate change (receiver side): the constellation the frame about to be delivered
    // through onRxData decoded at. The modem binding calls this just before onRxData, so the
    // end-of-turn ACK that frame triggers can carry a command built from it.
    void noteRxMcDpskModulation(Modulation mod) {
        rx_mcdpsk_last_modulation_ = mod;
        ++rx_mcdpsk_frames_since_command_;
    }
    // The peer's MC-DPSK frames arrived at cw_count codewords, not the session's
    // (BUG-MCDPSK-FALLBACK-GEOMETRY-UNHEARD): at the follow's down-target geometry the peer fell
    // back - its OFDM burst went unacknowledged - and this end follows it there.
    void noteRxMcDpskGeometry(int cw_count);
    // A burst descriptor named the peer's window anchor (INV-DESC-WINDOW-001): its ARQ move
    // epoch and tx base mod 8192. The receive window adopts that era and base.
    void noteBurstWindowAnchor(uint8_t epoch, uint16_t base_low);
    // The window anchor this end's next burst descriptor carries (0 = none).
    uint16_t burstWindowAnchorWord() const;
    // MC-DPSK rate change (receiver side): a frame the modem could not decode, with its burst's
    // constellation (static_cast<int>(Modulation), -1 = unknown). Loss evidence, applied at once.
    void noteRxMcDpskFrameLost(int modulation);
    // BUG-MCDPSK-TAIL-LOST-NO-ACK: an MC-DPSK burst delivered frames and lost the one that ends
    // the turn (PHYSICAL_BURST_END), so no ACK went out for them. Emits the burst's one ACK - the
    // cumulative base and the hole bitmap, as at a turn's end - unless an ACK already answered
    // every DATA frame delivered since the previous one.
    void noteMcDpskBurstTailLost(int frames_delivered);
    // MC-DPSK rate change (receiver side): this burst's first frame still decoded with 4x the
    // noise (the next rung's handicap). Without a test (v2 frames) the up-step stays evidence-free.
    void noteRxMcDpskMargin(bool upper_rung_margin) {
        rx_mcdpsk_margin_ = upper_rung_margin ? 1 : 0;
    }

    // Set measured SNR from modem layer (call this when decoding frames).
    // data_aided: snr_db is the MC-DPSK data-aided (fade-averaged) estimate — the
    // only source the connectSelectionSnrDb saturation bound may act on.
    // (§6 physical entry-cap inputs live below as physical_channel_*_.)
    void setMeasuredSNR(float snr_db, SNRSource source = SNRSource::NONE,
                        bool data_aided = false) {
        if (!std::isfinite(snr_db) || !acceptsRateSelectionSNR(source)) {
            return;
        }
        measured_snr_db_ = snr_db;
        measured_snr_source_ = source;
        measured_snr_data_aided_ = (source == SNRSource::MCDPSK_IN_BAND) && data_aided;
        measured_snr_valid_ = true;
        // Qualifying readings ALSO enter the connect-SNR pool
        // (population contract enforced inside addReading: data-aided MCDPSK_IN_BAND
        // + OFDM_BROADBAND only). Fed exactly where the scalar is assigned so the
        // trust/addressing surface is identical to the scalar's.
        connect_snr_pool_.addReading(snr_db, source, data_aided);
    }
    float getMeasuredSNR() const { return measured_snr_db_; }
    // Whether a received frame measures this station's link (A4): its SNR may set the scalar and
    // enter the connect pool, and it proves the peer alive. A compact frame does (its CRC is seeded
    // by the session pair); a v2 frame does when it is addressed to this station and, in a bound
    // session, comes from the peer (isThirdStationFrame).
    bool rxFrameMeasuresOurLink(const Bytes& data) const;
    SNRSource getMeasuredSNRSource() const { return measured_snr_source_; }

    // Set channel quality including fading detection
    // fading_index: the frame's fading index on the class scale (protocol::kFading*Max): OFDM the
    // session LTS index (INV-OFDM-FADING-INDEX-001), MC-DPSK frequency + temporal CV
    void setChannelQuality(float snr_db, float fading_index,
                           SNRSource source = SNRSource::NONE,
                           bool data_aided = false, float physical_db = NAN) {
        if (!std::isfinite(snr_db) || !acceptsRateSelectionSNR(source)) {
            return;
        }
        measured_snr_db_ = snr_db;
        measured_snr_source_ = source;
        measured_snr_data_aided_ = (source == SNRSource::MCDPSK_IN_BAND) && data_aided;
        measured_snr_valid_ = true;
        // See setMeasuredSNR — same feed, same contract. This feed
        // has the fading observed with the reading, so it rides along (the entry
        // pick pools FADING like it pools SNR — single-frame fading at
        // Watterson Good scatters 0.24-0.74 around the 0.65 class boundary).
        connect_snr_pool_.addReading(snr_db, source, data_aided, fading_index, physical_db);
        if (std::isfinite(fading_index)) {
            fading_index_ = fading_index;
            ms_since_fading_update_ = 0;
        }
    }
    float getFadingIndex() const { return fading_index_; }
    // When the peer, sending to this end, resends the group in flight (ms after its key-up): the
    // INFLIGHT-RTO table both ends build, for the last group this end framed (the window before any).
    // The listen-before-ACK deadline reads it; 0 outside a connected wideband OFDM session.
    uint32_t expectedPeerResendMs() const {
        if (state_ != ConnectionState::CONNECTED || negotiated_mode_ != WaveformMode::OFDM_CHIRP) {
            return 0;
        }
        const size_t frames = last_rx_group_frames_ > 0 ? last_rx_group_frames_
                                                        : arq_.getWindowSize();
        return arq_.ackTimeoutForFrameCount(frames);
    }

    // Doppler coherence (channel coherence-TIME) measured by the OFDM demodulator. Unlike
    // fading_index (fade DEPTH), this discriminates Good (slow fading) from Moderate (fast);
    // valid only after enough OFDM data has pooled (~8 frames). Consumed via
    // connection_policy::coherenceAdjustedFadingIndex in the rate-decision handlers.
    // See docs/CHANNEL_DISCRIMINATOR_DESIGN_2026_06_15.md.
    // Handoff §6: the fade-averaged PHYSICAL channel SNR distribution measured
    // across the handshake (decoder ring, linear-mean, dial convention) — the
    // physics ceiling for the entry pick (connectSelectionSnrDb cap).
    void setPhysicalChannelStats(float mean_db, float spread_db, uint32_t n) {
        physical_channel_mean_db_ = mean_db;
        physical_channel_spread_db_ = spread_db;
        physical_channel_n_ = n;
    }

    void setChannelCoherence(float coherence_score, float doppler_hz, bool valid) {
        // BUG-DOPPLER-COHERENCE-MODECHANGE-WIPE: while CONNECTED, a valid
        // Good/Moderate verdict is CARRIED at the Connection layer across any modem-layer
        // rebuild (MODE_CHANGE waveform recreation, full re-anchor, RX drains). The estimator
        // is a cumulative mean that never un-validates on its own, so an invalid feed while
        // connected can only mean "the decoder-side pool was reset" — hold the last valid
        // verdict instead of reverting the rate ladder to the blind fading_index during the
        // ~30 s re-pooling window. Cleared at the connection boundary (enterConnected /
        // reset), so a stale verdict never leaks across connections or into the CONNECT-time
        // pick (coherence is always invalid at CONNECT).
        //
        // doppler_hz (§RETX-PACING plumb) rides the same feed with the same
        // hold-last-valid semantics. It is the estimator's SECONDARY/approximate RMS-Doppler
        // readout (fixed nominal cadence, doppler_coherence_estimator.hpp) — consumed ONLY
        // by the order-of-magnitude retx trough-pacing deferral (clamp-bounded), never by a
        // decode decision. 0 = "not estimable" (the policy falls back to the fading-index-
        // derived ITU-R design Doppler).
        if (!valid && coherence_valid_ && state_ == ConnectionState::CONNECTED) {
            return;
        }
        coherence_score_ = coherence_score;
        coherence_doppler_hz_ =
            (std::isfinite(doppler_hz) && doppler_hz > 0.0f) ? doppler_hz : 0.0f;
        coherence_valid_ = valid;
    }

    // Software-ALC (BUG-QAM16-RIG-LEVEL-BUDGET) receiver side: per-burst RX level
    // verdict from the decoder (connection_policy::RxLevelVerdict as int) with its
    // measurement seq. Fed by the modem binding BEFORE onBurstGroupReceived so the
    // advisory derived here rides on THIS group's tone-burst ACK. A repeated seq
    // (stale re-feed, e.g. a timed-out group) is ignored — LOW streaks only grow on
    // fresh measurements.
    void setRxLevelVerdict(int verdict, uint32_t seq);

    // RX-AUTHORITY: the decoder has measured this link's OFDM channel (its LTS/pilot SNR
    // estimate exists). The modem binding calls it BEFORE onBurstGroupReceived; until it has
    // this connection, the receiver commands no rung (updateRxAuthorityCommand). Only the fact
    // is consumed: the latent controller reads no SNR.
    void noteBurstChannelMeasured() { burst_channel_measured_ = true; }

    // The EVM rate selector: every data frame's EVM SNR for THIS group (decoder-ordered; NaN where a
    // frame was not measured). Fed BEFORE onBurstGroupReceived so the rung command this
    // group's ACK carries uses it; consumed once.
    // carriers: the same frames' carriers as measured (ofdm/effective_snr.hpp; empty when the
    // receiver measured none).
    void setBurstFrameEvms(const std::vector<float>& evm_db,
                           const std::vector<FrameCarrierReadings>& carriers = {}) {
        burst_obs_frame_evm_db_ = evm_db;
        burst_obs_frame_carriers_ = carriers;
    }
    // The same group's frames' power-weighted raw temporal CV^2 of the pilot magnitudes (-1 where
    // unmeasured); with the frames' EVM, the 500 Hz steadiness test (connection_policy::
    // withinFrameSteady). Consumed once per group.
    void setBurstFrameTemporalCvs(const std::vector<float>& tcv) { burst_obs_frame_tcv_ = tcv; }

    // PEAK-LIMITED TX (connection_policy::selectLadderRungPaprCorrected): how much weaker this
    // station's OFDM data bursts leave its transmitter than its MC-DPSK handshake frames, in dB of
    // average in-band power at the same peak, measured by the audio TX path on its own bursts.
    // The responder applies it to the PEER's CONNECT: the gap is a property of the waveforms and
    // of the TX normalization, which both stations share (same modem build, both hardware or both
    // simulator), so our own offset stands in for the peer's.
    // Lock-free (an atomic store): the TX path can run inside a Connection callback that already
    // holds the protocol mutex. 0 = no correction; ULTRA_PAPR_SNR_CORRECTION=0 forces 0.
    void setTxPaprOffsetDb(float db) { tx_papr_offset_db_.store(db, std::memory_order_relaxed); }
    float txPaprOffsetDb() const {
        if (!connection_policy::paprSnrCorrectionEnabled()) return 0.0f;
        const float live = tx_papr_offset_db_.load(std::memory_order_relaxed);
        return papr_offset_read_ ? papr_offset_read_(live) : live;
    }
    // The engine trace's seam on the two inputs written lock-free from other threads (the PAPR
    // offset, the unsent-ID note): what a read saw is the input, not when the write landed. Each
    // hook takes the live value and returns the one to use (a replay's recorded one).
    void setLockFreeReadHooks(std::function<float(float)> papr_offset,
                              std::function<bool(bool)> id_lead_unsent) {
        papr_offset_read_ = std::move(papr_offset);
        id_lead_unsent_read_ = std::move(id_lead_unsent);
    }

    // Software-ALC sender side: fires when a decoded tone-burst ACK carries a
    // non-hold drive advisory (1=up, 2=down) while we have in-flight data. Runs
    // under the ProtocolEngine mutex — the host must NOT call back into the
    // protocol from it (atomics + logging only). group_seq lets the host dedup
    // repeat-ACK detections (one adjustment per ACKed group).
    using DriveAdvisoryCallback = std::function<void(uint8_t advisory, uint8_t group_seq)>;
    void setDriveAdvisoryCallback(DriveAdvisoryCallback cb) {
        on_drive_advisory_ = std::move(cb);
    }

    // Callback when remote station requests mode change
    // Data-mode-changed callback. cw_count is the negotiated fixed-frame CW
    // count for the new rate (1..8) — host updates encoder/decoder from this
    // value directly. Host MUST NOT call back into ProtocolEngine from this
    // callback (mutex held; re-entry will deadlock).
    // snr_is_wire: true when snr_db arrived over the wire (peer's measurement:
    // CONNECT_ACK on the initiator, MODE_CHANGE on the receiver); false when it is
    // this station's OWN local reading (responder connect-time pick, sender-side
    // MODE_CHANGE commit) — the GUI must label the source accordingly (a LOCAL
    // reading must never show as "(wire_peer)").
    // The session's addresses (24-bit callsign hashes), fired on entering CONNECTED.
    using SessionAddressesCallback = std::function<void(uint32_t local_hash, uint32_t remote_hash)>;
    void setSessionAddressesCallback(SessionAddressesCallback cb) { on_session_addresses_ = std::move(cb); }
    // The session's callsigns, fired on entering CONNECTED after the addresses: this station's own
    // with its hash, and the peer's as its handshake frame (CONNECT / CONNECT_ACK) named it with the
    // address that frame came from ("" when it carried a hash alone). Not checked against each
    // other: a consumer that keeps a name for a hash checks hashCallsign(call) == hash (the
    // callbook, INV-CALLBOOK-001). Protocol mutex held.
    using SessionCallsignsCallback = std::function<void(const std::string& local_call, uint32_t local_hash,
                                                        const std::string& peer_call, uint32_t peer_hash)>;
    void setSessionCallsignsCallback(SessionCallsignsCallback cb) { on_session_callsigns_ = std::move(cb); }

    using DataModeChangedCallback = std::function<void(Modulation mod, CodeRate rate,
                                                        int cw_count,
                                                        float snr_db, float peer_fading_index,
                                                        int mc_dpsk_num_carriers,
                                                        int mc_dpsk_samples_per_symbol,
                                                        bool snr_is_wire)>;
    void setDataModeChangedCallback(DataModeChangedCallback cb) { on_data_mode_changed_ = cb; }

    // Request mode change to remote station
    void requestModeChange(Modulation new_mod, CodeRate new_rate, float measured_snr, uint8_t reason);

    // DESC-SWITCH RX notification
    // (docs/MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md §5.1): the decoder
    // consumed a BURST_HEADER descriptor whose mod/rate differs from the current data
    // mode — follow it at the protocol layer (RX-side applyDataMode + ARQ reconfig +
    // GUI notify). Fires NO MODE_CHANGE ACK machinery — confirmation is the group's
    // tone-burst ACK, implicit and free.
    // Wired decoder → ModemEngine → frontend binding → ProtocolEngine, mirroring
    // onBurstGroupReceived (same thread/locking class).
    void onDescriptorModeChange(Modulation mod, CodeRate rate, int cw_per_frame);

    void reset();

private:
    void setPhyMaskV1Negotiated(bool enabled);
    static bool acceptsRateSelectionSNR(SNRSource source) {
        return source == SNRSource::NONE ||
               source == SNRSource::IDLE_IN_BAND ||
               source == SNRSource::OFDM_BROADBAND ||
               source == SNRSource::MCDPSK_IN_BAND;
    }

    // ── connect-SNR pool accessors ──
    // Tc for decorrelation clustering / wire freshness — the SAME derivation chain as
    // the retx trough pacing (measured Doppler when the coherence verdict is valid,
    // else the ITU-R design Doppler of the coherence-adjusted fading class); no tuned
    // ms constants. AWGN class => UINT32_MAX (all readings are one stationary cluster).
    uint64_t connectSnrPoolTcMs() const {
        const float doppler_hz = coherence_valid_ ? coherence_doppler_hz_ : 0.0f;
        return connection_policy::coherenceTimeMsForDoppler(
            connection_policy::retxTroughDopplerHz(doppler_hz, fading_index_,
                                                   coherence_score_, coherence_valid_));
    }
    // Entry-pick value: clustered dB-mean of the handshake population (data-aided
    // MCDPSK_IN_BAND readings; no age gate — the pool is cleared at connection
    // boundaries, so its horizon IS the handshake scope). Falls back to the scalar
    // when the pool has no qualifying reading (e.g. training-only decodes).
    float rateSelectionSnrDb(uint64_t max_age_ms = UINT64_MAX) const {
        const float agg = connect_snr_pool_.clusteredDbMeanDb(
            connectSnrPoolTcMs(), /*handshake_only=*/true, max_age_ms);
        return std::isfinite(agg) ? agg : measured_snr_db_;
    }
    // Entry-pick FADING, parallel to rateSelectionSnrDb()
    // (BUG-CONNECT-FADING-VARIANCE): the fading pooled from the same handshake
    // readings, clustered by the same Tc. A SINGLE CONNECT frame's fading at
    // Watterson Good scatters 0.24-0.74 (~19% false-Moderate) around the
    // Good/Moderate boundary 0.65 — one 0.66 reading would mis-class a true-Good
    // channel Moderate and enter at QPSK R1/4 (see
    // docs/CONNECT_ENTRY_CALIBRATION_2026_07_03.md). Falls back to the scalar
    // fading_index_ when no qualifying reading carries fading. Entry-pick consumers ONLY;
    // non-entry uses of fading_index_ (window sizing, file-block sizing, wire
    // freshness, Tc derivation) intentionally keep the live scalar.
    float rateSelectionFadingIndex(uint64_t max_age_ms = UINT64_MAX) const {
        const float agg = connect_snr_pool_.clusteredFadingIndex(
            connectSnrPoolTcMs(), /*handshake_only=*/true, max_age_ms);
        return std::isfinite(agg) ? agg : fading_index_;
    }
    // data_aided flag matching rateSelectionSnrDb()'s VALUE: the pool aggregate is
    // data-aided by construction (population contract); the scalar fallback keeps the
    // scalar's flag. Keeps the connectSelectionSnrDb saturation-bound semantics exact.
    bool rateSelectionSnrDataAided(uint64_t max_age_ms = UINT64_MAX) const {
        const float agg = connect_snr_pool_.clusteredDbMeanDb(
            connectSnrPoolTcMs(), /*handshake_only=*/true, max_age_ms);
        return std::isfinite(agg) ? true : measured_snr_data_aided_;
    }
    // MODE_CHANGE wire embed: pool mean over ALL qualifying readings younger than
    // 3*Tc, else the -10 dB stale sentinel (wire byte 0 — the receiver's existing
    // "peer SNR n/a" rendering; no receiver change).
    float wireSnrDb() const {
        const uint64_t tc_ms = connectSnrPoolTcMs();  // <= UINT32_MAX: 3*Tc can't overflow
        const float agg = connect_snr_pool_.clusteredDbMeanDb(
            tc_ms, /*handshake_only=*/false,
            /*max_age_ms=*/tc_ms * connection_policy::kConnectWireSnrFreshTcMultiple);
        return std::isfinite(agg) ? agg : connection_policy::kConnectSnrStaleSentinelDb;
    }

    // The freshness-gated value above is for the WIRE, where the stale sentinel is
    // exactly right: it encodes to byte 0 and the peer renders "n/a". It must NEVER
    // reach a DECISION. -10.0 dB is simultaneously the stale marker and the lowest
    // encodable reading, so a numeric consumer cannot tell "no measurement" from
    // "catastrophic channel" — and will pick the most conservative geometry for a
    // link that may be perfectly healthy (repeated demotes at SNR=-10.0 during a
    // file transfer).
    //
    // Decisions fall back to the last real scalar. measured_snr_db_ is only ever
    // assigned from a finite reading that passed acceptsRateSelectionSNR(), so it is
    // a measurement or nothing — never the sentinel.
    float decisionSnrDb() const {
        return connection_policy::decisionSnrFromWire(wireSnrDb(), measured_snr_db_);
    }

    // Same freshness contract as wireSnrDb for the MODE_CHANGE fading byte: the
    // sender's fading_index_ freezes between sparse control decodes exactly like
    // the SNR does (on the rig a frozen peer_fading sat at 0.42/0.70 for 300+ s on the
    // wire). Stale -> -1.0, which encodeFadingIndex maps to the wire "unknown"
    // byte 0 -> the receiver's n/a render.
    float wireFadingIndex() const {
        const uint64_t fresh_ms =
            connectSnrPoolTcMs() * connection_policy::kConnectWireSnrFreshTcMultiple;
        return ms_since_fading_update_ <= fresh_ms ? fading_index_ : -1.0f;
    }

    ConnectionConfig config_;
    ConnectionState state_ = ConnectionState::DISCONNECTED;

    // Callsigns
    std::string local_call_;
    std::string remote_call_;
    std::string pending_remote_call_;

    // Remote station hashes (for routing when callsign unknown)
    uint32_t remote_hash_ = 0;
    uint32_t pending_remote_hash_ = 0;

    // An inbound CONNECT waiting for the operator (auto_accept off). The whole frame is kept and
    // answered through the auto-accept path (answerInboundConnect), so a manual answer cannot drift
    // from an automatic one. pending_remote_call_ / pending_remote_hash_ name its caller while it
    // is parked (frames are resolved and teardown is gated by them).
    struct ParkedCall {
        enum class Decision : uint8_t { PENDING, ACCEPT, REJECT };
        v2::ConnectFrame frame;       // the caller's latest CONNECT (its retries refresh it)
        std::string src_call;         // empty = a hash-only CONNECT
        uint32_t since_heard_ms = 0;  // modem time since that CONNECT was received
        // ACCEPT / REJECT: the operator answered after the caller stopped listening for the CONNECT
        // it had sent; the answer goes on reception of its next one.
        Decision decision = Decision::PENDING;
    };
    std::optional<ParkedCall> parked_call_;

    // Exact operator fields placed in our outbound CONNECT.  Environment forces are
    // resolved into the wire request here (they do not otherwise live in config_), and
    // the CONNECT_ACK must echo every non-AUTO field or the initiator aborts rather than
    // running a split PHY.  Also supplies the QSO-scoped adaptation pin after env changes.
    Modulation outbound_forced_modulation_ = Modulation::AUTO;
    CodeRate outbound_forced_code_rate_ = CodeRate::AUTO;

    // Waveform mode
    WaveformMode narrowband_override_ = WaveformMode::AUTO;  // Session-scoped, cleared on disconnect/reset
    WaveformMode negotiated_mode_ = WaveformMode::OFDM_CHIRP;
    uint8_t remote_capabilities_ = ModeCapabilities::OFDM_CHIRP;
    WaveformMode remote_preferred_ = WaveformMode::OFDM_CHIRP;
    bool phy_mask_v1_negotiated_ = false;

    // Data modulation and code rate (adaptive)
    Modulation data_modulation_ = Modulation::DQPSK;
    CodeRate data_code_rate_ = CodeRate::R1_4;
    int data_frame_cw_count_ = v2::kDefaultFixedFrameCodewords;
    uint16_t mode_change_seq_ = 0;  // Sequence number for MODE_CHANGE frames
    float measured_snr_db_ = 15.0f;  // Routed SNR measured by modem (see source).
    float physical_channel_mean_db_ = 0.0f;   // §6 entry cap (dial convention)
    float physical_channel_spread_db_ = 0.0f;
    uint32_t physical_channel_n_ = 0;
    SNRSource measured_snr_source_ = SNRSource::NONE;
    bool measured_snr_data_aided_ = false;  // measured_snr_db_ is the data-aided MC-DPSK estimate
    bool measured_snr_valid_ = false;
    // BUG-CONNECT-SNR-VARIANCE: ring of the last qualifying SNR
    // readings (see ConnectSnrPool contract in connection_policy.hpp). Aged from
    // Connection::tick (modem-time); cleared in reset()/enterDisconnected() so
    // nothing leaks across sessions. Consumed via rateSelectionSnrDb()/wireSnrDb().
    connection_policy::ConnectSnrPool connect_snr_pool_;
    float fading_index_ = 0.0f;      // last measured fading index (class scale, kFading*Max)
    // Modem-time ms since fading_index_ was last measured (saturating; aged in
    // tick beside the SNR pool). Starts stale so a never-measured value can't
    // masquerade as fresh on the wire.
    uint32_t ms_since_fading_update_ = 0x7FFFFFFF;
    float coherence_score_ = 0.0f;   // Doppler coherence (|H|^2 autocorr); high=Good slow fading
    float coherence_doppler_hz_ = 0.0f;  // measured RMS Doppler (Hz) riding the coherence feed;
                                         // 0 = not estimable (retx trough pacing falls back to
                                         // the fading-index-derived design Doppler)
    bool coherence_valid_ = false;   // true once enough OFDM data pooled for a trusted verdict

    // MODE_CHANGE timeout/retry tracking
    bool mode_change_pending_ = false;
    uint32_t mode_change_timeout_ms_ = 0;
    int mode_change_retry_count_ = 0;
    Modulation pending_modulation_ = Modulation::DQPSK;
    CodeRate pending_code_rate_ = CodeRate::R1_4;
    uint8_t pending_cw_count_ = 0;  // 0 = use applyDataMode's default
    LadderRungId pending_ladder_rung_id_ = LadderRungId::UNKNOWN;
    // The current MODE_CHANGE retry's carrier-sense hold since it came due (bounded by one retry
    // interval, INV-CONNECT-LBT-001).
    bool mode_change_busy_holding_ = false;
    uint32_t mode_change_busy_hold_ms_ = 0;
    float pending_snr_db_ = 15.0f;
    float pending_fading_index_ = 0.0f;
    uint8_t pending_reason_ = 0;
    // One-shot §2.6-arm-3 mitigation: the first burst after a descriptor-committed
    // switch MUST carry a full chirp+LTS anchor (fresh |H| under the new pilot/carrier
    // geometry). Armed by commitLocalModeSwitch, consumed by flushBurstBuffer's
    // on_transmit_burst_ force_full_preamble argument; cleared at session boundaries.
    bool desc_switch_full_anchor_pending_ = false;
    // Four retries at the single-control geometry deadline. Wide OFDM defaults to
    // 8 s (also >= one capped coherence interval), and retry egress is carrier-sense
    // gated. The receiver sends one immediate ACK; duplicate requests earn one
    // fresh re-ACK, so every retry is useful time diversity rather than an ACK train
    // inside one fade.
    static constexpr int MODE_CHANGE_MAX_RETRIES = 4;

    // ==== BUG-MC-RETRY-SPURIOUS: receiver MODE_CHANGE dedup ====
    // Last MODE_CHANGE actually APPLIED this connection. A re-arriving copy with the
    // same (seq, mod, rate) is the sender's diversity copy / spurious retry: it means
    // the sender may have missed our ACKs, so the calibrated response is ONE re-ACK
    // copy — not a re-apply, not a GUI re-notify, not a fresh fading-aware repeat set
    // (handleModeChange, connection_handlers.cpp). Dedup keys on the full tuple, not
    // seq alone: mode_change_seq_ is never reset per-session on the sender, but a peer
    // RESTART restarts its counter — the tuple guards that seq-reuse corner.
    // handleModeChange sets it; handleConnect/handleConnectAck and
    // enterConnected()/enterDisconnected() (connection_session.cpp) clear it.
    bool last_applied_mode_change_valid_ = false;
    uint16_t last_applied_mode_change_seq_ = 0;
    Modulation last_applied_mode_change_mod_ = Modulation::DQPSK;
    CodeRate last_applied_mode_change_rate_ = CodeRate::R1_4;
    // ==== end receiver MODE_CHANGE dedup ====

    // ARQ for reliable data transfer (Selective Repeat for higher throughput)
    SelectiveRepeatARQ arq_;
    fec::SoftCombineBuffer soft_combine_harq_;

    // File transfer controller
    FileTransferController file_transfer_;
    std::optional<std::string> queued_file_path_;
    uint64_t queued_file_order_ = 0;
    uint64_t next_queued_operation_order_ = 1;

    // Message fragmentation (TX) - splits long messages across multiple ARQ frames
    struct QueuedPayload {
        Bytes data;
        bool binary_payload = false;
        uint64_t message_token = 0;
        uint64_t enqueue_order = 0;
    };
    std::deque<QueuedPayload> queued_payloads_;
    std::vector<Bytes> pending_tx_fragments_;
    std::vector<uint8_t> pending_tx_fragment_flags_;  // Per-fragment flags, cut with the payload
    std::vector<uint64_t> pending_tx_fragment_message_tokens_;
    size_t next_fragment_idx_ = 0;
    size_t acked_fragment_count_ = 0;  // Actual ACKs received (vs next_fragment_idx_ = submitted)
    struct OutboundMessageTxRecord {
        uint64_t token = 0;
        std::string text;
        std::string remote_call;
        size_t expected_fragments = 0;
        size_t assigned_fragments = 0;
        uint16_t first_seq = 0;
        uint16_t last_seq = 0;
        bool first_seq_valid = false;
        bool submitted_reported = false;
        bool terminal_reported = false;
        std::chrono::steady_clock::time_point submitted_at{};
        // Wire identity of the logical object (PayloadType::TEXT_MESSAGE_OBJECT).
        // Constant across geometry re-grids — that is what makes the resend
        // idempotent at the peer.
        uint8_t object_id = 0;
        // Admission rank, so a re-gridded object rejoins the cross-class FIFO in
        // its original position rather than at the back.
        uint64_t enqueue_order = 0;
        uint8_t geometry_regrid_attempts = 0;
        // A binary block (PayloadType::BINARY_OBJECT) rather than a text message.
        bool binary = false;
        // Resume across re-grids (PayloadType::OBJECT_RESUME): the object's wire bytes the peer
        // holds as a contiguous prefix (fragments retired in order), and where the current
        // attempt's payload starts in them (0 = a whole-object attempt, no resume header).
        uint32_t confirmed_wire_bytes = 0;
        uint32_t attempt_offset = 0;
    };
    std::deque<OutboundMessageTxRecord> outbound_message_tx_records_;
    uint64_t next_outbound_message_token_ = 1;
    uint8_t next_outbound_message_object_id_ = 1;
    // A message object may be re-fragmented onto a new geometry at most this many
    // times. An object that re-grids forever on a flapping ladder is worse for the
    // operator than one that fails once with an honest reason.
    static constexpr uint8_t kMaxMessageGeometryRegridAttempts = 2;  // failure-driven changes only
    bool receiver_commanded_geometry_change_ = false;
    bool pending_mode_change_receiver_commanded_ = false;
    uint64_t arq_submit_message_token_ = 0;
    std::deque<MessageTxStatusEvent> pending_message_tx_status_events_;
    size_t message_tx_status_deferral_depth_ = 0;
    bool message_tx_status_dispatch_active_ = false;

    // ARQ records a sequence before invoking the physical transport. Hold
    // application-visible status callbacks until the complete logical submit
    // stack has unwound, so a SUBMITTED callback may safely abort/reset/re-enter.
    class MessageTxStatusDeferralGuard {
    public:
        explicit MessageTxStatusDeferralGuard(Connection& owner)
            : owner_(owner) {
            ++owner_.message_tx_status_deferral_depth_;
        }
        ~MessageTxStatusDeferralGuard() {
            if (owner_.message_tx_status_deferral_depth_ > 0) {
                --owner_.message_tx_status_deferral_depth_;
            }
            owner_.drainMessageTxStatusEvents();
        }
        MessageTxStatusDeferralGuard(const MessageTxStatusDeferralGuard&) = delete;
        MessageTxStatusDeferralGuard& operator=(
            const MessageTxStatusDeferralGuard&) = delete;

    private:
        Connection& owner_;
    };

    // Message reassembly (RX) - accumulates fragments into complete messages
    Bytes rx_reassembly_buffer_;
    bool rx_reassembly_active_ = false;
    // The object being reassembled grew past kMaxObjectWireBytes: its fragments are dropped until
    // its final one, and the object is discarded, never delivered.
    bool rx_reassembly_overflow_ = false;
    bool rx_reassembly_binary_ = false;
    uint8_t rx_reassembly_epoch_ = 0;
    // The partial prefix of the object a move-epoch change interrupted ({type, id, content...}),
    // kept for its OBJECT_RESUME (BUG-OBJECT-REGRID-RESTARTS). One slot: fragments are sequential.
    Bytes rx_resume_stash_;
    // Identities of recently delivered message objects, most recent last. A resend
    // whose id is still here is dropped BEFORE any application callback fires — the
    // duplicate-suppression half of the idempotent-resend contract.
    //
    // Depth vs wrap: ids are allocated strictly "most recent + 1", so the id of a
    // NEW object is never in the window regardless of depth; the window only has to
    // outlive the re-grid attempts of one object. Eight is generous for a bound of
    // kMaxMessageGeometryRegridAttempts.
    std::deque<uint8_t> delivered_message_object_ids_;
    static constexpr size_t kDeliveredMessageObjectIdHistory = 8;

    // Connection timing
    uint32_t timeout_remaining_ms_ = 0;
    int connect_retry_count_ = 0;
    uint32_t connected_time_ms_ = 0;

    // Disconnect retransmission (initiator side)
    static constexpr uint32_t DISCONNECT_RETRANSMIT_FLOOR_MS = 5000;
    static constexpr int DISCONNECT_MAX_RETRIES = 3;

    // Disconnect grace period (responder side)
    // After receiving DISCONNECT, stay connected briefly and re-send ACK
    // periodically to ensure the initiator gets it (fading can lose frames)
    bool disconnect_teardown_active_ = false;
    static constexpr uint32_t DISCONNECT_GRACE_LEGACY_MS = 5000;
    static constexpr uint32_t DISCONNECT_ACK_RETRANSMIT_FLOOR_MS = 2000;
    static constexpr int DISCONNECT_ACK_MAX_PROACTIVE_REPEATS_CAP = 2;

    // Calling waveform for the CONNECT.
    WaveformMode connect_waveform_ = WaveformMode::MC_DPSK;

    // Statistics
    ConnectionStats stats_;

    // Burst mode TX buffering (OFDM and MC-DPSK DATA)
    std::vector<Bytes> burst_tx_buffer_;
    bool burst_mode_active_ = false;
    TransmitBurstCallback on_transmit_burst_;

    // ARQ timeout dispatch is transactional. SelectiveRepeatARQ publishes exact frame
    // identities during tick() without consuming retry/Karn/terminal state; Connection
    // evaluates its stuck/collapse escape at the safe post-tick boundary and then commits
    // or cancels them. Otherwise the escape can queue a replacement burst behind 7-10
    // seconds of waveform it has just declared obsolete (or a discarded intent can burn
    // retry budget without ever going on air).
    bool arq_tick_in_progress_ = false;
    std::vector<Bytes> staged_timeout_batch_;
    Modulation staged_timeout_mod_ = Modulation::QPSK;
    CodeRate staged_timeout_rate_ = CodeRate::R1_4;
    int staged_timeout_cw_ = 0;

    // Half-duplex INTERACTIVE mode (the TNC / Winlink-B2F path). The default
    // one-way burst file push lets the sole sender bypass the ISS/IRS turn gate
    // (design §14.27: ALPHA sends, BRAVO only listens+ACKs). That is WRONG for a
    // bidirectional B2F exchange where BOTH stations alternately transmit — they
    // key up uncoordinated and collide on the half-duplex channel. When this flag
    // is set, sendFile() keeps the turn gate: a station only starts its burst when
    // it holds the data turn (turn_.localHolds()), otherwise it queues + TURN_REQUESTs, and the peer
    // yields (TURNOVER) so the two directions serialize. Set true by ultra_tnc;
    // false for the GUI one-way file transfer.
    bool half_duplex_interactive_ = false;
    // Half-duplex INTERACTIVE: the ISS with an empty TX buffer turns the link over
    // to the IRS (the host-interface convention). For Winlink-B2F the connecting station (initiator/
    // ISS) has nothing to send first (the answering station sends the SID), so it yields
    // the DATA turn to the responder once connected + settled. Done once per session.
    bool interactive_initiator_yield_done_ = false;
    uint32_t interactive_yield_log_throttle_ms_ = 0;
    uint32_t interactive_anchor_rearm_ms_ = 0;

    // §14.36 BER-driven per-block rate adaptation. The SENDER runs the controller
    // on the receiver's per-group decode headroom.
    // Mid-transfer rate/mod MOVES are live for connected wideband and narrowband OFDM; pin
    // with ULTRA_LOCK_RATE=1. This gates the rate physically changing.
    bool rateAdaptationActive() const;
    // The operator pinned this QSO's data profile (forced CONNECT fields, an environment force, or
    // ULTRA_LOCK_RATE), or rate adaptation is off: nothing moves the rung. rateAdaptationActive
    // (OFDM), waveformFollowActive and the MC-DPSK rung actuators all read it
    // (BUG-FORCED-PROFILE-MCDPSK-RUNG-UNPINNED).
    bool dataProfilePinned() const;
    // The OFDM rung ladder this session adapts on: wideband and narrowband OFDM.
    bool ofdmRateLadderActive() const;
    // Whether the entry caps apply (wideband OFDM only): the caps that start low for the
    // controller to climb from (capInitialOFDMRate, the RX-authority first-group probe). A
    // narrowband session enters at its measured ladder pick and climbs from there.
    bool entryRateCapsApply() const;
    // Polled from tick(): a frame stuck at a too-aggressive rate (the fade troughs keep killing it,
    // so it produces no group ACK and the clean-boundary gate can't help) escape-drops one rung.
    void maybeEscapeStuckFrame();
    // ── Retx trough pacing + collapse-conditioned escape ──────────────────────────────
    // docs/RETX_PACING_DESIGN_2026_07_03.md: after a zero-progress (silent) round the
    // next resend is held ~Tc so the channel decorrelates from the state that killed it.
    //
    // The stuck-frame escape's ACTION:
    // QAM16 (either rate) drops STRAIGHT to QPSK R3/4 (or the 16QAM R1/2 midrung); otherwise one
    // code-rate rung + noteRungFailed. Guards (mode_change_pending_, floor, in-flight) are
    // the caller's responsibility.
    void executeEscapeDrop(const char* trigger);
    // §1.3 scope gate: CONNECTED wideband OFDM (OFDM_CHIRP only — MC-DPSK/OFDM_NARROW are
    // explicitly out of scope, §6.2) on the unified tone-burst path, file SENDING with
    // in-flight bytes.
    bool retxPacingScopeActive() const;
    // §1.1 round accounting: progress_frames = the ARQ's lastAckProgressFrames() at a round
    // boundary (>0 progress ⇒ reset streak + early-release any hold; 0 ⇒ zero-progress round
    // ⇒ count it and arm the §1.2 deferral on BOTH triggers; <0 ⇒ no fresh ack
    // (dup/stale) ⇒ not a round).
    void noteArqRoundOutcome(int progress_frames, const char* origin);
    struct PhysicalDataRoundTiming {
        uint64_t waveform_samples = 0;
        uint64_t keyed_samples = 0;
        // RF waveform extent before ModemEngine's PA/audio guards.
        uint32_t waveform_airtime_ms = 0;
        // Complete processed buffer duration (waveform + configured lead/tail).
        // This is the physical play-head duration used by noteDataBurstKeydown.
        uint32_t airtime_ms = 0;
        uint32_t ack_timeout_ms = 0;
        uint32_t total_codewords = 0;
        uint8_t max_codewords = 0;
    };
    // For OFDM_CHIRP, read each serialized frame's advertised total_cw and derive the exact physical
    // airtime/RTO. Standalone frames and fixed multi-frame bursts all carry 648-bit codeword spans.
    PhysicalDataRoundTiming physicalDataRoundTiming(
        const std::vector<Bytes>& transmitted_frames,
        bool force_full_group_start = false) const;
    // Does a descriptor-committed switch to `target_rung` carry the full chirp+LTS group anchor? Always
    // under chirp acquisition. Under structure acquisition only on 500 Hz, and only to a rung that
    // decodes where cold acquisition is marginal (BUG-NARROW-SWITCH-GROUP-COLD-MISS): the switch demotes
    // the receiver's warm handoff (the geometry changes), and at AWGN 0 dB both cold detectors miss
    // the light group start - the structure statistic at its threshold (chi 31-33 against 30.8), the
    // light-LTS fallback 0.38-0.48 against 0.50 - while the chirp reads 0.93; at 3 dB the cold switches
    // are acquired. A switch to a rung whose 500 Hz 50 %-FER point (latentNarrowThetaForRung) is below
    // that floor is anchored; a climb to 8PSK and the dense rungs (7.4 dB and up) is not - an anchor
    // there costs 5-9 s per 8 KB transfer at 15-20 dB (two chirped groups per switch) and buys nothing.
    // Wideband switches without the anchor.
    bool rateSwitchCarriesAnchor(uint8_t target_rung) const;
    // Record the modeled end-of-key-down time of an OFDM data burst (flush time + exact
    // serialized-frame airtime) — the reference for T_defer's subtraction (§1.2).
    // Recording is unconditional; the deferral decision is noteArqRoundOutcome's. Wall
    // clock is correct here: the faithful gate and a real station both run wall==sample time.
    uint32_t noteDataBurstKeydown(const std::vector<Bytes>& transmitted_frames,
                                  bool force_full_group_start = false);
    uint32_t elapsedSinceLastDataBurstEndMs() const;
    // Consecutive zero-progress resend rounds at the current rung (§1.1); reset on ANY
    // progress, on mode change (applyDataMode — a new era), enterConnected and reset().
    int zero_progress_rounds_ = 0;
    // Consecutive escape drops with NO intervening ACK progress. Used to bound a
    // collapse episode through a fade null; every escape itself uses synchronized
    // MODE_CHANGE because silence does not prove descriptor receipt. Reset on any
    // ACK progress (noteArqRoundOutcome) and at QSO boundaries.
    int consecutive_escape_drops_ = 0;
    // Active trough-pacing hold (sender-local, ticks down in the CONNECTED tick BEFORE
    // runDeferredArqRefill; gates the turn refill — trigger #1. The slot-RTO trigger #2 is
    // gated by SelectiveRepeatARQ::deferPendingRetransmits armed alongside this).
    uint32_t retx_pace_hold_ms_ = 0;
    // Modeled end time of the last OFDM data-burst key-down (see noteDataBurstKeydown).
    std::chrono::steady_clock::time_point last_data_burst_end_{};
    SteadyClockFn steady_clock_;
    bool last_data_burst_end_valid_ = false;
    // Always true in production; unit tests clear it (ConnectionAdaptiveTestAccess::
    // disableAdaptiveRate) to hold the rate still while they drive other machinery.
    bool adaptive_rate_enabled_ = true;
    float last_group_quality_ = -1.0f;      // GUI: most recent group decode headroom
    // Software-ALC receiver-side state (per-connection; reset in enterConnected /
    // enterDisconnected). low_streak counts CONSECUTIVE fresh LOW verdicts (>=
    // kAlcLowStreakForUp -> advise "up"); clipped latches the latest verdict's clip
    // signature (advise "down" IMMEDIATELY); seq_seen dedups stale verdict re-feeds.
    int rx_level_low_streak_ = 0;
    bool rx_level_clipped_ = false;
    uint32_t rx_level_verdict_seq_seen_ = 0;
    bool rx_level_verdict_pending_for_group_ = false;
    // WAITING-REBASE voice identity/dedup (BUG-UNANCHORED-SILENCE-ESCAPE,
    // design §5.3). The unified BURST_HEADER transport seq is intentionally not
    // an ARQ sequence and currently stays zero, so it cannot identify successive
    // physical outcomes. The receiver instead stamps each locally-created voice
    // event with this dedicated mod-64 identity; cached RF repeats retain the
    // already-stamped payload. The sender remembers only the last identity so a
    // cached copy cannot re-expire the base slot. Zero-progress reset still runs
    // on EVERY voice copy (cheap, idempotent, and the point).
    uint8_t rebase_voice_event_seq_ = 0;
    int rx_rebase_voice_seq_seen_ = -1;
    // HALF-OPEN timeout accumulator: ms in CONNECTED with the
    // responder handshake never confirmed; 240 s -> release the session.
    uint32_t responder_half_open_ms_ = 0;
    // Responder, handshake unconfirmed: time since CONNECT_ACK or the last duplicate CONNECT. Past
    // one CONNECT retry interval with no duplicate, the initiator has the ACK (it would have retried)
    // and a TURN_REQUEST is safe (BUG-RESPONDER-NEVER-ASKS-TURN).
    uint32_t responder_quiet_ms_ = 0;
    // BUG-RESPONDER-HANDSHAKE-NEVER-CONFIRMS: single confirm site,
    // called from BOTH the classic frame path and the burst-group path (see .cpp).
    // The predicate prevents a mere PHY sync, an empty/failed group, or a frame from
    // another station from confirming a half-open responder session.
    bool isAuthoritativeResponderHandshakeFrame(const v2::HeaderInfo& header) const;
    // A frame addressed to this station by someone other than its session peer, while a session is
    // bound (A1): dropped before it reaches a handler or the ARQ window. Calls (the CONNECT family)
    // are the handshake's to answer.
    bool isThirdStationFrame(const v2::HeaderInfo& header) const;
    void maybeConfirmResponderHandshake(const char* evidence);

    // ── RX-AUTHORITY ────────────────────────────────────────────────────────────
    // The receiver measures, the receiver DECIDES: per burst group it picks a rung
    // (updateRxAuthorityCommand: latent controller + EVM selector) and stamps the resulting
    // CANONICAL RUNG INDEX (waveform_selection.hpp kRungIdx*) into the ACK's reinterpreted
    // [rate_hint(3)|rung_cmd(2)] bits. The sender obeys (descriptor commit); its
    // own mid-transfer drivers are inert. Sender ack-SILENCE
    // escapes stay live (no command crosses a blackout).
    // RECEIVER: the decoder has measured the OFDM channel this connection - an LTS reading
    // (noteBurstChannelMeasured) or a wire-proven group geometry (updateRxAuthorityCommand); no
    // rung is commanded before it.
    bool burst_channel_measured_ = false;
    // RECEIVER: canonical rung this end commands (0 = none); re-stamped on every
    // ACK emit until superseded by the next group's verdict.
    uint8_t rx_authority_cmd_ = 0;
    // MC-DPSK rate change (connection_policy::McDpskRateController). RECEIVER: the controller,
    // the constellation of the last delivered MC-DPSK frame and the frames delivered since the
    // controller last observed (0 = no new evidence, so an ACK repeat changes nothing).
    // SENDER: the newest ACK group_seq whose command was applied (stale ACKs are ignored) and
    // the arq time of the last timeout fallback (one step per timeout event).
    connection_policy::McDpskRateController mcdpsk_rate_ctl_;
    // Consecutive silent retransmission timeouts on the rung above 16-FSK (the sender's fallback
    // into 16-FSK waits for the second, maybeFallBackMcDpskRungOnTimeout).
    int mcdpsk_silent_timeouts_above_mfsk_ = 0;
    // Waveform follow state. The receiver commands a crossing in the ACK it sends from inside the
    // ARQ and follows when the peer's frames arrive on the other waveform (noteRxWaveform, its
    // second decoder). The sender's up-crossing is on probation until an ACK comes back for OFDM
    // data; it returns on its first timeout. An up-crossing that does not hold backs the gate off.
    connection_policy::UpCrossingGate up_crossing_gate_;
    // The tone ACK that launched this end's up-crossing (its repeats are consumed while the first
    // OFDM group is on air).
    // Retransmission-timeout rounds since the peer was last heard (any ACK round resets it): the
    // escapes need the latest round to have drawn an ACK (escapeHasPeerEvidence).
    int rto_rounds_since_peer_ack_ = 0;
    // A descriptor-committed rung switch the peer has not yet confirmed (BUG-SWITCH-SINGLETON-NO-
    // DESCRIPTOR): set at commitLocalModeSwitch, cleared by the first ACK with progress for a burst
    // sent after the commit (its frames were on the new rung, so the peer decoded them there).
    // Until then a one-frame burst is padded so the descriptor that announces the rung rides it.
    // 500 Hz steadiness: this end's receive-side verdict (EvmRateSelector::steadyChannel, set in
    // updateRxAuthorityCommand, sent as kDriveAdvisorySteadyHold) and the peer's for our bursts.
    bool rx_steady_channel_ = false;
    bool peer_reports_steady_ = false;
    bool rung_switch_unconfirmed_ = false;
    bool rung_switch_burst_sent_ = false;
    void noteRungSwitchBurstEgress(const std::vector<Bytes>& frames);
    bool escape_silence_hold_logged_ = false;
    bool waveform_follow_allowed_ = false;    // this QSO lets the ladder cross (no operator pin)
    int rx_follow_crater_streak_ = 0;        // OFDM receiver: groups in a row that delivered nothing
    int up_crossing_held_groups_ = -1;      // delivering OFDM groups since the last up-crossing
                                            // (-1 = not counting); 2 reset the backoff
    uint8_t rx_follow_crater_rung_ = 0;       // OFDM receiver: the rung of the last empty group
    // Down-crossing economics (connection_policy::followSkiRentalMs): what the current OFDM spell
    // delivered, on this end's clock. A delivery = an ACK with progress (sender) or a delivering
    // group (receiver); the trailing silence is not part of the rate, it is what is being decided.
    // Busy time only (OFDM with data in flight or an object incoming): idle is neither rate nor
    // silence.
    uint64_t follow_clock_ms_ = 0;
    uint64_t follow_ofdm_busy_ms_ = 0;            // busy time in this OFDM spell
    uint64_t follow_ofdm_busy_at_delivery_ms_ = 0;  // ... at its last delivery
    double follow_ofdm_bytes_ = 0.0;              // delivered in this OFDM spell
    uint64_t rx_follow_empty_since_ms_ = 0;      // receiver: when the current empty-group streak began
    // Sender: timeout rounds in a row with no ACK at all - the down-crossing's evidence floor. Its own
    // count: the collapse escapes consume zero_progress_rounds_, which made the crossing time
    // depend on when they last fired (far past the 60 s patience).
    int follow_silent_rounds_ = 0;
    bool in_waveform_crossing_ = false;  // applyWaveformCrossing is applying the data mode
    // A fallback MC-DPSK spell (crossed down from an OFDM link that was delivering): one-frame bursts
    // until it outlives connection_policy::followFallbackSmallWindowMs, then the full window.
    bool follow_fallback_spell_ = false;
    uint64_t follow_fallback_age_ms_ = 0;
    uint64_t follow_fallback_small_window_ms_ = 0;
    // Age of this end's last MC-DPSK burst verdict (ACK), on the connect-SNR pool's clock;
    // UINT64_MAX = none in this spell. Bounds the up-crossing pick to the burst being acknowledged.
    uint64_t ms_since_rx_burst_verdict_ = UINT64_MAX;
    Modulation rx_mcdpsk_last_modulation_ = Modulation::DBPSK;
    uint32_t rx_mcdpsk_frames_since_command_ = 0;
    int mcdpsk_last_command_group_seq_ = -1;
    // SENDER: an MC-DPSK up-step probes with the lower rung's window (mcDpskProbeBurstFrames): the
    // first bursts at the new rung carry at most mcdpsk_probe_cap_frames_ until an ACK newer than
    // the one that commanded the step confirms the rung. A no-op while both windows are equal (the
    // cap of 3); with a larger cap a failed probe would still cost only a small burst, which is
    // what the receiver's probe schedule prices.
    bool mcdpsk_probe_cap_active_ = false;
    size_t mcdpsk_probe_cap_frames_ = 0;
    int mcdpsk_probe_command_group_seq_ = -1;
    int rx_mcdpsk_margin_ = -1;  // -1 no test this burst, 0 failed, 1 passed
    // Consecutive clean (all_ok) group verdicts at the receiver: burst-ceiling prediction and
    // the latent selector's escalation evidence.
    int rx_auth_clean_streak_ = 0;
    // GROUP-SIZE LEVER: consecutive clean (full-retire, no-hole) ack rounds at
    // the current rung; >=2 unlocks the escalated burst-airtime ceiling.
    int burst_clean_group_streak_ = 0;
    // SENDER: last non-zero command index acted on (dedup — ACK repeats re-carry
    // the same command; obey once per distinct target).
    uint8_t tx_authority_last_obeyed_ = 0;
    void updateRxAuthorityCommand(bool all_ok, float quality, bool full_crater = false,
                                  float delivered_fraction = -1.0f,
                                  uint8_t delivered_frames = 0,
                                  uint8_t group_size = 0,
                                  bool geometry_proven = false);
    void failClosedLatentStartupProbeUnknown(const char* origin);
    void resetAdaptiveDecisionState();
    void resetOfdmLadderState();

    // ── Waveform follow (docs/WAVEFORM_FOLLOW_DESIGN_2026_11_11.md) ──
    // The connect-time pick on the session's pooled readings: the rung, and for wideband OFDM the
    // entry modulation/rate derived exactly as handleConnect derives them.
    struct SessionPick {
        connection_policy::LadderRung rung;
        Modulation mod = Modulation::DBPSK;
        CodeRate rate = CodeRate::R1_4;
        float selection_snr_db = 0.0f;
        float reading_db = 0.0f;        // the burst's pooled reading
        float physical_db = 0.0f;       // the burst's physical evidence (linear mean)
        uint32_t physical_n = 0;        // readings that carried one
        // The reading came from this burst's frames. False: none qualified, and the session's
        // last scalar SNR stood in (with the pool on, that scalar predates the spell).
        bool burst_reading = true;
        float rate_fading = 0.0f;       // the class input the ladder saw
        float papr_offset_db = 0.0f;    // the peak-control correction it applied
    };
    SessionPick sessionLadderPick() const;
    uint64_t mcDpskBurstSpanMs() const;
    bool escapeHasPeerEvidence(const char* which);
    Bytes physicalTurnEndWireCopy(const Bytes& frame) const;
    bool isCrossingLaunchAckCopy(
        const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload) const;
    // The connect-SNR pool and the verdict age share one clock (Connection::tick).
    void ageConnectSnrReadings(uint64_t elapsed_ms) {
        connect_snr_pool_.tick(elapsed_ms);
        if (ms_since_rx_burst_verdict_ != UINT64_MAX) {
            ms_since_rx_burst_verdict_ += elapsed_ms;
        }
    }
    // Frames an MC-DPSK burst may carry right now: 1 in a young fallback spell, the probe's
    // window while an up-step is unconfirmed, else no cap (0).
    size_t mcDpskTxInFlightCap() const;
    bool followFallbackSmallWindowActive() const {
        return follow_fallback_spell_ && negotiated_mode_ == WaveformMode::MC_DPSK &&
               follow_fallback_age_ms_ < follow_fallback_small_window_ms_;
    }
    bool waveformFollowActive() const;
    // Cross to the rung a session rung word names (an OFDM rung from MC-DPSK, an MC-DPSK rung
    // from OFDM): protocol geometry, per-waveform controllers, then the modem. False when the word
    // names no crossing from the current waveform.
    bool applyWaveformCrossing(uint8_t session_word, const char* reason);
    // Receiver, MC-DPSK session: after the burst's controller update, the up-crossing word to put
    // in this ACK (0 = none). Arms the deferred local crossing.
    uint8_t upCrossingWordForAck(bool clean);
    // Sender: a command word that crosses waveforms; true when it was obeyed.
    bool maybeObeyCrossingCommand(uint8_t command_word, const char* reason);
    // Receiver, OFDM session: a burst arrived after an up-crossing (true = something decoded).
    // Sender, OFDM session: an RTO while the up-crossing is on probation returns to MC-DPSK.
    void maybeAbandonCrossingOnTimeout(uint32_t elapsed_ms);
    void tickWaveformFollow(uint32_t elapsed_ms);
    void endCrossingProbe();
    // OFDM receiver: a group (or anchored burst) and what it delivered - the floor-crater rule.
    void noteRxOfdmGroupForFollow(bool delivered_any);
    // Down-crossing economics: feed and read the OFDM spell meter, and the silent time after which a
    // down-crossing pays (ski rental, capped where the ARQ would abandon a frame; the receiver's is
    // half a round earlier so it listens when the sender's first MC-DPSK burst comes).
    void noteFollowOfdmDelivery(int frames);
    void resetFollowOfdmSpell();
    double followOfdmBytesPerSecond() const;
    uint64_t followDownCrossingMs(bool receiver_side) const;
    uint64_t followOfdmSilentMs() const;
    // Down-crossing a station decides alone (no ACK to carry it): applies now, backs off the gate.
    void crossDownLocally(const char* reason);
    // OFDM sender: rounds without progress at one rung -> MC-DPSK (polled before the escapes).
    void maybeCrossDownOnCollapse();

    // Outcome-fitted latent rate state; consumes no SNR, so no calibration
    // offset can reach the rate decision.
    LatentRateController latent_ctl_;
    // Effective-SNR selector (evm_rate_selector.hpp) — per-rung counterfactual success from the
    // decision-directed EVM of recently received frames (evm_rate_selector.hpp).
    EvmRateSelector evm_selector_;
    // This group's per-data-frame EVM SNR (dB, NaN = not measured), fed by the modem binding
    // before onBurstGroupReceived and consumed by the selector exactly once.
    std::vector<float> burst_obs_frame_evm_db_;
    std::vector<FrameCarrierReadings> burst_obs_frame_carriers_;
    std::vector<float> burst_obs_frame_tcv_;
    // The last three groups' worst within-frame variation (-1: a group with an unmeasured frame).
    std::array<float, 3> recent_group_max_tcv_{{-1.0f, -1.0f, -1.0f}};
    size_t recent_group_tcv_count_ = 0;
    std::atomic<float> tx_papr_offset_db_{0.0f};
    std::function<float(float)> papr_offset_read_;   // setLockFreeReadHooks
    std::function<bool(bool)> id_lead_unsent_read_;
    // The automatic connect selector's coherent rung BEFORE the conservative
    // first-group cap.  The cap controls only what goes on air; it must not tell
    // the outcome estimator that a strong link was initially believed weak.
    // Consumed exactly once when the first real group seeds latent_ctl_.
    uint8_t latent_bootstrap_rung_ = kRungIdxNone;
    // One-shot startup exploration for the otherwise unidentifiable R1/2 saturation
    // region.  A clean robust rung cannot reveal how much margin exists above it, so an
    // unforced QSO may spend exactly one R2/3 group after two trusted clean R1/2 groups.
    // The receiver keeps the command standing until descriptor adoption; the first
    // non-clean or geometry-unknown result rolls straight back and spends the probe.
    // `allowed` is also the QSO-scoped operator-profile gate: a CONNECT-forced rung
    // freezes the entire latent command, not merely this special probe.
    bool latent_startup_probe_allowed_ = true;
    bool latent_startup_probe_waiting_ = false;
    bool latent_startup_probe_spent_ = false;
    int latent_startup_probe_clean_groups_ = 0;
    int latent_startup_probe_pending_base_groups_ = 0;
    bool latent_startup_probe_rollback_pending_ = false;
    bool latent_startup_probe_failed_ = false;
    // Sender half of the one-shot contract. If the first higher-rung physical group
    // reaches RTO with no ACK, timeout egress is canceled and a synchronized base-rung
    // rollback runs before any retransmission.
    bool tx_latent_startup_probe_active_ = false;
    bool tx_latent_startup_probe_airborne_ = false;
    bool tx_latent_startup_probe_timeout_rollback_pending_ = false;
    uint8_t tx_latent_startup_probe_base_rung_ = kRungIdxNone;
    // One tone-ACK seq/epoch episode may revise its cumulative mask and authority
    // command down (probe UP then timeout rollback), never back up via a delayed
    // stale copy carrying an older mask.
    bool tx_authority_ack_identity_valid_ = false;
    uint8_t tx_authority_ack_group_seq_ = 0;
    uint16_t tx_authority_ack_frame_mask_ = 0;
    uint8_t tx_authority_ack_move_epoch_ = 0;
    uint8_t tx_authority_ack_lowest_cmd_ = kRungIdxNone;
    std::chrono::steady_clock::time_point goodput_last_verdict_{};
    bool goodput_last_verdict_valid_ = false;

public:
    // ANCHORED-BURST ACK BACKSTOP: the decoder accepted an expected full
    // anchor but the burst framed NO group (descriptor unreadable in a deep
    // fade). Emit exactly one re-confirm ack + crater verdict so the sender is
    // never ack-starved by an anchored burst.
    void noteAnchoredBurstNoGroup(bool payload_seen = false);
    // Decoder state-only provenance: an attempted physical burst could not yield
    // trustworthy k/M. Cancel a pending startup probe without emitting an ACK or
    // feeding a fabricated outcome to the selector.
    void noteBurstOutcomeUnknown();

private:
    void maybeObeyAuthorityCommand(uint8_t cmd_idx,
                                   bool accepted_clean_round = false);
    bool acceptAuthorityCommandRevision(uint8_t cmd_word, uint8_t group_seq,
                                        uint16_t frame_mask, uint8_t move_epoch);
    bool startupProbeHasSufficientPayload() const;
    // Sender-side economic guard for ordinary automatic UP commands.  The latent
    // selector prices a complete target-rung burst; do not execute that steady-state
    // choice when the active file tail cannot supply one such burst.  Reliability
    // demotions deliberately bypass this guard.
    bool authorityClimbHasSufficientPayload(Modulation target_mod,
                                            CodeRate target_rate,
                                            int post_ack_clean_streak) const;
    void handleLatentStartupProbeTimeoutRollback();
    std::string last_adaptive_action_;      // GUI: short human-readable action
    // [LADDER] per-transfer telemetry (sender-side, pure observability): time-in-rung
    // percentages + mid-stream move count, logged ONCE at transfer completion, e.g.
    //   [LADDER] qpsk_r23=54% qam16_r23=38% moves=9 (52s, ok)
    // Started in startFileTransferNow; a rung segment closes on every applyDataMode
    // mod/rate change while active; finished (logged) by the setFileSentCallback wrapper.
    struct LadderRungStat { Modulation mod; CodeRate rate; double seconds; };
    bool ladder_telemetry_active_ = false;
    int ladder_moves_ = 0;
    std::chrono::steady_clock::time_point ladder_transfer_start_{};
    std::chrono::steady_clock::time_point ladder_rung_start_{};
    Modulation ladder_cur_mod_ = Modulation::QPSK;
    CodeRate ladder_cur_rate_ = CodeRate::R1_4;
    std::vector<LadderRungStat> ladder_rung_stats_;
    void ladderTelemetryStart();
    void ladderTelemetryNoteRung(Modulation mod, CodeRate rate, bool count_move);
    void ladderTelemetryFinish(bool success);
    // §SR-ARQ correctness: the receiver's file assembler SILENTLY DROPS FILE_DATA
    // that arrives before the FILE_START metadata establishes RECEIVING. In a
    // partial burst the metadata frame can fail while data frames in the SAME burst
    // decode — acking those (per the decoder's frame_mask) tells the sender they
    // landed when they were dropped → a permanent gap (an offset-0 loss stalls
    // the transfer). So the RX must NOT ack a burst delivered before RECEIVING;
    // it NACKs the whole burst until metadata establishes the stream. This latch
    // distinguishes "not receiving yet" (NACK) from "already finalized" (a late dup
    // after our final ACK was lost → ack so the sender completes, not retries to death).
    bool burst_rx_ever_receiving_ = false;
    // RX group assembly for the burst transport: frames of the in-flight group
    // accumulate here (keyed by the descriptor group_seq) until the group is
    // complete, then are handed to burst_transport_.onGroupReceived().
    uint16_t burst_rx_group_seq_ = 0;
    bool burst_rx_group_open_ = false;
    std::vector<Bytes> burst_rx_group_frames_;
    // Size of the last group this end framed with proven geometry (0 = none yet): the
    // anchored-burst backstop's estimate of a group whose descriptor was lost.
    size_t last_rx_group_frames_ = 0;
    size_t tone_ack_burst_frames_ = 0;  // the burst the next tone ACK answers (its length cap)
    bool tone_ack_group_sized_ = false;     // a group size arrived since the previous ACK
    size_t tone_ack_frames_since_ack_ = 0;  // DATA frames delivered since the previous ACK
    // The fading the OFDM spell measured, pooled at the last down-crossing (NAN: none), and the
    // fade-independent clusters it rests on: the class a fallback spell's follow pick reads, since
    // MC-DPSK frames measure no fading (BUG-FOLLOW-SPELL-CLASS-ONE-FRAME).
    float follow_spell_fading_ = NAN;
    int follow_spell_fading_clusters_ = 0;

    // Live "incoming burst" status for the GUI (see BurstActivity above).
    BurstActivity burst_activity_;

    // ARQ ACK callbacks can acknowledge several slots from one cumulative ACK.
    // Defer window refill until ARQ finishes freeing all slots so OFDM stays
    // burst-oriented instead of collapsing into one-frame steady-state TX.
    bool arq_callback_defer_refill_ = false;
    bool deferred_file_refill_ = false;
    bool deferred_fragment_refill_ = false;
    // Set from the ARQ terminal-failure callback and consumed only after the ARQ
    // call stack unwinds. Directly clearing the window from that callback would race
    // retransmitFrame()'s own slot accounting. The deferred abort converts a fatal
    // per-frame failure into one atomic logical-transfer failure and prevents any
    // suspended tail holes from becoming immortal.
    bool deferred_arq_failure_abort_ = false;
    bool deferred_arq_failure_seq_valid_ = false;
    uint16_t deferred_arq_failure_seq_ = 0;

    // In-QSO HF ARQ DATA turn ownership. Exactly one peer is ISS (allowed to
    // originate DATA) at a time; the other queues operator payloads and requests
    // a deterministic changeover via ACK flag or TURN_REQUEST control.
    // Time since this station yielded its DATA turn with the peer silent (the wait above).
    uint32_t yielded_turn_wait_ms_ = 0;
    // Retry jitter (BUG-SIMULTANEOUS-CALL-LOCKSTEP): xorshift state, seeded on first use.
    uint64_t retry_jitter_rng_state_ = 0;
    uint32_t retryJitterMs(uint32_t span_ms);
    // Audio time since anything was heard from the peer (a frame, a burst group, a tone ACK, an
    // accepted DATA sync): the receiver's link supervision (BUG-IRS-NEVER-NOTICES-LOST-PEER).
    uint32_t ms_since_peer_heard_ = 0;

    void notePeerHeard() { ms_since_peer_heard_ = 0; }
    // Audio time since the peer's last DATA payload. A receiver still RECEIVING a file asks for the
    // turn with a standalone TURN_REQUEST only past peerStoppedFeedingMs(): a live sender resends
    // within its retransmission timeout (BUG-FILE-LOST-CANCEL-RECEIVER-STUCK).
    uint32_t ms_since_peer_data_ = 0;
    uint32_t peerStoppedFeedingMs() const;
    uint32_t peerSilentLinkLostMs() const;
    uint64_t data_turn_payload_bytes_sent_ = 0;
    uint32_t data_turn_contended_ms_ = 0;
    uint32_t data_turn_tx_guard_ms_ = 0;
    uint32_t turn_request_retransmit_ms_ = 0;
    // This session's TURN_REQUEST outcomes by waveform (planControlTx R7,
    // turnRequestRobustIsFaster): an attempt counts as answered when a TURNOVER arrives on its
    // waveform, as lost when its retry comes due first.
    struct TurnRequestRecord {
        float ofdm_answered = 0.0f;
        float ofdm_lost = 0.0f;
        uint32_t ofdm_round_trip_ms = 0;
        uint32_t robust_round_trip_ms = 0;
        bool ofdm_outstanding = false;
        bool robust_outstanding = false;
        uint64_t ofdm_sent_at_ms = 0;
        uint64_t robust_sent_at_ms = 0;
        // Forget old outcomes at each first request (the channel moves): a run of losses fades and
        // the prior brings the session back to try OFDM within a few turn changes.
        void decay() {
            constexpr float kKeep = 0.7f;
            ofdm_answered *= kKeep;
            ofdm_lost *= kKeep;
        }
    };
    TurnRequestRecord turn_request_record_;
    void noteTurnRequestSent(bool robust);
    void noteTurnRequestRetryDue();
    void noteTurnoverForRequest(bool arrived_mcdpsk);
    uint32_t turn_request_holdoff_ms_ = 0;
    uint32_t file_cancel_rx_drain_ms_ = 0;
    uint32_t file_cancel_reassert_ms_ = 0;
    uint32_t file_cancel_reassert_cooldown_ms_ = 0;
    bool file_cancel_confirm_pending_ = false;
    uint8_t file_cancel_id_ = 0;  // the transfer our FILE_CANCEL (cancel, reassert, confirm) names
    static constexpr uint32_t DATA_TURN_ACK_GUARD_FLOOR_MS = 250;
    static constexpr uint32_t DATA_TURN_CONNECT_GUARD_FLOOR_MS = 500;
    static constexpr uint32_t DATA_TURN_CONTROL_GUARD_FLOOR_MS = 500;
    static constexpr uint32_t TURN_REQUEST_HOLDOFF_FLOOR_MS = 2000;
    static constexpr uint32_t TURN_REQUEST_RETRANSMIT_FLOOR_MS = 2500;
    static constexpr uint32_t FILE_CANCEL_TX_GUARD_FLOOR_MS = 1500;
    static constexpr uint32_t FILE_CANCEL_CONFIRM_DATA_GUARD_FLOOR_MS = 1500;
    static constexpr uint32_t FILE_CANCEL_RX_DRAIN_MS = 5000;
    static constexpr uint32_t FILE_CANCEL_REASSERT_WINDOW_MS = 30000;
    static constexpr uint32_t FILE_CANCEL_REASSERT_COOLDOWN_MS = 1500;
    static constexpr uint64_t DATA_TURN_FAIR_BURST_BYTES = 4096;
    static constexpr uint64_t DATA_TURN_FAIR_MIN_BYTES_FOR_TIME_YIELD = 1024;
    static constexpr uint32_t DATA_TURN_FAIR_BURST_MS = 24000;
    uint32_t currentDataFrameAirtimeMs() const;
    uint32_t currentControlFrameAirtimeMs() const;
    uint32_t currentBurstAnchorAirtimeMs() const;
    uint32_t dataTurnAckGuardMs() const;
    uint32_t dataTurnConnectGuardMs() const;
    uint32_t dataTurnControlGuardMs() const;
    uint32_t turnRequestHoldoffAfterDataMs() const;
    uint32_t turnRequestRetransmitMs() const;
    uint32_t lightTurnRequestRetransmitMs() const;
    // The outstanding TURN_REQUEST went out on the light preamble: its retry is priced on the
    // light exchange (lightTurnRequestRetransmitMs), and so is the retry's peer-silence test (R3).
    bool turn_request_light_ = false;
    uint32_t turnRequestAckEmbeddedRetransmitMs() const;
    uint32_t robustControlRoundTripMs(Modulation mod) const;
    uint32_t fileCancelTxGuardMs() const;
    uint32_t fileCancelConfirmDataGuardMs() const;
    uint32_t modeChangeRetryMs() const;
    // This station's close key-down (DISCONNECT / close ACK), and the peer's: a full control frame,
    // and as much again for the IDENT keyed ahead by a station whose callsign base call48 cannot hold
    // (INV-CALLSIGN-CODEC-001; renderStationIdent is one full control transmit).
    uint32_t disconnectControlKeydownMs() const;
    uint32_t peerDisconnectControlKeydownMs() const;
    uint32_t controlKeydownBaseMs() const;
    // The close frame's IDENT lead (a 10-11 character callsign base), rendered ahead of it.
    void renderTeardownIdentLeadIfNeeded(const Bytes& frame_data);
    uint32_t disconnectRetryIntervalMs() const;
    uint32_t disconnectResponderGraceMs() const;
    uint32_t disconnectAckRetransmitMs() const;
    int disconnectUsefulRetryCount() const;
    uint32_t disconnectHardTimeoutMs() const;
    int disconnectAckMaxProactiveRepeats() const;
    uint32_t connectControlFrameAirtimeMs() const;
    // The same frame with `codewords` control codewords (the FAST first CONNECT and its mirrored
    // reply are one codeword).
    uint32_t connectControlFrameAirtimeMs(int codewords) const;
    uint32_t connectRetryIntervalMs() const;
    uint32_t responderHandshakeFailSafeMs() const;

    void handleArqTimeoutBatch(const std::vector<Bytes>& frame_data_list);
    void flushStagedArqTimeoutBatch();
    void transmitFrameBatch(const std::vector<Bytes>& frame_data_list,
                            bool account_rto_round = true);
    // A group containing ACK-revealed holes carries the same full-anchor evidence as
    // an RTO repair.
    void flushBurstBuffer();
    void noteDataRoundArmed();
    bool toneAckAnswersLastRound() const;
    void processArqFrame(const Bytes& frame_data);
    void runDeferredArqRefill();
    bool drainDeferredArqFailureAbort();
    void configureArqForCurrentDataMode();
    void configureSoftCombineHARQBounds();
    bool usesBoundedVariableMCDPSKFrames() const;
    LatentRateCandidateGeometry latentRateCandidateGeometryFor(
        Modulation mod, CodeRate rate, bool force_full_group_start) const;
    void appendSilentSingletonDescriptorPad(std::vector<Bytes>& frames) const;
    size_t currentDataPayloadCapacity() const;
    // Apply a new data mode. cw_count: 0 = compute via recommendCWCount(rate),
    // 1..8 = explicit (used when MODE_CHANGE wire byte specifies a value).
    void applyDataMode(Modulation mod, CodeRate rate, int cw_count = 0,
                       LadderRungId rung_id = LadderRungId::UNKNOWN);
    void commitPendingModeChange(const char* outcome);
    void notifyDataModeChanged(float snr_db, float peer_fading_index, bool snr_is_wire);
    LadderRungId currentLadderRungId() const;
    // DESC-SWITCH sender side (§5.1): scope gate + commit for a CLEAN-BOUNDARY
    // wideband-OFDM ladder move. tryDescriptorModeSwitch returns true iff it committed
    // (the caller then SKIPS requestModeChange); false = fall back to the
    // MODE_CHANGE exchange (out of scope — see the .cpp block comment).
    bool tryDescriptorModeSwitch(Modulation mod, CodeRate rate, float measured_snr,
                                 uint8_t reason);
    // The codeword count a sender's descriptor switch gives (mod, rate) on the channel as this end
    // measures it (recommendCWCountForChannel): the sender's own rule, and - both ends seeing one
    // channel - the receiver's best guess of the sender's choice.
    int channelFrameCodewordsFor(Modulation mod, CodeRate rate) const;
    // INV-DESC-RUNG-PRIOR-001: the rung the tone ACK being keyed commands, to the modem.
    void publishRxRungPrior(uint8_t ack_command_word);
    void commitLocalModeSwitch(Modulation mod, CodeRate rate, int cw_count,
                               float measured_snr, uint8_t reason);
    // MC-DPSK rate change. Sender: switch this end's data constellation for the next burst
    // (constellation only: code rate, codewords and ARQ geometry stay); returns true on a change.
    bool applyMcDpskTxModulation(Modulation mod, const char* reason);
    // Sender: before an ARQ tick that will resend on timeout, step one rung down.
    void maybeFallBackMcDpskRungOnTimeout(uint32_t elapsed_ms);
    // Receiver: fold the evidence since the last ACK into the controller; returns the 5-bit word.
    uint8_t mcDpskRungCommandForAck(uint32_t sack_bitmap);
    // Sender: obey a receiver command carried by a tone ACK.
    void maybeObeyMcDpskRungCommand(uint8_t command_word, uint8_t group_seq);

    // Callbacks
    TransmitCallback on_transmit_;
    TransmitInfoCallback on_transmit_info_;
    TransmitToneBurstAckCallback on_transmit_tone_burst_ack_;
    bool tone_ack_group_complete_context_ = false;
    // Software-ALC provenance exists only while onBurstGroupReceived is processing
    // the current decoder callback. `has_decoded_data` is derived from that
    // callback's CRC-valid, locally-addressed frame vector -- never from the ARQ's
    // cumulative SACK bitmap. Both are cleared before any timer/classic/backstop
    // ACK can be emitted, so an old LOW/CLIPPED verdict cannot steer a new ACK.
    bool tone_ack_alc_group_context_ = false;
    bool tone_ack_group_has_decoded_data_context_ = false;
    std::function<bool()> tx_active_provider_;  // BUG-MC-RETRY-SPURIOUS: see setter
    std::function<bool()> channel_busy_query_;  // universal channel-busy gate
    std::function<bool(uint32_t)> rx_activity_query_;  // handshake carrier sense (decoder evidence)
    bool handshakeChannelBusy() const;
    DriveAdvisoryCallback on_drive_advisory_;  // software-ALC sender-side hook
    ArmToneBurstAckMonitorCallback on_arm_tone_burst_ack_monitor_;
    std::atomic<size_t> tone_ack_armed_span_{SIZE_MAX};
    // MC-DPSK ACK-revealed repair (BUG-MCDPSK-TAIL-LOST-NO-ACK, sender side). Each physical DATA
    // round records the seqs it carried for the first time ([from, to), taken at its monitor
    // arm from the ARQ's next-seq watermark). A tone ACK that acknowledges one of them answers
    // THAT round (the receiver heard it, and keys only after its latest air end, replacing any
    // ACK it held), so the round's frames it leaves unacknowledged are lost: the next turn
    // resends them ahead of new data instead of waiting for their RTO. No other ACK repairs.
    uint16_t mc_round_new_from_ = 0;
    uint16_t mc_round_new_to_ = 0;
    uint16_t mc_round_watermark_ = 0;
    bool mc_round_watermark_valid_ = false;
    bool mc_dpsk_repair_on_refill_ = false;
    ConnectedCallback on_connected_;
    DisconnectedCallback on_disconnected_;
    DisconnectTeardownCallback on_disconnect_teardown_;
    MessageReceivedCallback on_message_received_;
    MessageTxStatusCallback on_message_tx_status_;
    IncomingCallCallback on_incoming_call_;
    PeerClosedCallback on_peer_closed_;
    LocalCloseCallback on_local_close_;
    StationIdCallback on_station_id_;
    StationIdLeadCallback on_station_id_lead_;
    TransmitConnectAckToneCallback on_transmit_connect_ack_tone_;
    ExpectConnectAckToneCallback on_expect_connect_ack_tone_;
    bool connect_ack_tone_expected_ = false;    // initiator: listening in the call's CRC domain
    bool peer_hears_connect_ack_tone_ = false;  // responder: the CONNECT carried CONNECT_TONE_ACK_OK
    bool connect_ack_sent_as_tone_ = false;     // responder: the cached CONNECT_ACK went as a tone
    ultra::waveform::tone_burst_ack::ToneBurstAckPayload connect_ack_tone_payload_{};
    uint16_t connect_ack_tone_domain_ = 0;
    bool connect_ack_tone_narrowband_ = false;
    // The band the initiator calls on (its CONNECT's chirp): a 500 Hz call or a forced 500 Hz mode.
    bool callNarrowband() const {
        return narrowband_override_ == WaveformMode::OFDM_NARROW ||
               config_.preferred_mode == WaveformMode::OFDM_NARROW;
    }
    // Initiator: a CONNECT went out; listen for the tone CONNECT_ACK until the next retry.
    void expectConnectAckTone();
    void endConnectAckToneWait();
    // Initiator: a tone CONNECT_ACK in the call's domain, handled as the frame it replaces.
    void handleConnectAckTone(const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload,
                              uint32_t symbol_ms);
    // Responder: send (or replay) the cached tone CONNECT_ACK; false when it did not go.
    bool keyConnectAckTone();
    uint32_t station_id_interval_ms_ = kStationIdIntervalMs;
    uint32_t last_station_id_ms_ = 0;       // connected_time_ms_ of this station's last ID
    uint32_t prev_station_id_ms_ = 0;       // the one before (restored when an ID went unsent)
    uint32_t station_ids_sent_ = 0;
    // A station that did not name itself at the connect (its CONNECT_ACK went as a tone) has its
    // first ID due at once, sent where the interval's would be (never forced before the hard limit),
    // so a listener names it within the first exchanges rather than after 8 minutes.
    bool station_id_first_early_ = false;
    std::atomic<uint32_t> tone_ack_station_id_lead_ms_{0};
    std::atomic<bool> station_id_lead_unsent_{false};
    // The ID is due: limit_ms (the interval or the hard limit) since this station's last.
    bool stationIdDue(uint32_t limit_ms);
    uint32_t stationIdHardLimitMs() const {
        return station_id_interval_ms_ +
               static_cast<uint32_t>(static_cast<uint64_t>(station_id_interval_ms_) *
                                     (kStationIdHardLimitMs - kStationIdIntervalMs) /
                                     kStationIdIntervalMs);
    }
    // Hand the frontend this station's IDENT; returns its airtime (0: no frontend / not rendered).
    uint32_t renderStationIdLead();
    void commitStationIdLead(uint32_t lead_ms, const char* where);
    void withdrawStationIdLead();
    // A control frame identified its sender (v2::stationIdOf): logged and reported, nothing else.
    void noteStationId(const v2::ControlFrame& frame);
    std::atomic<uint32_t> tone_ack_max_symbol_ms_{UINT32_MAX};
    std::atomic<uint32_t> tone_ack_peer_rto_ms_{0};
    // Publishes the ACK's symbol cap; with an IDENT of lead_ms ahead of the ACK, takes it into the
    // cap and returns whether it fits (it costs no staircase rung, or `forced`). Without a lead,
    // returns true.
    bool publishToneAckAirtimeCap(uint32_t lead_ms = 0, bool forced = false);
    DataReceivedCallback on_data_received_;
    FileSentCallback on_file_sent_;
    ModeNegotiatedCallback on_mode_negotiated_;
    // True only while startPayloadNow submits a payload that fits one frame: that egress is the
    // whole physical turn and carries PHYSICAL_BURST_END (BUG-SINGLE-FRAME-MESSAGE-UNMARKED).
    bool single_frame_payload_submit_ = false;
    WaveformCrossingCallback on_waveform_crossing_;
    std::function<void(Modulation)> on_robust_control_once_;
    std::function<void()> on_light_control_once_;
    uint32_t own_tx_release_ms_ = 0;
    uint32_t peer_tx_release_ms_ = 0;
    std::function<void(uint32_t)> on_peer_tx_release_;
    void notePeerTxRelease(const v2::ConnectFrame& frame);
    Modulation robustControlModulation() const;
    // Waveform agreement (waveform_agreement.hpp, state machine slice 3).
    CloseState close_;  // both sides of a session close (close_state.hpp, slice 5)
    DataTurn turn_;  // half-duplex data turn (data_turn.hpp, slice 4)
    CrossingProbation probation_;
    RxCrossingCommand rx_command_;
    DataModeChangedCallback on_data_mode_changed_;
    SessionAddressesCallback on_session_addresses_;
    SessionCallsignsCallback on_session_callsigns_;
    // The peer's callsign as the handshake frame that led to CONNECTED named it, and that frame's
    // source address (answerConnect / handleConnectAck); handed to on_session_callsigns_.
    std::string handshake_peer_call_;
    uint32_t handshake_peer_hash_ = 0;
    ConnectWaveformChangedCallback on_connect_waveform_changed_;
    PhyMaskV1NegotiatedCallback on_phy_mask_v1_negotiated_;
    RxRungPriorCallback on_rx_rung_prior_;
    HandshakeConfirmedCallback on_handshake_confirmed_;
    FullOFDMAnchorExpectedCallback on_full_ofdm_anchor_expected_;
    DataTurnAcquiredCallback on_data_turn_acquired_;
    OutboundCallStartCallback on_outbound_call_start_;
    StateChangedCallback on_state_changed_;

    // Handshake state - responder waits for first frame before confirming
    bool is_initiator_ = false;           // True if we initiated the connection
    bool handshake_confirmed_ = false;    // True after handshake is fully confirmed
    uint32_t responder_handshake_wait_ms_ = 0;  // Fail-safe timer for responder handshake
    static constexpr uint32_t RESPONDER_HANDSHAKE_FAILSAFE_MS = 2200;

    // Collision-safe CONNECT_ACK recovery (responder side).  Never retransmit
    // this cache on a timer: the full 8.3 s ACK overlaps the
    // initiator's own CONNECT retry and deadlocks both half-duplex stations.
    // A fully decoded duplicate CONNECT is the sole replay trigger, once per peer transmission
    // (connect_ack_replayed_at_ms_, on connected_time_ms_; BUG-HALF-OPEN-FALLBACK-STALE-MFSK).
    Bytes connect_ack_frame_;
    bool connect_ack_replayed_ = false;
    uint64_t connect_ack_replayed_at_ms_ = 0;

    // Internal handlers for v2 frames
    void handleConnect(const v2::ConnectFrame& frame, const std::string& src_call);
    // handleConnect's steps (connection_handlers.cpp). An answered CONNECT's working set: the
    // handshake's reading and the forces (readConnectEntryInputs), then the entry pick the later
    // steps build from them.
    struct ConnectEntryPick {
        float snr_db = 0.0f;
        float entry_fading = 0.0f;
        SNRSource snr_source = SNRSource::NONE;
        float selection_snr_db = 0.0f;
        float ofdm_selection_snr_db = 0.0f;
        float rate_fading = 0.0f;
        Modulation forced_mod = Modulation::AUTO;  // the CONNECT's force
        CodeRate forced_rate = CodeRate::AUTO;
        Modulation environment_forced_mod = Modulation::AUTO;  // this station's environment force
        CodeRate environment_forced_rate = CodeRate::AUTO;
        bool environment_forced_rung = false;
        connection_policy::LadderRung selected_rung;
        bool ladder_selected = false;
        // The entry pick (pickConnectEntryRung; commitConnectEntryMode settles the rung id).
        Modulation rec_mod = Modulation::AUTO;
        CodeRate rec_rate = CodeRate::AUTO;
        LadderRungId rung_id = LadderRungId::UNKNOWN;
        bool forced_rung = false;
    };
    bool admitInboundConnect(const v2::ConnectFrame& frame, const std::string& src_call);
    // The one answer to an admitted CONNECT, for auto-accept and the operator's accept alike: the
    // session's MODE_CHANGE dedup reset, the peer's capabilities and preference, PHY_MASK_V1, then
    // answerConnect.
    void answerInboundConnect(const v2::ConnectFrame& frame, const std::string& src_call);
    void answerConnect(const v2::ConnectFrame& frame, const std::string& src_call,
                       uint8_t remote_caps, WaveformMode remote_pref);
    // Manual accept (connection_session.cpp): an admitted CONNECT with auto_accept off is parked
    // (parkInboundConnect); the operator's decision (decideParkedCall) is answered at once while
    // the caller listens (answerParkedCallNow), else on its next CONNECT. tickParkedCall ages it and
    // drops a call whose caller fell silent; releaseParkedCall clears it and tells the front end
    // (an empty name).
    void parkInboundConnect(const v2::ConnectFrame& frame, const std::string& src_call);
    bool decideParkedCall(ParkedCall::Decision decision);
    void answerParkedCallNow(ParkedCall::Decision decision);
    void tickParkedCall(uint32_t elapsed_ms);
    void releaseParkedCall(const char* why);
    static std::string callDisplayName(const std::string& src_call, uint32_t src_hash);
    ConnectEntryPick readConnectEntryInputs(const v2::ConnectFrame& frame, uint8_t remote_caps,
                                            WaveformMode remote_pref);
    void negotiateConnectWaveform(const ConnectEntryPick& p, uint8_t remote_caps,
                                  WaveformMode remote_pref);
    void pickConnectEntryRung(ConnectEntryPick& p);
    void commitConnectEntryMode(const v2::ConnectFrame& frame, ConnectEntryPick& p);
    void sendConnectAck(const v2::ConnectFrame& frame, const std::string& src_call,
                        const ConnectEntryPick& p);
    void handleConnectAck(const v2::ConnectFrame& frame, const std::string& src_call);
    void handleConnectNak(const v2::ConnectFrame& frame, const std::string& src_call);
    void handleDisconnect(const v2::ControlFrame& frame, const std::string& src_call);
    // Service the responder ACK/grace window in both CONNECTED and crossed-close
    // DISCONNECTING states. Returns true when the grace completes the session.
    bool tickDisconnectResponderGrace(uint32_t elapsed_ms);
    // tick()'s per-state steps (connection.cpp). tickConnected runs the CONNECTED stages in
    // order; a stage returning true ended the session, and the tick stops there.
    void tickConnecting(uint32_t elapsed_ms);
    void tickConnected(uint32_t elapsed_ms);
    void tickConnectedHoldTimers(uint32_t elapsed_ms);
    bool tickPeerSilence(uint32_t elapsed_ms);
    void tickYieldedTurnWait(uint32_t elapsed_ms);
    void tickInteractiveFirstTurnYield(uint32_t elapsed_ms);
    void sendDueFileCancelConfirm();
    void tickTurnRequest(uint32_t elapsed_ms);
    bool tickResponderHandshakeTimers(uint32_t elapsed_ms);
    void tickModeChangeRetry(uint32_t elapsed_ms);
    void tickArqRound(uint32_t elapsed_ms);
    void tickDisconnecting(uint32_t elapsed_ms);
    void setDisconnectTeardownActive(bool active);
    static bool isDisconnectTeardownWireFrame(const Bytes& frame_data);
    bool isAllowedDisconnectTeardownRx(const Bytes& frame_data) const;
    void handleModeChange(const v2::ControlFrame& frame, const std::string& src_call);
    bool sendPayload(const Bytes& data, bool binary_payload);
    bool startPayloadNow(const Bytes& data, bool binary_payload, uint64_t message_token = 0);
    uint64_t createOutboundMessageRecord(const Bytes& data, bool binary = false);
    // Wire bytes for a tracked message object: the identity prefix plus the text.
    // Rebuilt on demand rather than stored, so a re-grid cannot serialize a payload
    // that has drifted from the record the operator sees. Empty if token is unknown.
    Bytes outboundMessageWireBytes(uint64_t token) const;
    // The next attempt's payload for a re-gridded object: an OBJECT_RESUME from the confirmed
    // prefix when there is one and it fits `capacity`, else the whole object. Records the attempt.
    Bytes outboundMessageAttemptWireBytes(uint64_t token, size_t capacity);
    uint64_t outboundMessageEnqueueOrder(uint64_t token) const;
    uint8_t allocateMessageObjectId();
    bool messageObjectAlreadyDelivered(uint8_t object_id) const;
    void noteMessageObjectDelivered(uint8_t object_id);
    void setOutboundMessageExpectedFragments(uint64_t token, size_t fragments);
    void dropOutboundMessageRecord(uint64_t token);
    void failOutboundMessageRecord(uint64_t token);
    std::vector<OutboundMessageTxRecord> detachOutboundMessageRecords();
    void emitFailedMessageRecords(
        const std::vector<OutboundMessageTxRecord>& records);
    void clearOutboundMessageTracking();
    uint64_t allocateQueuedOperationOrder();
    bool sendArqPayloadFrame(const Bytes& chunk, v2::FrameType frame_type, uint8_t flags,
                             bool fixed_frame, uint64_t message_token);
    void handleArqFrameSubmitted(uint16_t seq);
    void handleArqTxBaseAdvanced(uint16_t base_seq);
    void handleArqFrameFailed(uint16_t seq);
    void emitMessageTxStatus(const OutboundMessageTxRecord& record,
                             MessageTxStatus status);
    void drainMessageTxStatusEvents();
    bool shouldQueuePayloadForLinkTurn() const;
    bool hasGeometryBoundDataOperation() const;
    bool hasLocalOutboundDataTurn() const;
    bool hasLocalInFlightDataTurn() const;
    bool hasLocalDataWaitingForTurn() const;
    bool dataTurnFairBudgetMet() const;
    bool shouldPauseLocalDataForPeerRequest() const;
    bool shouldRequestDataTurnOnAck() const;
    bool noteTurnRequestOnAckIfNeeded();
    void resetDataTurnFairness();
    void noteDataTurnPayloadStarted(size_t payload_bytes);
    void sendTurnRequestIfNeeded(bool retry = false);
    bool peerDecodesRobustControl() const;
    float evmPredictedGoodput(const LatentRateController::RungGeometryTable& geometry,
                              uint8_t rung) const;
    // The frame being processed was demodulated as MC-DPSK (set by the frontend before delivery).
    bool last_rx_frame_mcdpsk_ = false;
    Modulation last_rx_frame_mcdpsk_mod_ = Modulation::AUTO;  // its MC-DPSK rung
    // The call's first CONNECT is held by carrier sense (bounded like a retry, INV-CONNECT-LBT-001):
    // it goes out from the CONNECTING tick once the channel clears.
    bool first_connect_pending_ = false;
    uint32_t connect_defer_ms_ = 0;  // CONNECT retry held by carrier sense (bounded)
    // A cancelled call (INV-CALL-CANCEL-001): a CONNECT of it reached the transmitter, so the target
    // may hold a session from it. disconnect() in CONNECTING then leaves one DISCONNECT to the target,
    // keyed from the DISCONNECTED tick once the target's answer to that CONNECT is over, under the
    // CONNECT's listen-before-talk; ABORT, a new call or a new session drops it.
    bool call_connect_keyed_ = false;
    uint32_t call_connect_armed_ms_ = 0;  // the retry timer the last CONNECT armed
    Bytes call_cancel_frame_;
    uint32_t call_cancel_wait_ms_ = 0;    // until the answer window of the last CONNECT ends
    uint32_t call_cancel_hold_ms_ = 0;    // then held by carrier sense (bounded)
    void tickCallCancel(uint32_t elapsed_ms);
    bool peer_turn_request_mcdpsk_ = false;
    Modulation peer_turn_request_mod_ = Modulation::AUTO;  // the pending TURN_REQUEST arrived on MC-DPSK
    void answerOnArrivalWaveform(ControlKind kind, bool arrived_mcdpsk, const char* what,
                                 Modulation arrived_mod = Modulation::AUTO);
    LinkFacts linkFacts() const;
    bool maybeYieldDataTurn();
    void armDataTurnTxGuard(uint32_t guard_ms);
    void transmitFileCancelControl(const char* reason);
    void armFileCancelReassertion();
    void clearFileCancelReassertion();
    void maybeReassertFileCancelForStaleData();
    bool startFileTransferNow(const std::string& filepath);
    bool tryStartQueuedFileIfReady();
    // A queued file was accepted (sendFile returned true), so it is owed a terminal result: every
    // path that drops it reports it failed, after the in-flight file's own result (hosts match
    // completions in order; BUG-QUEUED-FILE-DROPPED-SILENTLY).
    void failQueuedFile(const char* reason);
    void sendNextQueuedPayloadIfReady();
    void clearFileTransferArqState();
    void handleDataPayload(const Bytes& payload, bool more_data,
                           v2::FrameType frame_type, uint8_t flags);
    void handleTurnover(const v2::ControlFrame& frame, const std::string& src_call);
    void handleTurnRequest(const v2::ControlFrame& frame, const std::string& src_call);
    void handleFileCancel(const v2::ControlFrame& frame, const std::string& src_call);

    void transmitFrame(const Bytes& frame_data);
    void enterConnected(bool automatic_rate_allowed = true);
    void enterDisconnected(const std::string& reason);
    void sendCallConnect(bool retry);  // the call's CONNECT (first, or a retry)
    void cancelOutboundConnect();
    // A CONNECT from the station our call is out to (a call collision), by callsign or hash.
    bool isFromStationWeCall(const v2::ConnectFrame& frame, const std::string& src_call) const;
    // A CONNECT from our session's peer, by callsign or hash.
    bool isFromSessionPeer(const v2::ConnectFrame& frame, const std::string& src_call) const;
    static uint32_t staleConnectCopyWindowMs();
    // forced_mod: a forced data modulation (the CONNECT's, else this station's environment) names the
    // waveform family where no waveform preference stands.
    WaveformMode negotiateMode(uint8_t remote_caps, WaveformMode remote_pref,
                               Modulation forced_mod = Modulation::AUTO);
    void sendNextFileChunk();
    size_t sendNextFragment();
};

} // namespace protocol
} // namespace ultra
