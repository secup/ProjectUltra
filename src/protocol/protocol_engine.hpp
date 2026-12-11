#pragma once

#include "connection.hpp"
#include "engine_trace.hpp"
#include "frame_v2.hpp"
#include <bitset>
#include <functional>
#include <memory>
#include <mutex>
#include <atomic>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#ifdef ERROR
#undef ERROR
#endif
#endif

namespace ultra {
namespace protocol {

#ifdef _WIN32
class ProtocolEngineMutex {
public:
    ProtocolEngineMutex() noexcept = default;
    ProtocolEngineMutex(const ProtocolEngineMutex&) = delete;
    ProtocolEngineMutex& operator=(const ProtocolEngineMutex&) = delete;

    void lock() noexcept { AcquireSRWLockExclusive(&lock_); }
    void unlock() noexcept { ReleaseSRWLockExclusive(&lock_); }

private:
    SRWLOCK lock_ = SRWLOCK_INIT;
};
#else
using ProtocolEngineMutex = std::mutex;
#endif

/**
 * Protocol Engine
 *
 * High-level interface that integrates the protocol stack:
 * - Frame serialization/deserialization (v2 format)
 * - Connection management
 * - ARQ for reliable delivery
 *
 * Connects to ModemEngine for actual TX/RX of audio.
 */
class ProtocolEngine {
public:
    using TxDataCallback =
        std::function<void(const Bytes& data, bool expect_full_ofdm_anchor_after_tx)>;
    using MessageReceivedCallback = std::function<void(const std::string& from, const std::string& text)>;
    using MessageTxStatus = Connection::MessageTxStatus;
    using MessageTxStatusEvent = Connection::MessageTxStatusEvent;
    using MessageTxStatusCallback = Connection::MessageTxStatusCallback;
    using ConnectionChangedCallback = std::function<void(ConnectionState state, const std::string& remote)>;
    using DisconnectTeardownCallback = Connection::DisconnectTeardownCallback;
    // Connection::IncomingCallCallback: a call parked for the operator (auto-accept off); an EMPTY
    // name means the parked call was withdrawn (expired, answered, rejected, superseded).
    using IncomingCallCallback = std::function<void(const std::string& from)>;
    using PeerClosedCallback = Connection::PeerClosedCallback;
    using LocalCloseCallback = Connection::LocalCloseCallback;
    using DataReceivedCallback = Connection::DataReceivedCallback;

    using FileProgressCallback = Connection::FileProgressCallback;
    using FileReceivedCallback = Connection::FileReceivedCallback;
    using FileSentCallback = Connection::FileSentCallback;

    using ModeNegotiatedCallback = Connection::ModeNegotiatedCallback;
    using ConnectWaveformChangedCallback = Connection::ConnectWaveformChangedCallback;

    explicit ProtocolEngine(const ConnectionConfig& config = ConnectionConfig{});

    // --- Engine trace (N2, engine_trace.hpp) ---
    // From now on every input, every answer a front-end provider or the steady clock gives, and
    // every output is recorded through `tap`. Attach before any other call: a replay starts a fresh
    // engine from the trace's own records (the environment, the ConnectionConfig, which callbacks
    // are installed). False when a trace is already attached.
    bool attachTrace(std::shared_ptr<trace::EngineTap> tap);
    // Replay seam: the clock Connection reads (Connection::setSteadyClock).
    void setSteadyClock(Connection::SteadyClockFn clock);
    // A replay's answers for the two inputs other threads write lock-free (setTxPaprOffsetDb,
    // noteStationIdLeadUnsent): each read of them returns these instead. Empty: the live values.
    void setLockFreeInputSources(std::function<float()> papr_offset_db,
                                 std::function<bool()> id_lead_unsent);

    // --- Configuration ---

    void setLocalCallsign(const std::string& call);
    std::string getLocalCallsign() const;

    void setAutoAccept(bool auto_accept);
    void setAnswerCalls(bool answer);
    bool getAutoAccept() const;

    // --- Callbacks ---

    void setTxDataCallback(TxDataCallback cb);
    void setMessageReceivedCallback(MessageReceivedCallback cb);
    void setMessageTxStatusCallback(MessageTxStatusCallback cb);
    void setConnectionChangedCallback(ConnectionChangedCallback cb);
    // The station layer's view of the same transitions (gui/modem/station_core.hpp: the modem's
    // connected state, receive modes, session-end reset), fired just before the front end's
    // callback above from every place that fires it. Two slots because the front end's own (the
    // TNC bridge, the GUI) is set independently of the station's.
    void setStationConnectionChangedCallback(ConnectionChangedCallback cb);
    // Fine-grained close phase, including responder grace where ConnectionState
    // intentionally remains CONNECTED. Frontends use this to restrict the PHY
    // and their own egress queues to DISCONNECT / sentinel-ACK traffic only.
    void setDisconnectTeardownCallback(DisconnectTeardownCallback cb);
    void setIncomingCallCallback(IncomingCallCallback cb);
    // Fired (under the engine lock) when the peer's DISCONNECT starts this station's re-ACK grace.
    void setPeerClosedCallback(PeerClosedCallback cb);
    // Fired (under the engine lock) when this station's host closes the session, before the teardown
    // edge and the DISCONNECT (Connection::LocalCloseCallback).
    void setLocalCloseCallback(LocalCloseCallback cb);
    // Station identification (INV-STATION-ID-001): a callsign the peer sent (IDENT, DISCONNECT, close
    // ACK; fired under the engine lock), and this station's IDENT to key at the head of its next
    // transmission (Connection::StationIdLeadCallback; under the engine lock).
    void setStationIdCallback(Connection::StationIdCallback cb);
    void setStationIdLeadCallback(Connection::StationIdLeadCallback cb);
    // The tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001; both fired under the engine lock).
    void setTransmitConnectAckToneCallback(Connection::TransmitConnectAckToneCallback cb);
    void setExpectConnectAckToneCallback(Connection::ExpectConnectAckToneCallback cb);
    // Whether the session is in that grace (the peer has closed; only re-ACKs remain).
    bool peerClosedGraceActive() const;
    // A close grace of either kind (the responder's, or a crossed close's): the station hears calls
    // there too, and a CONNECT addressed to it ends it (INV-CLOSE-GRACE-CALL-001).
    // endCloseGraceForCall returns true when the station is idle afterwards and answers the CONNECT.
    bool closeGraceActive() const;
    bool awaitingConnectAckConfirmation() const;
    bool endCloseGraceForCall(uint32_t dst_hash);
    void setDataReceivedCallback(DataReceivedCallback cb);

    // --- Connection Control ---

    bool connect(const std::string& remote_call);
    // The operator's answer to the parked call (Connection::acceptCall / rejectCall); false when
    // no call is parked. Its frame is keyed on the next tick(), as an automatic answer is.
    bool acceptCall();
    bool rejectCall();
    bool hasParkedCall() const;
    void dropParkedCall();
    uint32_t parkedCallAnswerWindowMs() const;
    uint32_t parkedCallSilenceLimitMs() const;
    void disconnect();
    void abort();  // hard abort: TX stopped, DISCONNECTED in any state (Connection::abort)
    void abortTxNow();

    // --- Data Transfer ---

    bool sendMessage(const std::string& text);
    bool sendBinary(const Bytes& data);
    bool isReadyToSend() const;
    size_t getTxBacklogBytes() const;

    // --- File Transfer ---

    bool sendFile(const std::string& filepath);
    void setReceiveDirectory(const std::string& dir);
    void cancelFileTransfer();
    bool isFileTransferInProgress() const;
    FileTransferProgress getFileProgress() const;
    BurstActivity getBurstActivity() const;

    void setFileProgressCallback(FileProgressCallback cb);
    void setFileReceivedCallback(FileReceivedCallback cb);
    void setFileSentCallback(FileSentCallback cb);

    // --- Modem Interface ---

    void onRxData(const Bytes& data, bool physical_turn_complete = false);
    void onAcceptedOFDMDataSync(float sync_correlation);
    // §14.27: a decoded interleaved burst delivered as a unit (group_seq, ordered
    // DATA frames, all-logical-frames-decoded) for the one-way burst transport.
    void onBurstGroupReceived(uint16_t group_seq, const std::vector<Bytes>& frames,
                              bool all_ok, float quality, uint16_t frame_mask = 0xFFFF,
                              uint8_t group_size = 0,
                              bool geometry_proven = false);

    // DESC-SWITCH Phase 1: the receiver's decoder
    // consumed a BURST_HEADER descriptor announcing a different mod/rate — the
    // protocol layer follows it (RX-side applyDataMode; no MODE_CHANGE ACK
    // machinery). Delegates to Connection::onDescriptorModeChange.
    void onAnchoredBurstNoGroup(bool payload_seen);
    // State-only notification: the decoder abandoned a marker-armed candidate
    // without wire-proven group geometry. No ACK or selector sample is emitted.
    void onBurstOutcomeUnknown();
    void setBurstFrameEvms(const std::vector<float>& evm_db,
                           const std::vector<FrameCarrierReadings>& carriers = {});  // EVM rate selector
    void setBurstFrameTemporalCvs(const std::vector<float>& tcv);  // 500 Hz steadiness
    // Lock-free on purpose (atomic store in Connection): callable from the TX path while a
    // Connection callback holds the engine mutex.
    void setTxPaprOffsetDb(float db);
    void onDescriptorModeChange(Modulation mod, CodeRate rate, int cw_per_frame);

    // Hand a tone-burst ACK detection from the receiver's
    // ToneBurstAckMonitor (installed in StreamingDecoder) to the
    // protocol layer. Delegates to Connection::onToneBurstAck. Returns
    // true iff the detection matched an in-flight burst-transport group.
    bool onToneBurstAck(
        const ultra::waveform::tone_burst_ack::ToneBurstAckDetection& detection);
    bool isToneBurstAckCandidatePlausible(
        const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload) const;
    size_t toneBurstAckInFlightSpan() const;
    // The initiator listens for a tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001).
    bool connectAckToneExpected() const;
    void tick(uint32_t elapsed_ms);

    // §14.36 Phase 5c live GUI surface: the sender's most recent decode-headroom
    // sample and the last adaptive action (e.g. "rate R3/4 -> R2/3 (q=0.18)" or
    // "hold R3/4 (q=0.85)"). lastGroupQuality < 0 means no sample yet. Safe to
    // call from the GUI thread; both proxy the Connection getters under the
    // protocol engine mutex.
    float lastGroupQuality() const;
    std::string lastAdaptiveAction() const;

    // --- State ---

    ConnectionState getState() const;
    std::string getRemoteCallsign() const;
    bool isConnected() const;
    // True for the station that initiated the current connection. Scripted
    // scenarios use this to give exactly one endpoint teardown ownership.
    bool isInitiator() const;
    // Whether this station initiated the session that last reached CONNECTED (1), answered it (0),
    // or none yet (-1). Lock-free: safe inside the connection callbacks. In a call collision the
    // station that placed a call can end up the responder (BUG-SIMULTANEOUS-CALL-LOCKSTEP).
    int connectedAsInitiator() const {
        return connected_as_initiator_.load(std::memory_order_acquire);
    }
    // Lock-free (the frontend's tone-ACK callback runs under the engine lock).
    uint32_t toneAckMaxSymbolMs() const { return connection_.toneAckMaxSymbolMs(); }
    uint32_t toneAckPeerRtoMs() const { return connection_.toneAckPeerRtoMs(); }
    uint32_t toneAckStationIdLeadMs() const { return connection_.toneAckStationIdLeadMs(); }
    // Lock-free, any thread: audio carrying this station's IDENT was dropped before the transmitter.
    void noteStationIdLeadUnsent();

    ConnectionStats getStats() const;
    void resetStats();
    void reset();

    // --- Waveform Mode ---

    WaveformMode getNegotiatedMode() const;
    // Raw-PHY bitrate estimate for the currently negotiated waveform.
    // Returns 0 if no waveform is negotiated yet. See
    // waveform_selection.hpp::estimatedBitrateBpsForMode.
    int getCurrentBitrate_bps() const;
    void setPreferredMode(WaveformMode mode);
    void setModeCapabilities(uint8_t caps);
    bool isPhyMaskV1Negotiated() const;

    // Session-scoped narrowband override (cleared on disconnect/reset)
    void setNarrowbandOverride(WaveformMode mode);
    // A decoded frame, before onRxData: a CONNECT to this station, heard idle or while calling,
    // opens the call on its chirp's bandwidth (`narrowband`: the decoder that heard it).
    void noteInboundCallBandwidth(const Bytes& frame, bool narrowband);

    // Forced data mode - operator can override SNR-based selection
    // Set before calling connect(). Values are sent in CONNECT frame.
    // 0xFF (AUTO) = let responder decide based on SNR
    void setForcedModulation(Modulation mod);
    void setForcedCodeRate(CodeRate rate);
    Modulation getForcedModulation() const;
    CodeRate getForcedCodeRate() const;
    void setSoftCombiningHARQ(bool enable);
    fec::SoftCombineBuffer* softCombineBuffer();

    void setModeNegotiatedCallback(ModeNegotiatedCallback cb);
    void setConnectWaveformChangedCallback(ConnectWaveformChangedCallback cb);
    WaveformMode getConnectWaveform() const;
    void setInitialConnectWaveform(WaveformMode mode);

    using PhyMaskV1NegotiatedCallback = Connection::PhyMaskV1NegotiatedCallback;
    void setPhyMaskV1NegotiatedCallback(PhyMaskV1NegotiatedCallback cb);

    // Callback when handshake is confirmed (safe to switch to negotiated waveform)
    using HandshakeConfirmedCallback = Connection::HandshakeConfirmedCallback;
    void setHandshakeConfirmedCallback(HandshakeConfirmedCallback cb);

    // --- Adaptive Data Mode ---

    // Set measured SNR from modem (used for adaptive mode selection).
    // data_aided: the value is the MC-DPSK data-aided (fade-averaged) estimate,
    // not the training snapshot — see connectSelectionSnrDb's saturation bound.
    void setMeasuredSNR(float snr_db, SNRSource source = SNRSource::NONE,
                        bool data_aided = false);
    // §6: fade-averaged physical channel SNR stats (entry-pick physics cap).
    void setPhysicalChannelStats(float mean_db, float spread_db, uint32_t n);
    // MC-DPSK rate change: the constellation of the frame about to be passed to onRxData, and a
    // frame the modem could not decode (modulation as int, -1 when unknown).
    void noteRxMcDpskModulation(Modulation mod);
    // The peer's MC-DPSK frames are cw_count codewords, not the session's (Connection::noteRxMcDpskGeometry).
    void noteRxMcDpskGeometry(int cw_count);
    // A burst descriptor named the peer's window anchor (Connection::noteBurstWindowAnchor).
    void noteBurstWindowAnchor(uint8_t epoch, uint16_t base_low);
    void noteRxMcDpskFrameLost(int modulation);
    // An MC-DPSK burst delivered frames and lost its end-of-turn frame (Connection::
    // noteMcDpskBurstTailLost): one ACK for what it holds, at the burst's end.
    void onMcDpskBurstTailLost(int frames_delivered);
    void noteRxWaveform(WaveformMode mode);
    void noteRxFrameMcDpsk(bool mcdpsk, Modulation mcdpsk_mod = Modulation::AUTO);
    void noteRxMcDpskMargin(bool upper_rung_margin);
    float getMeasuredSNR() const;
    SNRSource getMeasuredSNRSource() const;

    // A decoded frame's channel SNR (Connection::addChannelSnr, INV-SNR-SCALE-001). The binding feeds
    // every frame of this station's link, an OFDM group's members included, BEFORE the frame (or
    // group) is handed to the protocol: the reply to it reads the pool.
    void addChannelSnr(const snr_scale::ChannelSnr& channel, ReadingLevel level);
    // The link's channel SNR (Connection::channelSnrEstimate).
    ChannelSnrEstimate channelSnrEstimate(uint64_t max_age_ms = UINT64_MAX,
                                          size_t max_frames = ChannelSnrPool::kCapacity) const;
    // Set channel quality including fading detection; physical_db: the frame's physical channel
    // SNR when its waveform measured one (NAN otherwise).
    void setChannelQuality(float snr_db, float fading_index,
                           SNRSource source = SNRSource::NONE,
                           bool data_aided = false, float physical_db = NAN);
    // Set the OFDM Doppler-coherence verdict (Good/Moderate discriminator), measured
    // separately from fading_index. See docs/CHANNEL_DISCRIMINATOR_DESIGN_2026_06_15.md.
    // doppler_hz: the estimator's SECONDARY/approximate RMS-Doppler readout (0 = not
    // estimable), riding the same feed — consumed only by the retx trough-pacing deferral
    // (docs/RETX_PACING_DESIGN_2026_07_03.md), never a decode decision.
    void setChannelCoherence(float coherence_score, float doppler_hz, bool valid);
    // Software-ALC (BUG-QAM16-RIG-LEVEL-BUDGET): feed the decoder's per-burst RX level
    // verdict (connection_policy::RxLevelVerdict as int) + measurement seq. Call BEFORE
    // onBurstGroupReceived so the drive advisory rides that group's tone-burst ACK.
    void setRxLevelVerdict(int verdict, uint32_t seq);
    // RX-AUTHORITY: the decoder has measured the OFDM channel (Connection::
    // noteBurstChannelMeasured). Call BEFORE onBurstGroupReceived so the rung command rides that
    // group's ACK.
    void noteBurstChannelMeasured();
    bool shouldUseRxFrameForChannelQuality(const Bytes& data) const;
    // Whether a received frame's SNR is a reading of this station's link (Connection::
    // rxFrameMeasuresOurLink, A4): no reading of a stranger's frame sets the SNR or enters the pool.
    bool rxFrameMeasuresOurLink(const Bytes& data) const;
    float getFadingIndex() const;
    // Connection::expectedPeerResendMs (the listen-before-ACK deadline's sender RTO).
    uint32_t expectedPeerResendMs() const;

    // Get current data mode
    Modulation getDataModulation() const;
    CodeRate getDataCodeRate() const;

    // Set callback for data mode changes
    using DataModeChangedCallback = Connection::DataModeChangedCallback;
    void setDataModeChangedCallback(DataModeChangedCallback cb);
    void setSessionAddressesCallback(Connection::SessionAddressesCallback cb);
    void setSessionCallsignsCallback(Connection::SessionCallsignsCallback cb);
    void setRxRungPriorCallback(Connection::RxRungPriorCallback cb);
    void setWaveformCrossingCallback(Connection::WaveformCrossingCallback cb);
    void setRobustControlOnceCallback(std::function<void(Modulation)> cb);
    void setLightControlOnceCallback(std::function<void()> cb);
    void setOwnTxReleaseMs(uint32_t ms);
    void setPeerTxReleaseCallback(std::function<void(uint32_t)> cb);

    // Burst mode TX callback - transmits multiple frames as single audio burst (OFDM only)
    using TransmitBurstCallback = Connection::TransmitBurstCallback;
    void setTransmitBurstCallback(TransmitBurstCallback cb);

    // Emit path for the tone-burst ACK, the burst transport's ACK
    // (Connection::TransmitToneBurstAckCallback).
    using TransmitToneBurstAckCallback = Connection::TransmitToneBurstAckCallback;
    using LegacyTransmitToneBurstAckCallback =
        Connection::LegacyTransmitToneBurstAckCallback;
    void setTransmitToneBurstAckCallback(TransmitToneBurstAckCallback cb);
    void setTransmitToneBurstAckCallback(LegacyTransmitToneBurstAckCallback cb);

    using ArmToneBurstAckMonitorCallback = Connection::ArmToneBurstAckMonitorCallback;
    void setArmToneBurstAckMonitorCallback(ArmToneBurstAckMonitorCallback cb);

    // Software-ALC sender-side hook: a decoded ACK carried a non-hold drive
    // advisory. Fires under the engine mutex — host must not re-enter the protocol
    // from it (atomics + logging only).
    using DriveAdvisoryCallback = Connection::DriveAdvisoryCallback;
    void setDriveAdvisoryCallback(DriveAdvisoryCallback cb);

    // BUG-MC-RETRY-SPURIOUS: host TX-keyed predicate — see
    // Connection::setTxActiveProvider. Set once at wiring; called from the engine
    // tick under the mutex, so it must be trivially thread-safe (read an atomic).
    void setTxActiveProvider(std::function<bool()> provider);

    void setChannelBusyQuery(std::function<bool()> query);
    void setRxActivityQuery(std::function<bool(uint32_t within_ms)> query);

    // Half-duplex INTERACTIVE (bidirectional) data path — the TNC / Winlink-B2F
    // case where both stations alternately transmit. Keeps the ISS/IRS turn gate
    // on burst sends so the directions serialize instead of colliding.
    void setHalfDuplexInteractive(bool v);

    // Invoked when this station acquires the half-duplex DATA turn — the TNC wires
    // it to ModemEngine::forceNextFrameFullPreamble() so the first post-turn-flip
    // transmission re-anchors the new receiver (BUG-TNC-B2F-001).
    using DataTurnAcquiredCallback = Connection::DataTurnAcquiredCallback;
    void setDataTurnAcquiredCallback(DataTurnAcquiredCallback cb);

    // Arm the RX decoder to cold-acquire a full chirp+LTS anchor — the TNC wires it
    // to ModemEngine::expectFullOFDMAnchorOnce(). Re-armed each tick while yielded and
    // waiting for the peer's first burst, so the expectation survives the turn-flip gap
    // (BUG-TNC-B2F-001).
    using FullOFDMAnchorExpectedCallback = Connection::FullOFDMAnchorExpectedCallback;
    void setFullOFDMAnchorExpectedCallback(FullOFDMAnchorExpectedCallback cb);

    // A call of this station's own starts (connect()): the frontend begins the modem's per-call
    // state (ModemEngine::beginOutboundCall).
    using OutboundCallStartCallback = Connection::OutboundCallStartCallback;
    void setOutboundCallStartCallback(OutboundCallStartCallback cb);

private:
    Connection connection_;

    // The engine trace (attachTrace). The pointer is read lock-free (setTxPaprOffsetDb and
    // noteStationIdLeadUnsent take no lock); the shared_ptr keeps the tap alive.
    std::shared_ptr<trace::EngineTap> tap_owner_;
    std::atomic<trace::EngineTap*> tap_{nullptr};
    // The Connection callback slots a front end installed, by the output Kind each fires: a replay
    // installs the same ones (Connection behaves differently with a slot empty).
    std::bitset<256> installed_slots_;
    bool tracing() const { return tap_.load(std::memory_order_acquire) != nullptr; }
    void traceRecord(trace::Kind kind, const Bytes& body = {}) const;
    void noteSlotLocked(trace::Kind slot, bool installed);
    Connection::SteadyClockFn steady_clock_base_;  // setSteadyClock's; empty: the real clock
    void installSteadyClockLocked();
    std::function<float()> papr_offset_source_;  // setLockFreeInputSources
    std::function<bool()> id_lead_unsent_source_;
    void installLockFreeHooksLocked();

    TxDataCallback on_tx_data_;
    MessageReceivedCallback on_message_received_;
    MessageTxStatusCallback on_message_tx_status_;
    ConnectionChangedCallback on_connection_changed_;
    ConnectionChangedCallback on_station_connection_changed_;
    // Both connection-changed slots, station first (caller holds mutex_).
    void notifyConnectionChanged(ConnectionState state, const std::string& info);
    DisconnectTeardownCallback on_disconnect_teardown_;
    IncomingCallCallback on_incoming_call_;
    PeerClosedCallback on_peer_closed_;
    LocalCloseCallback on_local_close_;
    DataReceivedCallback on_data_received_;

    mutable ProtocolEngineMutex mutex_;
    // Role in the current/last session: 1 initiator, 0 responder, -1 none yet. Lock-free.
    std::atomic<int> connected_as_initiator_{-1};

    Bytes rx_buffer_;

    struct PendingTxFrame {
        Bytes data;
        bool expect_full_ofdm_anchor_after_tx = false;
    };
    std::vector<PendingTxFrame> tx_queue_;
    bool defer_tx_ = false;

    struct PendingMessageReceived {
        std::string from;
        std::string text;
    };
    struct PendingDataReceived {
        Bytes data;
        bool more_data = false;
    };
    struct PendingCallbackEvent {
        enum class Type {
            MESSAGE_RECEIVED,
            MESSAGE_TX_STATUS,
            DATA_RECEIVED,
        };

        Type type = Type::MESSAGE_RECEIVED;
        PendingMessageReceived message;
        MessageTxStatusEvent tx_status;
        PendingDataReceived data;
    };
    struct PendingCallbackBatch {
        MessageReceivedCallback message_received;
        MessageTxStatusCallback message_tx_status;
        DataReceivedCallback data_received;
        std::vector<PendingCallbackEvent> events;
    };
    std::vector<PendingCallbackEvent> pending_callback_events_;
    bool pending_callback_dispatch_active_ = false;

    void handleTxFrame(const Bytes& frame_data, bool expect_full_ofdm_anchor_after_tx);
    void processRxBuffer(bool input_physical_turn_complete = false);
    PendingCallbackBatch takePendingCallbacksLocked();
    static void emitPendingCallbacks(PendingCallbackBatch callbacks);
    void dispatchPendingCallbacks();
};

} // namespace protocol
} // namespace ultra
