#pragma once

#include "modem_adapter.hpp"

#include <limits>
#include "protocol/protocol_engine.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ultra::gui {
class AudioEngine;
}

namespace ultra::tnc {

class TNCServer;

class TNCBridgeEventSink {
public:
    virtual ~TNCBridgeEventSink() = default;

    virtual void postModemConnected(const std::string& src, const std::string& dst, int bw) = 0;
    virtual void postModemDisconnected() = 0;
    virtual void postModemPTT(bool on) = 0;
    virtual void postModemDataReceived(std::vector<uint8_t> bytes) = 0;
    virtual void postModemBufferLevel(int bytes) = 0;
    virtual void postModemSNR(float db) = 0;
    virtual void postModemBitrate(int bps) = 0;
    virtual void postModemIncomingCall(std::string peer) = 0;
    // A complete command-port line from the modem side (MSG / FILE notices of the TNC extensions).
    virtual void postModemNotice(std::string line) { (void)line; }
    // A MONITOR line (TNC extension, MONITOR ON).
    virtual void postModemMonitor(std::string line) { (void)line; }
};

class ProtocolEnginePort {
public:
    using ConnectionChangedCallback = protocol::ProtocolEngine::ConnectionChangedCallback;
    using IncomingCallCallback = protocol::ProtocolEngine::IncomingCallCallback;
    using DataReceivedCallback = protocol::ProtocolEngine::DataReceivedCallback;
    using FileReceivedCallback = protocol::ProtocolEngine::FileReceivedCallback;

    virtual ~ProtocolEnginePort() = default;

    virtual void setLocalCallsign(const std::string& call) = 0;
    virtual std::string getLocalCallsign() const = 0;
    virtual void setAutoAccept(bool auto_accept) = 0;
    virtual void setAnswerCalls(bool answer) { (void)answer; }
    // The operator's answer to a parked call (auto-accept off). Defaults for fakes: nothing parked.
    virtual bool acceptCall() { return false; }
    virtual bool rejectCall() { return false; }
    virtual void dropParkedCall() {}
    // 1 initiator / 0 responder of the session that reached CONNECTED, -1 unknown. Lock-free.
    virtual int connectedAsInitiator() const { return -1; }
    virtual bool connect(const std::string& remote_call) = 0;
    virtual void disconnect() = 0;
    virtual void abortTxNow() = 0;
    // Hard abort: no TX, DISCONNECTED in any state. Default for fakes: the old TX-stop + disconnect.
    virtual void abortSession() {
        abortTxNow();
        disconnect();
    }
    virtual bool sendBinary(const ultra::Bytes& data) = 0;
    virtual bool sendFile(const std::string& path) = 0;
    virtual size_t getTxBacklogBytes() const = 0;
    virtual protocol::ConnectionState getState() const = 0;
    virtual std::string getRemoteCallsign() const = 0;
    virtual protocol::WaveformMode getNegotiatedMode() const = 0;
    virtual void setPreferredMode(protocol::WaveformMode mode) = 0;
    virtual protocol::ConnectionStats getStats() const = 0;
    virtual Modulation getDataModulation() const = 0;
    virtual CodeRate getDataCodeRate() const = 0;

    virtual void setConnectionChangedCallback(ConnectionChangedCallback cb) = 0;
    virtual void setIncomingCallCallback(IncomingCallCallback cb) = 0;
    // The peer's DISCONNECT started this station's re-ACK grace (defaults for fakes: never).
    virtual void setPeerClosedCallback(std::function<void()> cb) { (void)cb; }
    // Something the host wrote will never be delivered (a block the ARQ gave up on, a staged unit
    // whose transfer failed). Defaults for fakes: never.
    virtual void setSendFailedCallback(std::function<void(const std::string&)> cb) { (void)cb; }
    // ProjectUltra TNC extensions (SENDMSG / SENDFILE). A text message on the engine's message path
    // (the GUI's chat): its arrival and its delivery outcome. A named file on the engine's file path
    // (the GUI's Send File): its outcome. Defaults for fakes: unsupported.
    virtual bool sendMessage(const std::string& text) { (void)text; return false; }
    virtual bool sendNamedFile(const std::string& path) { (void)path; return false; }
    virtual void setMessageReceivedCallback(
        std::function<void(const std::string& from, const std::string& text)> cb) { (void)cb; }
    virtual void setTextMessageStatusCallback(
        std::function<void(bool delivered, const std::string& text)> cb) { (void)cb; }
    virtual void setNamedFileSentCallback(
        std::function<void(bool success, const std::string& error)> cb) { (void)cb; }
    virtual bool peerClosedGraceActive() const { return false; }
    virtual void setDataReceivedCallback(DataReceivedCallback cb) = 0;
    virtual void setFileReceivedCallback(FileReceivedCallback cb) = 0;
};

class TNCBridge : public ModemAdapter {
public:
    using ConnectionChangedCallback = protocol::ProtocolEngine::ConnectionChangedCallback;
    using PreferredWaveformChangedCallback = std::function<void(protocol::WaveformMode mode)>;
    // Fires alongside the existing PTT event-sink notification so a host
    // binary (e.g. ultra_tnc) can drive a hardware PTT line without
    // routing through the TCP cmd port.
    using PttChangedCallback = std::function<void(bool on)>;
    // Fires when the local callsign changes (MYCALL / startConnect) so a host binary can keep
    // the modem's RX address filter in sync with the operator's live callsign.
    using LocalCallChangedCallback = std::function<void(const std::string& call)>;
    // MONITOR ON|OFF: the host binary runs the monitor receiver and routes the audio to it (true:
    // done). Called from the thread that runs the TNC session; must not block.
    using MonitorHandler = std::function<bool(bool on)>;
    // MONITOR SAVE <dir>|OFF: the host binary writes intercepted files whose CRC matches there ("" = OFF).
    using MonitorSaveHandler = std::function<bool(const std::string& dir)>;

    TNCBridge(protocol::ProtocolEngine& engine, gui::AudioEngine& audio);
    TNCBridge(ProtocolEnginePort& engine, gui::AudioEngine& audio);
    ~TNCBridge() override;

    void attachServer(TNCServer* server);
    void attachEventSink(TNCBridgeEventSink* sink);

    void setConnectionChangedCallback(ConnectionChangedCallback cb);
    void setPreferredWaveformChangedCallback(PreferredWaveformChangedCallback cb);
    void setPttChangedCallback(PttChangedCallback cb);
    void setLocalCallChangedCallback(LocalCallChangedCallback cb);
    void setMonitorHandler(MonitorHandler handler);
    void setMonitorSaveHandler(MonitorSaveHandler handler);

    void setMyCall(const std::vector<std::string>& calls) override;
    void setBandwidth(int hz) override;
    void setListen(bool on) override;
    bool setListenAsk() override;
    bool acceptCall() override;
    bool rejectCall() override;
    // MONITOR ON (TNC extension): refused unless the engine is idle (no session, no call). The
    // engine stops answering (no auto-accept, no probe answers, a parked call dropped), the host
    // binary's handler moves the audio to its monitor, and while it is on the bridge places no call,
    // starts no listening and keys nothing (queued TX audio is dropped). OFF: the handler moves the
    // audio back; the session restores its standing LISTEN.
    bool setMonitor(bool on) override;
    bool setMonitorSaveDirectory(const std::string& dir) override;
    bool monitoring() const { return monitoring_.load(std::memory_order_acquire); }
    // A MONITOR line for the host (the host binary formats the monitor's events, tnc_monitor.hpp).
    void postMonitor(std::string line);
    void applyListen(bool on);
    void startConnect(const std::string& src, const std::string& dst) override;
    void disconnect() override;
    void abort() override;
    void cancelCall() override;
    bool sendBinary(const std::vector<uint8_t>& bytes) override;
    bool sendFile(const std::string& path) override;
    int sendMessage(const std::string& text) override;
    bool sendNamedFile(const std::string& path) override;
    // Where a named file received from the peer is saved (SENDFILE from the far TNC or the GUI).
    void setUserReceiveDirectory(const std::string& dir);

    int getTxBackloggBytes() const override;
    int getTxBacklogBytes() const;
    int getCurrentSNR_db() const override;
    int getCurrentBitrate_bps() const override;
    // The data rung changed: report its information rate to the host (BITRATE) and to STATS.
    void reportSessionDataRate(int bps);
    // The operator's channel SNR (StationCore::operatorChannelSnr, INV-SNR-SCALE-001; dB on the
    // dial), the value the GUI meter shows. In a session: the session's recent frames, posted to the
    // host as SN on each 0.1 dB change while CONNECTED, and the SN query's answer.
    void reportOperatorSnr(float db);
    // Outside a session: the last frame heard (the SN query's answer there; never posted).
    void noteHeardChannelSnr(float db);
    State getState() const override;
    ModemStats getStats() const override;

    void start();
    void stop();
    void tick(uint32_t elapsed_ms);

private:
    void wirePECallbacks();
    void clearPECallbacks();
    void notifyLocalCallChanged(const std::string& call);
    void onConnectionChanged(protocol::ConnectionState state, const std::string& info);
    void onDataReceived(const ultra::Bytes& bytes, bool more_data);
    // A modem FILE TRANSFER completed inbound: the reconstructed file (the wire bytes the
    // far TNC staged) lands on disk; we read it, hand it to the same data-received sink as
    // streamed bytes (so the session decodes + delivers it out the data port), then remove
    // the temp file. This is the RX half of the bulk-stream-over-file-transport path.
    void onFileReceived(const std::string& path, bool success, const std::string& error);
    void onIncomingCall(const std::string& peer);
    void onMessageReceived(const std::string& from, const std::string& text);
    void onTextMessageStatus(bool delivered, const std::string& text);
    void onNamedFileSent(bool success, const std::string& error);
    void failPendingExtensions();
    void postNotice(std::string line);
    void onPeerClosed();
    void onAudioQueueState(bool active, uint32_t elapsed_ms);

    static protocol::WaveformMode waveformForBandwidth(int hz);
    static int nominalBitrateForBandwidth(int hz);
    static int bitrateEstimate(protocol::WaveformMode mode);
    static State toTNCState(protocol::ConnectionState state);
    void postPTT(bool on);

    // Mutex-guarded snapshot. Returns a copy of the shared_ptr so
    // the caller can drop the lock before invoking sink methods.
    std::shared_ptr<TNCBridgeEventSink> snapshotEventSink() const;

    std::unique_ptr<ProtocolEnginePort> owned_engine_;
    ProtocolEnginePort& engine_;
    gui::AudioEngine& audio_;

    // Shared-ptr ownership so a concurrent reader that's already
    // copied the sink keeps it alive across an attachServer() /
    // attachEventSink() teardown. Mutex protects only the swap, not
    // the sink method calls — readers copy the shared_ptr, drop the
    // mutex, then invoke methods without holding a lock through
    // potentially slow TCP I/O. External raw-pointer sinks are
    // wrapped with a no-op deleter so the bridge doesn't destroy
    // state it doesn't own.
    // TNC extensions (SENDMSG / SENDFILE): messages awaiting their outcome, oldest first (id,
    // text), named files in flight (name), and a received text message whose raw copy the engine
    // also hands the data callback (suppressed: the host already got it as MSG RECEIVED).
    std::mutex ext_mutex_;
    std::deque<std::pair<int, std::string>> pending_messages_;
    std::deque<std::string> pending_named_files_;
    int next_message_id_ = 1;
    std::string suppress_data_text_;
    std::string user_receive_dir_;

    mutable std::mutex event_sink_mutex_;
    std::shared_ptr<TNCBridgeEventSink> event_sink_;

    mutable std::mutex state_mutex_;
    std::string local_call_;
    std::string remote_call_;
    int requested_bw_ = 2300;
    // True when the upcoming CONNECTED transition is from a peer-initiated
    // call (we received a CONNECT). Used to emit CONNECTED with the
    // correct initiator/responder order. pat-vara dispatches by which
    // callsign sits in parts[1] vs parts[2]: matching local_call in
    // parts[1] is the outbound case, parts[2] is the inbound case.
    bool inbound_pending_ = false;

    std::atomic<State> state_{State::IDLE};
    std::atomic<bool> started_{false};
    std::atomic<bool> ptt_active_{false};
    // The session rung's information rate (connection_policy::sessionDataRateBps), 0 outside one.
    std::atomic<int> session_rate_bps_{0};
    // The last operator SNR reported in this session, in 0.1 dB; kNoOperatorSnr outside one.
    static constexpr int kNoOperatorSnr = std::numeric_limits<int>::min();
    std::atomic<int> operator_snr_tenths_{kNoOperatorSnr};
    std::atomic<int> heard_snr_tenths_{kNoOperatorSnr};  // noteHeardChannelSnr
    // A received block failed its integrity check: the session ends from tick() (the file
    // callback runs under the engine lock). BUG-TNC-FAILED-BLOCK-SILENT.
    std::atomic<bool> failed_receive_disconnect_{false};
    void onSendFailed(const std::string& what);
    std::mutex ptt_mutex_;
    uint32_t ptt_tail_ms_ = 0;

    // BUFFER event tracking. Pat / Winlink rely on BUFFER N updates from
    // the modem to know when their outgoing data has actually finished
    // transmitting (BUFFER 0 = TX queue drained). Without this, Pat hangs
    // after each write waiting for a confirmation we never send.
    int last_reported_backlog_ = -1;

    mutable std::mutex callback_mutex_;
    ConnectionChangedCallback connection_changed_cb_;
    PreferredWaveformChangedCallback preferred_waveform_changed_cb_;
    PttChangedCallback ptt_changed_cb_;
    LocalCallChangedCallback local_call_changed_cb_;
    MonitorHandler monitor_handler_;
    MonitorSaveHandler monitor_save_handler_;
    std::atomic<bool> monitoring_{false};

    // Stuck-transmitter guard (tick()).
    size_t tx_queue_last_size_ = 0;
    uint32_t tx_queue_stall_ms_ = 0;

public:
    // PTT stays keyed this long after the last sample is on the air (AudioEngine::isTxPlayedOut,
    // INV-TX-AIR-END-001). Until 2026-12-10 it ran from the queue's end and stood for the device's
    // playout; the device's own latency past the air-end model measures 15-26 ms (CoreAudio,
    // tools/measure_tx_playout), so 200 ms is now longer than needed (ARCHITECTURE_PLAN C4).
    static constexpr uint32_t kPttTailMs = 200;
    // Queued TX audio that has not drained for this long means the output device stopped.
    static constexpr uint32_t kTxStallMs = 1000;
};

} // namespace ultra::tnc
