#include "tnc_bridge.hpp"

#include "gui/audio_engine.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/off_air_file.hpp"
#include "protocol/waveform_selection.hpp"
#include "tnc_server.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/logging.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <mutex>
#include <system_error>
#include <utility>
#include <vector>

namespace ultra::tnc {

namespace {

class RealProtocolEnginePort final : public ProtocolEnginePort {
public:
    explicit RealProtocolEnginePort(protocol::ProtocolEngine& engine)
        : engine_(engine) {}

    void setLocalCallsign(const std::string& call) override {
        engine_.setLocalCallsign(call);
    }

    std::string getLocalCallsign() const override {
        return engine_.getLocalCallsign();
    }

    void setAutoAccept(bool auto_accept) override {
        engine_.setAutoAccept(auto_accept);
    }

    void setAnswerCalls(bool answer) override {
        engine_.setAnswerCalls(answer);
    }

    bool acceptCall() override { return engine_.acceptCall(); }
    bool rejectCall() override { return engine_.rejectCall(); }
    void dropParkedCall() override { engine_.dropParkedCall(); }

    int connectedAsInitiator() const override { return engine_.connectedAsInitiator(); }

    bool connect(const std::string& remote_call) override {
        return engine_.connect(remote_call);
    }

    void disconnect() override {
        engine_.disconnect();
    }

    void abortTxNow() override {
        engine_.abortTxNow();
    }

    void abortSession() override {
        engine_.abort();
    }

    bool sendBinary(const ultra::Bytes& data) override {
        return engine_.sendBinary(data);
    }

    bool sendFile(const std::string& path) override {
        return sendFileOfKind(path, FileKind::Stream);
    }

    bool sendNamedFile(const std::string& path) override {
        return sendFileOfKind(path, FileKind::Named);
    }

    bool sendMessage(const std::string& text) override {
        return engine_.sendMessage(text);
    }

    size_t getTxBacklogBytes() const override {
        return engine_.getTxBacklogBytes();
    }

    protocol::ConnectionState getState() const override {
        return engine_.getState();
    }

    std::string getRemoteCallsign() const override {
        return engine_.getRemoteCallsign();
    }

    protocol::WaveformMode getNegotiatedMode() const override {
        return engine_.getNegotiatedMode();
    }

    void setPreferredMode(protocol::WaveformMode mode) override {
        engine_.setPreferredMode(mode);
    }

    protocol::ConnectionStats getStats() const override {
        return engine_.getStats();
    }

    Modulation getDataModulation() const override {
        return engine_.getDataModulation();
    }

    CodeRate getDataCodeRate() const override {
        return engine_.getDataCodeRate();
    }

    void setConnectionChangedCallback(ConnectionChangedCallback cb) override {
        if (!cb) {
            engine_.setConnectionChangedCallback({});
            return;
        }
        engine_.setConnectionChangedCallback(
            [this, cb = std::move(cb)](protocol::ConnectionState state, const std::string& info) {
                // A session's end drops its queued transfers: no completion is owed any more.
                if (state == protocol::ConnectionState::DISCONNECTED) {
                    std::lock_guard<std::mutex> lock(cb_mutex_);
                    file_kinds_.clear();
                }
                cb(state, info);
            });
    }

    void setIncomingCallCallback(IncomingCallCallback cb) override {
        engine_.setIncomingCallCallback(std::move(cb));
    }

    void setPeerClosedCallback(std::function<void()> cb) override {
        engine_.setPeerClosedCallback(std::move(cb));
    }

    bool peerClosedGraceActive() const override { return engine_.peerClosedGraceActive(); }

    void setSendFailedCallback(std::function<void(const std::string&)> cb) override {
        {
            std::lock_guard<std::mutex> lock(cb_mutex_);
            send_failed_cb_ = std::move(cb);
        }
        installOutcomeCallbacks();
    }

    void setTextMessageStatusCallback(
        std::function<void(bool delivered, const std::string& text)> cb) override {
        {
            std::lock_guard<std::mutex> lock(cb_mutex_);
            text_status_cb_ = std::move(cb);
        }
        installOutcomeCallbacks();
    }

    void setNamedFileSentCallback(
        std::function<void(bool success, const std::string& error)> cb) override {
        {
            std::lock_guard<std::mutex> lock(cb_mutex_);
            named_file_cb_ = std::move(cb);
        }
        installOutcomeCallbacks();
    }

    void setMessageReceivedCallback(
        std::function<void(const std::string& from, const std::string& text)> cb) override {
        engine_.setMessageReceivedCallback(std::move(cb));
    }

    void setDataReceivedCallback(DataReceivedCallback cb) override {
        engine_.setDataReceivedCallback(std::move(cb));
    }

    void setFileReceivedCallback(FileReceivedCallback cb) override {
        engine_.setFileReceivedCallback(std::move(cb));
    }

private:
    // Which kind of file transfer each completion belongs to: the engine finishes them in the
    // order they were handed over (one in flight, the next queued).
    enum class FileKind { Stream, Named };

    bool sendFileOfKind(const std::string& path, FileKind kind) {
        {
            std::lock_guard<std::mutex> lock(cb_mutex_);
            file_kinds_.push_back(kind);
        }
        if (engine_.sendFile(path)) return true;
        // The session can end while the engine call waits for the protocol mutex, and its end
        // clears the list (only this thread pushes, so a non-empty list still ends with ours).
        std::lock_guard<std::mutex> lock(cb_mutex_);
        if (!file_kinds_.empty()) file_kinds_.pop_back();
        return false;
    }

    // One engine callback per outcome, split here: a data-port block or staged unit that fails is
    // the host's stream with a hole (send-failed); a text message or named file is reported on its
    // own. Callbacks run under the engine lock, so they only call the stored functions.
    void installOutcomeCallbacks() {
        engine_.setFileSentCallback([this](bool success, const std::string& error) {
            FileKind kind = FileKind::Stream;
            std::function<void(const std::string&)> failed;
            std::function<void(bool, const std::string&)> named;
            {
                std::lock_guard<std::mutex> lock(cb_mutex_);
                if (!file_kinds_.empty()) {
                    kind = file_kinds_.front();
                    file_kinds_.pop_front();
                }
                failed = send_failed_cb_;
                named = named_file_cb_;
            }
            if (kind == FileKind::Named) {
                if (named) named(success, error);
            } else if (!success && failed) {
                failed(error.empty() ? "file unit not delivered" : error);
            }
        });
        engine_.setMessageTxStatusCallback(
            [this](const protocol::Connection::MessageTxStatusEvent& event) {
                using Status = protocol::Connection::MessageTxStatus;
                if (event.status == Status::SUBMITTED) return;
                std::function<void(const std::string&)> failed;
                std::function<void(bool, const std::string&)> text;
                {
                    std::lock_guard<std::mutex> lock(cb_mutex_);
                    failed = send_failed_cb_;
                    text = text_status_cb_;
                }
                if (event.binary) {
                    if (event.status == Status::FAILED && failed) failed("block not delivered");
                } else if (text) {
                    text(event.status == Status::DELIVERED, event.text);
                }
            });
    }

    protocol::ProtocolEngine& engine_;
    std::mutex cb_mutex_;
    std::deque<FileKind> file_kinds_;
    std::function<void(const std::string&)> send_failed_cb_;
    std::function<void(bool, const std::string&)> text_status_cb_;
    std::function<void(bool, const std::string&)> named_file_cb_;
};

class TNCServerEventSink final : public TNCBridgeEventSink {
public:
    explicit TNCServerEventSink(TNCServer& server)
        : server_(server) {}

    void postModemConnected(const std::string& src, const std::string& dst, int bw) override {
        server_.postModemConnected(src, dst, bw);
    }

    void postModemDisconnected() override {
        server_.postModemDisconnected();
    }

    void postModemPTT(bool on) override {
        server_.postModemPTT(on);
    }

    void postModemDataReceived(std::vector<uint8_t> bytes) override {
        server_.postModemDataReceived(std::move(bytes));
    }

    void postModemBufferLevel(int bytes) override {
        server_.postModemBufferLevel(bytes);
    }

    void postModemSNR(float db) override {
        server_.postModemSNR(db);
    }

    void postModemBitrate(int bps) override {
        server_.postModemBitrate(bps);
    }

    void postModemIncomingCall(std::string peer) override {
        server_.postModemIncomingCall(std::move(peer));
    }

    void postModemNotice(std::string line) override {
        server_.postModemNotice(std::move(line));
    }

    void postModemMonitor(std::string line) override {
        server_.postModemMonitor(std::move(line));
    }

private:
    TNCServer& server_;
};

int clampSizeToInt(size_t value) {
    if (value > static_cast<size_t>(std::numeric_limits<int>::max())) {
        return std::numeric_limits<int>::max();
    }
    return static_cast<int>(value);
}

} // namespace

TNCBridge::TNCBridge(protocol::ProtocolEngine& engine, gui::AudioEngine& audio)
    : owned_engine_(std::make_unique<RealProtocolEnginePort>(engine)),
      engine_(*owned_engine_),
      audio_(audio) {
    applyListen(false);
}

TNCBridge::TNCBridge(ProtocolEnginePort& engine, gui::AudioEngine& audio)
    : engine_(engine),
      audio_(audio) {
    applyListen(false);
}

// A TNC takes calls only after its host says LISTEN ON (TNCSession starts not listening). The
// engine defaults to auto-accept and answering calls, as the GUI wants: without this, a TNC whose
// host never said LISTEN ON would key up for every CONNECT it hears and accept a call the host is
// never told about (BUG-TNC-ANSWERS-WHILE-NOT-LISTENING).
void TNCBridge::applyListen(bool on) {
    engine_.setAutoAccept(on);
    engine_.setAnswerCalls(on);
    if (!on) {
        engine_.dropParkedCall();  // a call parked under LISTEN ASK is not answered once OFF
    }
}

TNCBridge::~TNCBridge() {
    stop();
}

void TNCBridge::attachServer(TNCServer* server) {
    std::shared_ptr<TNCBridgeEventSink> next;
    if (server) {
        next = std::make_shared<TNCServerEventSink>(*server);
    }
    std::lock_guard<std::mutex> lock(event_sink_mutex_);
    event_sink_ = std::move(next);
}

void TNCBridge::attachEventSink(TNCBridgeEventSink* sink) {
    // External ownership: wrap in shared_ptr with a no-op deleter so
    // the bridge doesn't destroy state it doesn't own. Concurrent
    // readers that copied the previous shared_ptr keep that sink
    // alive (or the no-op-deleter wrapper) until they're done.
    std::shared_ptr<TNCBridgeEventSink> next;
    if (sink) {
        next = std::shared_ptr<TNCBridgeEventSink>(sink, [](TNCBridgeEventSink*) {});
    }
    std::lock_guard<std::mutex> lock(event_sink_mutex_);
    event_sink_ = std::move(next);
}

std::shared_ptr<TNCBridgeEventSink> TNCBridge::snapshotEventSink() const {
    std::lock_guard<std::mutex> lock(event_sink_mutex_);
    return event_sink_;
}

void TNCBridge::setConnectionChangedCallback(ConnectionChangedCallback cb) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    connection_changed_cb_ = std::move(cb);
}

void TNCBridge::setPreferredWaveformChangedCallback(PreferredWaveformChangedCallback cb) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    preferred_waveform_changed_cb_ = std::move(cb);
}

void TNCBridge::setPttChangedCallback(PttChangedCallback cb) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    ptt_changed_cb_ = std::move(cb);
}

void TNCBridge::setLocalCallChangedCallback(LocalCallChangedCallback cb) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    local_call_changed_cb_ = std::move(cb);
}

void TNCBridge::notifyLocalCallChanged(const std::string& call) {
    LocalCallChangedCallback cb;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        cb = local_call_changed_cb_;
    }
    if (cb) {
        cb(call);
    }
}

void TNCBridge::setMyCall(const std::vector<std::string>& calls) {
    if (calls.empty()) {
        return;
    }

    const std::string primary = protocol::sanitizeCallsign(calls.front());
    if (primary.empty()) {
        return;
    }

    engine_.setLocalCallsign(primary);

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        local_call_ = primary;
    }
    notifyLocalCallChanged(primary);
    state_.store(State::READY, std::memory_order_release);
}

void TNCBridge::setBandwidth(int hz) {
    const protocol::WaveformMode mode = waveformForBandwidth(hz);

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        requested_bw_ = hz;
    }

    engine_.setPreferredMode(mode);

    PreferredWaveformChangedCallback cb;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        cb = preferred_waveform_changed_cb_;
    }
    if (cb) {
        cb(mode);
    }
}

void TNCBridge::setListen(bool on) {
    if (on && monitoring()) {
        LOG_WARN("TNC", "LISTEN refused: the station is monitoring (MONITOR OFF first)");
        return;
    }
    applyListen(on);
    state_.store(on ? State::LISTENING : State::READY, std::memory_order_release);
}

// LISTEN ASK: the station answers probes (a caller finds it) but parks every CONNECT for the host,
// which answers it with ACCEPT / REJECT (Connection::acceptCall / rejectCall).
bool TNCBridge::setListenAsk() {
    if (monitoring()) {
        return false;
    }
    engine_.setAutoAccept(false);
    engine_.setAnswerCalls(true);
    state_.store(State::LISTENING, std::memory_order_release);
    return true;
}

bool TNCBridge::acceptCall() {
    return engine_.acceptCall();
}

bool TNCBridge::rejectCall() {
    return engine_.rejectCall();
}

void TNCBridge::startConnect(const std::string& src, const std::string& dst) {
    const std::string local = protocol::sanitizeCallsign(src);
    const std::string remote = protocol::sanitizeCallsign(dst);
    if (local.empty() || remote.empty()) {
        return;
    }
    if (monitoring()) {
        // The session refuses CONNECT while monitoring; a caller that gets here anyway is told the
        // call is over at once.
        LOG_WARN("TNC", "CONNECT refused: the station is monitoring");
        if (auto sink = snapshotEventSink()) {
            sink->postModemDisconnected();
        }
        return;
    }

    engine_.setLocalCallsign(local);
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        local_call_ = local;
        remote_call_ = remote;
    }
    notifyLocalCallChanged(local);

    // A new call during the re-ACK grace after the peer hung up: the host was told DISCONNECTED
    // already, so the call ends the grace (quietly - the state is READY) and goes out at once. The
    // only cost is to a peer whose ACK faded: it retries its DISCONNECT and gives up on its own.
    if (engine_.peerClosedGraceActive()) {
        // Drop a queued DISCONNECT-ACK copy with it: left in the TX queue, it delays the CONNECT by
        // its own airtime, the peer's reply then meets this station's transmit-to-receive edge and
        // its first chirp is lost - every quick redial takes a 20 s retry (35 s connects instead of
        // 15 s, measured with the PING the CONNECT replaced).
        audio_.clearTxQueue();
        {
            std::lock_guard<std::mutex> lock(ptt_mutex_);
            postPTT(false);
            ptt_tail_ms_ = 0;
        }
        engine_.abortSession();
    }
    state_.store(State::CONNECTING, std::memory_order_release);
    if (!engine_.connect(remote)) {
        state_.store(State::READY, std::memory_order_release);
        if (auto sink = snapshotEventSink()) {
            sink->postModemDisconnected();
        }
    }
}

void TNCBridge::disconnect() {
    if (engine_.peerClosedGraceActive()) {
        // The peer already closed and the host was told: nothing to send, end the grace quietly.
        engine_.abortSession();
        state_.store(State::READY, std::memory_order_release);
        return;
    }
    state_.store(State::DISCONNECTING, std::memory_order_release);
    engine_.disconnect();
}

void TNCBridge::abort() {
    // Unkey first: the queued audio is dropped, so nothing is left to transmit.
    audio_.clearTxQueue();
    {
        std::lock_guard<std::mutex> lock(ptt_mutex_);
        postPTT(false);
        ptt_tail_ms_ = 0;
    }
    // A hard abort, not disconnect(): disconnect() from CONNECTED starts the DISCONNECT handshake
    // (seconds of retries), during which a new CONNECT is refused (GitHub #38).
    engine_.abortSession();
    state_.store(State::READY, std::memory_order_release);
}

void TNCBridge::cancelCall() {
    // Unkey as abort() does: the CONNECT still queued is dropped, on a real sound card cut short.
    audio_.clearTxQueue();
    {
        std::lock_guard<std::mutex> lock(ptt_mutex_);
        postPTT(false);
        ptt_tail_ms_ = 0;
    }
    // Then the call's cancel, not the hard abort: DISCONNECTED now (a new CONNECT is accepted at
    // once, GitHub #38), and if a CONNECT of the call reached the air, the target that may have
    // answered it hears one DISCONNECT once the channel clears (INV-CALL-CANCEL-001).
    engine_.disconnect();
    state_.store(State::READY, std::memory_order_release);
}

bool TNCBridge::sendBinary(const std::vector<uint8_t>& bytes) {
    if (bytes.empty()) {
        // Nothing to send is a no-op success — the caller has nothing
        // to retry. Distinguishes from engine refusal of real bytes.
        return true;
    }
    return engine_.sendBinary(bytes);
}

bool TNCBridge::sendFile(const std::string& path) {
    return engine_.sendFile(path);
}

int TNCBridge::sendMessage(const std::string& text) {
    if (text.empty()) return 0;
    int id = 0;
    {
        std::lock_guard<std::mutex> lock(ext_mutex_);
        id = next_message_id_++;
        if (next_message_id_ <= 0) next_message_id_ = 1;
        pending_messages_.emplace_back(id, text);
    }
    if (engine_.sendMessage(text)) return id;
    // The session can end on the decode thread while the engine call waits for the protocol
    // mutex: failPendingExtensions has then taken the entry already (audit 2026-12-08).
    std::lock_guard<std::mutex> lock(ext_mutex_);
    for (auto it = pending_messages_.begin(); it != pending_messages_.end(); ++it) {
        if (it->first == id) {
            pending_messages_.erase(it);
            break;
        }
    }
    return 0;
}

bool TNCBridge::sendNamedFile(const std::string& path) {
    const std::string name = std::filesystem::path(path).filename().string();
    {
        std::lock_guard<std::mutex> lock(ext_mutex_);
        pending_named_files_.push_back(name);
    }
    if (engine_.sendNamedFile(path)) return true;
    // As in sendMessage: a session end in between has taken the entry already (only the host's
    // thread pushes, so a non-empty list still ends with ours).
    std::lock_guard<std::mutex> lock(ext_mutex_);
    if (!pending_named_files_.empty()) pending_named_files_.pop_back();
    return false;
}

void TNCBridge::setUserReceiveDirectory(const std::string& dir) {
    std::lock_guard<std::mutex> lock(ext_mutex_);
    user_receive_dir_ = dir;
}

void TNCBridge::setMonitorHandler(MonitorHandler handler) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    monitor_handler_ = std::move(handler);
}

void TNCBridge::setMonitorSaveHandler(MonitorSaveHandler handler) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    monitor_save_handler_ = std::move(handler);
}

bool TNCBridge::setMonitorSaveDirectory(const std::string& dir) {
    MonitorSaveHandler handler;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        handler = monitor_save_handler_;
    }
    if (!handler) return dir.empty();  // no monitor: OFF is already true, a directory is refused
    return handler(dir);
}

bool TNCBridge::setMonitor(bool on) {
    if (on == monitoring()) {
        return true;
    }
    MonitorHandler handler;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        handler = monitor_handler_;
    }
    if (on) {
        if (engine_.peerClosedGraceActive()) {
            // The peer hung up and the host was told: end the re-ACK grace quietly, as a new CONNECT
            // does - the monitor never transmits.
            engine_.abortSession();
        }
        if (engine_.getState() != protocol::ConnectionState::DISCONNECTED) {
            LOG_WARN("TNC", "MONITOR ON refused: a session or call is in progress");
            return false;
        }
        applyListen(false);
        monitoring_.store(true, std::memory_order_release);
        // Nothing may stay keyed or queued: the station is a receiver now.
        audio_.clearTxQueue();
        {
            std::lock_guard<std::mutex> lock(ptt_mutex_);
            postPTT(false);
            ptt_tail_ms_ = 0;
        }
        if (handler && !handler(true)) {
            monitoring_.store(false, std::memory_order_release);
            LOG_WARN("TNC", "MONITOR ON refused: the station has no monitor receiver");
            return false;
        }
        state_.store(State::READY, std::memory_order_release);
        LOG_INFO("TNC", "MONITOR ON: listening to every station, answering none, never transmitting");
        return true;
    }
    if (handler) {
        handler(false);
    }
    monitoring_.store(false, std::memory_order_release);
    LOG_INFO("TNC", "MONITOR OFF");
    return true;
}

void TNCBridge::postMonitor(std::string line) {
    if (auto sink = snapshotEventSink()) {
        sink->postModemMonitor(std::move(line));
    }
}

void TNCBridge::postNotice(std::string line) {
    if (auto sink = snapshotEventSink()) {
        sink->postModemNotice(std::move(line));
    }
}

namespace {
// One command-port line: a CR or LF inside the text would end the line early.
std::string singleLine(std::string text) {
    for (char& c : text) {
        if (c == '\r' || c == '\n') c = ' ';
    }
    return text;
}
}  // namespace

void TNCBridge::onMessageReceived(const std::string& from, const std::string& text) {
    {
        std::lock_guard<std::mutex> lock(ext_mutex_);
        suppress_data_text_ = text;  // the engine hands the same bytes to the data callback next
    }
    // The command port is this message's only way to the host: its line breaks become spaces (one
    // line), the rest of it is escaped like every notice (TNCSession::onModemNotice); the sender's
    // name in the callsign alphabet (INV-OFFAIR-001).
    postNotice("MSG RECEIVED " + (from.empty() ? std::string("?") : displaySafeCallsign(from)) + " " +
               singleLine(text));
}

void TNCBridge::onTextMessageStatus(bool delivered, const std::string& text) {
    int id = 0;
    {
        std::lock_guard<std::mutex> lock(ext_mutex_);
        for (auto it = pending_messages_.begin(); it != pending_messages_.end(); ++it) {
            if (it->second == text) {
                id = it->first;
                pending_messages_.erase(it);
                break;
            }
        }
    }
    if (id > 0) {
        postNotice(std::string(delivered ? "MSG DELIVERED " : "MSG FAILED ") + std::to_string(id));
    }
}

void TNCBridge::onNamedFileSent(bool success, const std::string& error) {
    std::string name;
    {
        std::lock_guard<std::mutex> lock(ext_mutex_);
        if (!pending_named_files_.empty()) {
            name = pending_named_files_.front();
            pending_named_files_.pop_front();
        }
    }
    if (success) {
        postNotice("FILE SENT " + name);
    } else {
        LOG_WARN("TNC", "named file %s not delivered: %s", name.c_str(), error.c_str());
        postNotice("FILE FAILED " + name);
    }
}

// The session ended: what is still pending was never confirmed delivered.
void TNCBridge::failPendingExtensions() {
    std::deque<std::pair<int, std::string>> messages;
    std::deque<std::string> files;
    {
        std::lock_guard<std::mutex> lock(ext_mutex_);
        messages.swap(pending_messages_);
        files.swap(pending_named_files_);
        suppress_data_text_.clear();
    }
    for (const auto& m : messages) postNotice("MSG FAILED " + std::to_string(m.first));
    for (const auto& f : files) postNotice("FILE FAILED " + f);
}

int TNCBridge::getTxBackloggBytes() const {
    return getTxBacklogBytes();
}

int TNCBridge::getTxBacklogBytes() const {
    return clampSizeToInt(engine_.getTxBacklogBytes());
}

int TNCBridge::getCurrentSNR_db() const {
    // The channel SNR (INV-SNR-SCALE-001): in a session the value SN last carried, else the last
    // frame heard, else 0 (nothing measured: until 2026-12-11 the protocol's scalar answered, a
    // routed reading off the dial or the 15 dB seed of a station that had heard nothing).
    int tenths = operator_snr_tenths_.load(std::memory_order_acquire);
    if (tenths == kNoOperatorSnr) tenths = heard_snr_tenths_.load(std::memory_order_acquire);
    if (tenths == kNoOperatorSnr) return 0;
    return static_cast<int>(std::lround(tenths / 10.0));
}

void TNCBridge::noteHeardChannelSnr(float db) {
    if (!std::isfinite(db)) return;
    heard_snr_tenths_.store(static_cast<int>(std::lround(db * 10.0f)), std::memory_order_release);
}

int TNCBridge::getCurrentBitrate_bps() const {
    const int session = session_rate_bps_.load(std::memory_order_acquire);
    return session > 0 ? session : bitrateEstimate(engine_.getNegotiatedMode());
}

void TNCBridge::reportOperatorSnr(float db) {
    if (!std::isfinite(db)) {
        return;
    }
    // Outside a session the reading is not the link's: neither reported nor kept.
    if (state_.load(std::memory_order_acquire) != State::CONNECTED) {
        return;
    }
    // One line per change at SN's resolution (0.1 dB), the way BITRATE reports a rung change.
    const int tenths = static_cast<int>(std::lround(db * 10.0f));
    if (operator_snr_tenths_.exchange(tenths, std::memory_order_acq_rel) == tenths) {
        return;
    }
    if (auto sink = snapshotEventSink()) {
        sink->postModemSNR(static_cast<float>(tenths) / 10.0f);
    }
}

void TNCBridge::reportSessionDataRate(int bps) {
    if (bps <= 0 || session_rate_bps_.exchange(bps, std::memory_order_acq_rel) == bps) {
        return;
    }
    // Before CONNECTED the rate rides the CONNECTED report; after it, a change is its own BITRATE.
    if (state_.load(std::memory_order_acquire) != State::CONNECTED) {
        return;
    }
    if (auto sink = snapshotEventSink()) {
        sink->postModemBitrate(bps);
    }
}

State TNCBridge::getState() const {
    return state_.load(std::memory_order_acquire);
}

ModemStats TNCBridge::getStats() const {
    ModemStats out;
    const protocol::ConnectionStats stats = engine_.getStats();
    out.frames_sent = stats.arq.frames_sent;
    out.frames_received = stats.arq.frames_received;
    out.retransmissions = stats.arq.retransmissions;
    out.timeouts = stats.arq.timeouts;
    out.failed = stats.arq.failed;
    out.out_of_order = stats.arq.out_of_order;
    out.code_rate = codeRateToString(engine_.getDataCodeRate());
    out.modulation = modulationToString(engine_.getDataModulation());
    out.waveform = protocol::waveformModeToString(engine_.getNegotiatedMode());
    out.snr_db = getCurrentSNR_db();
    out.snr_source =
        operator_snr_tenths_.load(std::memory_order_acquire) != kNoOperatorSnr ? "channel_session"
        : heard_snr_tenths_.load(std::memory_order_acquire) != kNoOperatorSnr  ? "channel_heard"
                                                                               : "none";
    out.bitrate_bps = getCurrentBitrate_bps();
    out.tx_backlog_bytes = getTxBacklogBytes();
    return out;
}

void TNCBridge::start() {
    if (started_.exchange(true, std::memory_order_acq_rel)) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        local_call_ = engine_.getLocalCallsign();
        remote_call_ = engine_.getRemoteCallsign();
    }
    state_.store(toTNCState(engine_.getState()), std::memory_order_release);
    wirePECallbacks();
    tick(0);
}

void TNCBridge::stop() {
    if (!started_.exchange(false, std::memory_order_acq_rel)) {
        return;
    }

    clearPECallbacks();
    {
        std::lock_guard<std::mutex> lock(ptt_mutex_);
        postPTT(false);
        ptt_tail_ms_ = 0;
    }
}

void TNCBridge::tick(uint32_t elapsed_ms) {
    if (!started_.load(std::memory_order_acquire)) {
        return;
    }
    // Stuck-transmitter guard: queued audio that stops draining (the output device stalled) would
    // hold PTT keyed forever - a host keying a real radio from PTT ON/OFF leaves the transmitter
    // on (GitHub #38: PTT ON, three connect retries, no PTT OFF). A playing device drains its
    // queue continuously; one that has not consumed a sample for kTxStallMs (about 3x the largest
    // device buffer the engine allows, 16384 samples = 341 ms) is not playing. Drop the audio and
    // let the PTT tail unkey.
    const size_t queued = audio_.getTxQueueSize();
    if (queued == 0 || queued < tx_queue_last_size_) {
        tx_queue_stall_ms_ = 0;
    } else {
        tx_queue_stall_ms_ += elapsed_ms;
        if (tx_queue_stall_ms_ >= kTxStallMs) {
            LOG_ERROR("TNC", "TX audio stalled: %zu samples queued, none played for %u ms; dropping "
                             "the queue and unkeying", queued, tx_queue_stall_ms_);
            audio_.clearTxQueue();
            tx_queue_stall_ms_ = 0;
        }
    }
    tx_queue_last_size_ = audio_.getTxQueueSize();
    if (monitoring() && !audio_.isTxQueueEmpty()) {
        // A monitor never transmits: the host binary's TX path refuses while monitoring; audio
        // that got into the queue anyway is dropped before it can key the radio.
        LOG_ERROR("TNC", "TX audio queued while monitoring (%zu samples): dropped, not keyed",
                  audio_.getTxQueueSize());
        audio_.clearTxQueue();
        tx_queue_last_size_ = 0;
    }
    // Keyed until the last sample is on the air, then the PTT tail (INV-TX-AIR-END-001).
    onAudioQueueState(!audio_.isTxPlayedOut(), elapsed_ms);

    if (failed_receive_disconnect_.exchange(false, std::memory_order_acq_rel) &&
        engine_.getState() == protocol::ConnectionState::CONNECTED) {
        disconnect();
    }

    // Pat / Winlink need periodic BUFFER N updates to know when their
    // outbound data has finished transmitting. Poll the engine's TX
    // backlog and forward any change. TNCSession rate-limits non-zero
    // BUFFER N emissions to once per kBufferEmitIntervalMs (1 s) so a
    // long send doesn't flood the cmd port; BUFFER 0 transitions
    // bypass the rate limit so Pat's Flush() unblocks immediately.
    const int backlog = clampSizeToInt(engine_.getTxBacklogBytes());
    if (backlog != last_reported_backlog_) {
        last_reported_backlog_ = backlog;
        if (auto sink = snapshotEventSink()) {
            sink->postModemBufferLevel(backlog);
        }
    }
}

void TNCBridge::wirePECallbacks() {
    engine_.setConnectionChangedCallback([this](protocol::ConnectionState state, const std::string& info) {
        onConnectionChanged(state, info);
    });
    engine_.setDataReceivedCallback([this](const ultra::Bytes& bytes, bool more_data) {
        onDataReceived(bytes, more_data);
    });
    engine_.setFileReceivedCallback(
        [this](const std::string& path, bool success, const std::string& error) {
            onFileReceived(path, success, error);
        });
    engine_.setIncomingCallCallback([this](const std::string& peer) {
        onIncomingCall(peer);
    });
    engine_.setPeerClosedCallback([this]() { onPeerClosed(); });
    engine_.setSendFailedCallback([this](const std::string& what) { onSendFailed(what); });
    engine_.setMessageReceivedCallback(
        [this](const std::string& from, const std::string& text) { onMessageReceived(from, text); });
    engine_.setTextMessageStatusCallback(
        [this](bool delivered, const std::string& text) { onTextMessageStatus(delivered, text); });
    engine_.setNamedFileSentCallback(
        [this](bool success, const std::string& error) { onNamedFileSent(success, error); });
}

void TNCBridge::clearPECallbacks() {
    engine_.setConnectionChangedCallback({});
    engine_.setDataReceivedCallback({});
    engine_.setFileReceivedCallback({});
    engine_.setIncomingCallCallback({});
    engine_.setPeerClosedCallback({});
    engine_.setSendFailedCallback({});
    engine_.setMessageReceivedCallback({});
    engine_.setTextMessageStatusCallback({});
    engine_.setNamedFileSentCallback({});
}

void TNCBridge::onConnectionChanged(protocol::ConnectionState state, const std::string& info) {
    const State tnc_state = toTNCState(state);
    const State previous = state_.exchange(tnc_state, std::memory_order_acq_rel);

    std::string local;
    std::string remote;
    int bw = 2300;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        local = local_call_;
        if (state == protocol::ConnectionState::CONNECTED) {
            remote_call_ = info;
        } else if (state == protocol::ConnectionState::CONNECTING) {
            remote_call_ = info;
        }
        remote = remote_call_;
        bw = requested_bw_;
        if (state == protocol::ConnectionState::DISCONNECTED) {
            inbound_pending_ = false;
            session_rate_bps_.store(0, std::memory_order_release);
            operator_snr_tenths_.store(kNoOperatorSnr, std::memory_order_release);
        }
    }
    // Inbound = we didn't initiate. Detect this from the prior TNC state:
    // a CONNECTING previous means we issued startConnect (outbound). Anything
    // else (LISTENING / READY / IDLE) is the peer dialing us. The
    // on_incoming_call_ callback only fires when auto_accept is OFF, but
    // host drivers that always set auto_accept=true field the inbound case
    // via the CONNECTED line itself, so we can't rely on that signal.
    // The protocol's own role when it reports one: in a call collision the station that placed a
    // call can end up answering the peer's CONNECT, and both hosts would then claim to be the caller
    // (BUG-SIMULTANEOUS-CALL-LOCKSTEP). The prior-state inference remains the fallback.
    const int role = engine_.connectedAsInitiator();
    const bool inbound = (role >= 0) ? (role == 0) : (previous != State::CONNECTING);

    if (state == protocol::ConnectionState::CONNECTED && previous != State::CONNECTED) {
        if (remote.empty()) {
            remote = info;
        }
        // CONNECTED line must always be "<initiator> <responder> <bw>".
        // When the peer called us (inbound), they are the initiator.
        // Otherwise we initiated, so we are first.
        // The peer's callsign came off the air: shown in the callsign alphabet (INV-OFFAIR-001).
        const std::string remote_shown = displaySafeCallsign(remote);
        const std::string& initiator = inbound ? remote_shown : local;
        const std::string& responder = inbound ? local : remote_shown;
        if (auto sink = snapshotEventSink()) {
            sink->postModemConnected(initiator, responder, bw);
            // The negotiated rung's rate when the protocol already reported it, else the
            // bandwidth's nominal rate (the next data-mode report replaces it).
            const int session = session_rate_bps_.load(std::memory_order_acquire);
            sink->postModemBitrate(session > 0 ? session : nominalBitrateForBandwidth(bw));
        }
    } else if (state == protocol::ConnectionState::DISCONNECTED && previous != State::IDLE &&
               previous != State::READY && previous != State::LISTENING) {
        failPendingExtensions();
        if (auto sink = snapshotEventSink()) {
            sink->postModemDisconnected();
        }
    }

    ConnectionChangedCallback cb;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        cb = connection_changed_cb_;
    }
    if (cb) {
        cb(state, info);
    }
}

void TNCBridge::onDataReceived(const ultra::Bytes& bytes, bool more_data) {
    (void)more_data;
    if (bytes.empty()) {
        return;
    }
    {
        // A text message reached the host as MSG RECEIVED; its raw copy is not data-port traffic.
        std::lock_guard<std::mutex> lock(ext_mutex_);
        if (!suppress_data_text_.empty() &&
            bytes.size() == suppress_data_text_.size() &&
            std::equal(bytes.begin(), bytes.end(), suppress_data_text_.begin())) {
            suppress_data_text_.clear();
            return;
        }
        suppress_data_text_.clear();
    }

    if (auto sink = snapshotEventSink()) {
        sink->postModemDataReceived(bytes);
    }
}

void TNCBridge::onFileReceived(const std::string& path, bool success,
                               const std::string& error) {
    if (!success) {
        // The host's byte stream now has a hole the far TNC believes it filled (its ARQ
        // acknowledged every frame): carrying on would hand the host corrupt or missing data
        // with no error. End the session - both hosts see DISCONNECTED and retry
        // (BUG-TNC-FAILED-BLOCK-SILENT). Not from here: this runs under the engine lock.
        LOG_ERROR("TNC", "received block failed (%s); ending the session so the hosts retry",
                  error.c_str());
        failed_receive_disconnect_.store(true, std::memory_order_release);
        return;
    }
    if (path.empty()) {
        return;
    }
    // A named file (SENDFILE from the far TNC, or the GUI's Send File): save it where the operator
    // asked and tell the host. A TNC's own data-port units are staged as ultra_tnc_tx_<call>_...;
    // everything else is a file somebody named.
    const std::string name = std::filesystem::path(path).filename().string();
    if (name.rfind("ultra_tnc_tx_", 0) != 0) {
        std::string dir;
        {
            std::lock_guard<std::mutex> lock(ext_mutex_);
            dir = user_receive_dir_;
        }
        std::error_code ec;
        std::string dest = path;
        if (!dir.empty()) {
            // Into the operator's directory through the station's own writer (INV-OFFAIR-001): a new
            // file (never an overwrite - an exists-then-rename could replace one), mode 0644,
            // quarantined; the staged copy goes once it is written.
            std::ifstream in(path, std::ios::binary);
            const ultra::Bytes data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            const bool read_ok = !in.bad();
            in.close();
            const protocol::OffAirFileWrite saved =
                read_ok ? protocol::writeOffAirFile(dir, name, data) : protocol::OffAirFileWrite{};
            if (saved.ok) {
                std::filesystem::remove(path, ec);
                dest = saved.path;
            } else {
                LOG_WARN("TNC", "received file kept at %s: not written to %s (%s)", path.c_str(),
                         dir.c_str(), read_ok ? saved.error.c_str() : "cannot read it");
            }
        }
        const auto bytes = std::filesystem::file_size(dest, ec);
        postNotice("FILE RECEIVED " + std::to_string(ec ? 0 : bytes) + " " + dest);
        return;
    }
    // Read the reconstructed transport unit (the wire bytes the far TNC staged for this
    // bulk flush) and hand it to the SAME sink streamed bytes use, so TNCSession decodes
    // (deflate/raw marker) and delivers it out the data port. Then drop the temp file —
    // the transfer is complete.
    std::vector<uint8_t> wire;
    {
        std::ifstream in(path, std::ios::binary | std::ios::ate);
        if (in.good()) {
            const std::streamoff size = in.tellg();
            in.seekg(0, std::ios::beg);
            if (size > 0) {
                wire.resize(static_cast<size_t>(size));
                in.read(reinterpret_cast<char*>(wire.data()), size);
            }
        }
    }
    std::error_code ec;
    std::filesystem::remove(path, ec);
    if (wire.empty()) {
        return;
    }
    if (auto sink = snapshotEventSink()) {
        sink->postModemDataReceived(std::move(wire));
    }
}

void TNCBridge::onIncomingCall(const std::string& peer) {
    // An empty name withdraws the parked call (Connection::IncomingCallCallback); it may follow the
    // CONNECTED of the session that answered it, whose peer must stay recorded.
    if (!peer.empty()) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        remote_call_ = peer;
        inbound_pending_ = true;
    }

    if (auto sink = snapshotEventSink()) {
        sink->postModemIncomingCall(peer);
    }
}

// The peer hung up (BUG-TNC-PEER-DISCONNECTED-LATE): its DISCONNECT arrived and was ACKed. The
// protocol stays on the air for its re-ACK grace (~24 s, in case the ACK fades), but for the host
// the session is over now - its peer's host was told at once. Runs under the engine lock: no
// engine calls here. READY first, so the protocol's own DISCONNECTED at the grace's end is not
// reported a second time (onConnectionChanged reports it only from a connected state).
void TNCBridge::onPeerClosed() {
    state_.store(State::READY, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        inbound_pending_ = false;
        session_rate_bps_.store(0, std::memory_order_release);
        operator_snr_tenths_.store(kNoOperatorSnr, std::memory_order_release);
    }
    if (auto sink = snapshotEventSink()) {
        sink->postModemDisconnected();
    }
}

// A piece of the host's byte stream will never reach the peer: the stream the peer's host gets
// would have a hole while this host saw its BUFFER fall as if delivered. End the session so both
// hosts retry (BUG-TNC-SEND-FAILURE-SILENT). Under the engine lock: the disconnect runs from tick().
void TNCBridge::onSendFailed(const std::string& what) {
    if (state_.load(std::memory_order_acquire) != State::CONNECTED) {
        return;  // the session is already over (records failed at teardown)
    }
    LOG_ERROR("TNC", "outbound data lost (%s); ending the session so the hosts retry", what.c_str());
    failed_receive_disconnect_.store(true, std::memory_order_release);
}

void TNCBridge::onAudioQueueState(bool active, uint32_t elapsed_ms) {
    // Compute the PTT transition decision under the tail-tracking mutex,
    // then release before invoking postPTT() — postPTT calls user
    // callbacks (hardware PTT serial I/O), which could be slow or
    // re-enter bridge state and deadlock if held under ptt_mutex_.
    enum class Action { None, On, Off };
    Action action = Action::None;
    {
        std::lock_guard<std::mutex> lock(ptt_mutex_);
        if (active) {
            ptt_tail_ms_ = 0;
            action = Action::On;
        } else if (!ptt_active_.load(std::memory_order_acquire)) {
            ptt_tail_ms_ = 0;
        } else {
            ptt_tail_ms_ = std::min<uint32_t>(ptt_tail_ms_ + elapsed_ms, kPttTailMs);
            if (ptt_tail_ms_ >= kPttTailMs) {
                ptt_tail_ms_ = 0;
                action = Action::Off;
            }
        }
    }
    if (action == Action::On) {
        postPTT(true);
    } else if (action == Action::Off) {
        postPTT(false);
    }
}

// BWxxx picks the occupied bandwidth, not a waveform. 500 Hz has one waveform family
// (OFDM_NARROW). A wideband session stays AUTO, as the GUI's default does: the responder picks
// MC-DPSK or OFDM_CHIRP from the measured SNR and the waveform follow moves it as the channel
// changes. Forcing OFDM_CHIRP for BW2300/BW2750 would connect a TNC session below the OFDM floor
// in OFDM, where it moves almost nothing until the follow crosses it to MC-DPSK
// (BUG-TNC-BW-FORCES-OFDM).
protocol::WaveformMode TNCBridge::waveformForBandwidth(int hz) {
    if (hz == 500) {
        return protocol::WaveformMode::OFDM_NARROW;
    }
    return protocol::WaveformMode::AUTO;
}

// The BITRATE line at CONNECTED: the nominal rate of the bandwidth's OFDM waveform. It is posted
// from the connection callback, which runs under the engine's mutex, so the negotiated mode
// cannot be read there (getCurrentBitrate_bps() reads it outside the callback).
int TNCBridge::nominalBitrateForBandwidth(int hz) {
    return bitrateEstimate(hz == 500 ? protocol::WaveformMode::OFDM_NARROW
                                     : protocol::WaveformMode::OFDM_CHIRP);
}

int TNCBridge::bitrateEstimate(protocol::WaveformMode mode) {
    return protocol::estimatedBitrateBpsForMode(mode);
}

State TNCBridge::toTNCState(protocol::ConnectionState state) {
    switch (state) {
    case protocol::ConnectionState::DISCONNECTED:
        return State::READY;
    case protocol::ConnectionState::CONNECTING:
        return State::CONNECTING;
    case protocol::ConnectionState::CONNECTED:
        return State::CONNECTED;
    case protocol::ConnectionState::DISCONNECTING:
        return State::DISCONNECTING;
    }
    return State::IDLE;
}

void TNCBridge::postPTT(bool on) {
    const bool previous = ptt_active_.exchange(on, std::memory_order_acq_rel);
    if (previous == on) {
        return;
    }

    if (auto sink = snapshotEventSink()) {
        sink->postModemPTT(on);
    }

    PttChangedCallback ptt_cb;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        ptt_cb = ptt_changed_cb_;
    }
    if (ptt_cb) {
        ptt_cb(on);
    }
}

} // namespace ultra::tnc
