#include "protocol_engine.hpp"
#include "protocol/engine_trace_codec.hpp"
#include "protocol/waveform_selection.hpp"
#include "ultra/env_registry.hpp"
#include "diagnostics/diagnostics_recorder.hpp"
#include "ultra/logging.hpp"
#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <utility>

namespace ultra {
namespace protocol {

namespace {

bool isDisconnectTeardownControlFrame(const Bytes& frame_data) {
    return v2::isDisconnectTeardownFrame(frame_data);
}

using trace::BodyWriter;
using trace::Kind;

Bytes configBody(trace::ConfigKey key, BodyWriter w = {}) {
    BodyWriter out;
    out.u8(static_cast<uint8_t>(key));
    Bytes body = out.take();
    const Bytes& value = w.data();
    body.insert(body.end(), value.begin(), value.end());
    return body;
}

}  // namespace

// ---- Engine trace (N2) ----

void ProtocolEngine::traceRecord(trace::Kind kind, const Bytes& body) const {
    if (trace::EngineTap* tap = tap_.load(std::memory_order_acquire)) tap->record(kind, body);
}

void ProtocolEngine::noteSlotLocked(trace::Kind slot, bool installed) {
    installed_slots_.set(static_cast<uint16_t>(slot) & 0xFF, installed);
    if (tracing()) {
        traceRecord(Kind::CallbackInstalled,
                    BodyWriter().u16(static_cast<uint16_t>(slot)).boolean(installed).take());
    }
}

bool ProtocolEngine::attachTrace(std::shared_ptr<trace::EngineTap> tap) {
    if (!tap) return false;
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tap_owner_) return false;
    tap_owner_ = std::move(tap);
    tap_.store(tap_owner_.get(), std::memory_order_release);
    // The switches the engine runs under; where files go (EnvClass::Path) is not one, and a path
    // names the machine it ran on.
    {
        std::string line;
        for (const auto& e : env::nonDefaultEnvironment()) {
            if (e.sw->cls == env::EnvClass::Path) continue;
            if (!line.empty()) line += ' ';
            line += std::string(e.sw->name) + "=" + e.value;
        }
        traceRecord(Kind::Environment, BodyWriter().str(line).take());
    }
    {
        BodyWriter w;
        trace::encodeConnectionConfig(w, connection_.config());
        traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::EngineConfig, std::move(w)));
    }
    for (size_t slot = 0; slot < installed_slots_.size(); ++slot) {
        if (installed_slots_.test(slot)) {
            traceRecord(Kind::CallbackInstalled,
                        BodyWriter().u16(static_cast<uint16_t>(slot)).boolean(true).take());
        }
    }
    installSteadyClockLocked();
    installLockFreeHooksLocked();
    return true;
}

void ProtocolEngine::setSteadyClock(Connection::SteadyClockFn clock) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    steady_clock_base_ = std::move(clock);
    installSteadyClockLocked();
}

// Every reading of the steady clock (Connection::steadyNow) is an input to the engine: traced, it
// is recorded, over whichever clock runs (the real one, or a replay's).
void ProtocolEngine::installSteadyClockLocked() {
    if (!tracing()) {
        connection_.setSteadyClock(steady_clock_base_);
        return;
    }
    connection_.setSteadyClock([this] {
        const auto now = steady_clock_base_ ? steady_clock_base_() : std::chrono::steady_clock::now();
        traceRecord(Kind::QuerySteadyClock,
                    BodyWriter().u64(static_cast<uint64_t>(std::chrono::duration_cast<
                        std::chrono::nanoseconds>(now.time_since_epoch()).count())).take());
        return now;
    });
}

ProtocolEngine::ProtocolEngine(const ConnectionConfig& config)
    : connection_(config)
{
    // Wire up Connection callbacks
    connection_.setTransmitInfoCallback([this](const Bytes& data,
                                               bool expect_full_ofdm_anchor_after_tx) {
        handleTxFrame(data, expect_full_ofdm_anchor_after_tx);
    });

    connection_.setConnectedCallback([this]() {
        // Published before the callback: a frontend reads it from inside this callback, where the
        // engine mutex is held (connectedAsInitiator() takes no lock).
        connected_as_initiator_.store(connection_.isInitiator() ? 1 : 0,
                                      std::memory_order_release);
        notifyConnectionChanged(ConnectionState::CONNECTED, connection_.getRemoteCallsign());
    });

    connection_.setDisconnectedCallback([this](const std::string& reason) {
        const auto stats = connection_.getStats();
        char fields[384];
        std::snprintf(fields, sizeof(fields),
                      "{\"connected_time_ms\":%u,\"connects_failed\":%d,"
                      "\"disconnects\":%d,\"arq_frames_sent\":%d,"
                      "\"arq_frames_received\":%d,\"arq_retransmissions\":%d,"
                      "\"arq_timeouts\":%d,\"arq_failed\":%d}",
                      stats.connected_time_ms,
                      stats.connects_failed,
                      stats.disconnects,
                      stats.arq.frames_sent,
                      stats.arq.frames_received,
                      stats.arq.retransmissions,
                      stats.arq.timeouts,
                      stats.arq.failed);
        ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
            "protocol", "session.stats", fields);
        notifyConnectionChanged(ConnectionState::DISCONNECTED, reason);
    });

    connection_.setMessageReceivedCallback([this](const std::string& text) {
        if (tracing()) {
            traceRecord(Kind::OutContentMessage,
                        BodyWriter().u32(static_cast<uint32_t>(text.size())).take());
        }
        PendingCallbackEvent event;
        event.type = PendingCallbackEvent::Type::MESSAGE_RECEIVED;
        event.message.from = connection_.getRemoteCallsign();
        event.message.text = text;
        pending_callback_events_.push_back(std::move(event));
    });

    connection_.setMessageTxStatusCallback([this](const Connection::MessageTxStatusEvent& event) {
        if (tracing()) {
            traceRecord(Kind::OutMessageTxStatus,
                        BodyWriter()
                            .u8(static_cast<uint8_t>(event.status))
                            .u16(event.first_seq)
                            .u16(event.last_seq)
                            .boolean(event.sequence_valid)
                            .u32(static_cast<uint32_t>(event.text.size()))
                            .boolean(event.binary)
                            .take());
        }
        PendingCallbackEvent pending;
        pending.type = PendingCallbackEvent::Type::MESSAGE_TX_STATUS;
        pending.tx_status = event;
        pending_callback_events_.push_back(std::move(pending));
    });

    connection_.setDataReceivedCallback([this](const Bytes& data, bool more_data) {
        if (tracing()) {
            traceRecord(Kind::OutContentData,
                        BodyWriter().u32(static_cast<uint32_t>(data.size())).boolean(more_data).take());
        }
        PendingCallbackEvent event;
        event.type = PendingCallbackEvent::Type::DATA_RECEIVED;
        event.data.data = data;
        event.data.more_data = more_data;
        pending_callback_events_.push_back(std::move(event));
    });

    connection_.setIncomingCallCallback([this](const std::string& from) {
        if (tracing()) traceRecord(Kind::OutIncomingCall, BodyWriter().boolean(!from.empty()).take());
        if (on_incoming_call_) {
            on_incoming_call_(from);
        }
    });

    connection_.setPeerClosedCallback([this]() {
        if (tracing()) traceRecord(Kind::OutPeerClosed);
        if (on_peer_closed_) {
            on_peer_closed_();
        }
    });

    connection_.setLocalCloseCallback([this]() {
        if (tracing()) traceRecord(Kind::OutLocalClose);
        if (on_local_close_) {
            on_local_close_();
        }
    });

    // Forward internal state changes
    connection_.setStateChangedCallback([this](ConnectionState state, const std::string& info) {
        notifyConnectionChanged(state, info);
    });

    // This internal edge must exist even when a frontend does not subscribe to
    // teardown notifications. A response generated earlier in the same modem RX
    // callback can be sitting in tx_queue_ when a later concatenated DISCONNECT
    // activates the close quarantine. Purge that stale response before tick()
    // hands anything to the physical frontend.
    connection_.setDisconnectTeardownCallback([this](bool active) {
        if (tracing()) traceRecord(Kind::OutTeardown, BodyWriter().boolean(active).take());
        if (active) {
            tx_queue_.erase(
                std::remove_if(tx_queue_.begin(), tx_queue_.end(),
                               [](const PendingTxFrame& pending) {
                                   return !isDisconnectTeardownControlFrame(pending.data);
                               }),
                tx_queue_.end());
        }
        if (on_disconnect_teardown_) {
            on_disconnect_teardown_(active);
        }
    });
}

void ProtocolEngine::setLocalCallsign(const std::string& call) {
#ifdef _WIN32
    // Win10 startup hardening: avoid std::mutex path in early GUI bring-up.
    // Called from UI thread during app construction.
    connection_.setLocalCallsign(call);
#else
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setLocalCallsign(call);
#endif
    if (tracing()) {
        traceRecord(Kind::ConfigSet,
                    configBody(trace::ConfigKey::LocalCallsign, std::move(BodyWriter().str(call))));
    }
}

std::string ProtocolEngine::getLocalCallsign() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getLocalCallsign();
}

void ProtocolEngine::setAutoAccept(bool auto_accept) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) {
        traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::AutoAccept,
                                                std::move(BodyWriter().boolean(auto_accept))));
    }
    connection_.setAutoAccept(auto_accept);
}

void ProtocolEngine::setAnswerCalls(bool answer) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) {
        traceRecord(Kind::ConfigSet,
                    configBody(trace::ConfigKey::AnswerCalls, std::move(BodyWriter().boolean(answer))));
    }
    connection_.setAnswerCalls(answer);
}

bool ProtocolEngine::getAutoAccept() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getAutoAccept();
}

void ProtocolEngine::setTxDataCallback(TxDataCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    on_tx_data_ = std::move(cb);
}

void ProtocolEngine::setMessageReceivedCallback(MessageReceivedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    on_message_received_ = std::move(cb);
}

void ProtocolEngine::setMessageTxStatusCallback(MessageTxStatusCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    on_message_tx_status_ = std::move(cb);
}

void ProtocolEngine::setConnectionChangedCallback(ConnectionChangedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    on_connection_changed_ = std::move(cb);
}

void ProtocolEngine::setStationConnectionChangedCallback(ConnectionChangedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    on_station_connection_changed_ = std::move(cb);
}

void ProtocolEngine::notifyConnectionChanged(ConnectionState state, const std::string& info) {
    if (tracing()) {
        traceRecord(Kind::OutConnectionChanged,
                    BodyWriter().u8(static_cast<uint8_t>(state)).str(info).take());
    }
    if (on_station_connection_changed_) {
        on_station_connection_changed_(state, info);
    }
    if (on_connection_changed_) {
        on_connection_changed_(state, info);
    }
}

void ProtocolEngine::setDisconnectTeardownCallback(DisconnectTeardownCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    on_disconnect_teardown_ = std::move(cb);
    // Match Connection's level-triggered registration contract: a frontend
    // binding during an in-progress close must see the current phase at once.
    if (on_disconnect_teardown_) {
        on_disconnect_teardown_(connection_.isDisconnectTeardownActive());
    }
}

void ProtocolEngine::setIncomingCallCallback(IncomingCallCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    on_incoming_call_ = std::move(cb);
}

void ProtocolEngine::setPeerClosedCallback(PeerClosedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    on_peer_closed_ = std::move(cb);
}

void ProtocolEngine::setStationIdCallback(Connection::StationIdCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutStationId, static_cast<bool>(cb));
    if (!cb) return connection_.setStationIdCallback(nullptr);
    connection_.setStationIdCallback([this, cb = std::move(cb)](const std::string& callsign) {
        if (tracing()) traceRecord(Kind::OutStationId, BodyWriter().str(callsign).take());
        cb(callsign);
    });
}

void ProtocolEngine::setStationIdLeadCallback(Connection::StationIdLeadCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutStationIdLead, static_cast<bool>(cb));
    if (!cb) return connection_.setStationIdLeadCallback(nullptr);
    connection_.setStationIdLeadCallback([this, cb = std::move(cb)](const Bytes& ident) {
        const uint32_t ms = cb(ident);
        if (tracing()) traceRecord(Kind::OutStationIdLead, BodyWriter().bytes(ident).u32(ms).take());
        return ms;
    });
}

void ProtocolEngine::setTransmitConnectAckToneCallback(
    Connection::TransmitConnectAckToneCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutConnectAckTone, static_cast<bool>(cb));
    if (!cb) return connection_.setTransmitConnectAckToneCallback(nullptr);
    connection_.setTransmitConnectAckToneCallback(
        [this, cb = std::move(cb)](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload,
                                   uint16_t crc_domain, uint32_t robust_frame_ms,
                                   uint32_t fast_frame_ms, bool narrowband) {
            const bool keyed = cb(payload, crc_domain, robust_frame_ms, fast_frame_ms, narrowband);
            if (tracing()) {
                BodyWriter w;
                trace::encodeTonePayload(w, payload);
                w.u16(crc_domain).u32(robust_frame_ms).u32(fast_frame_ms).boolean(narrowband)
                    .boolean(keyed);
                traceRecord(Kind::OutConnectAckTone, w.take());
            }
            return keyed;
        });
}

void ProtocolEngine::setExpectConnectAckToneCallback(Connection::ExpectConnectAckToneCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutExpectConnectAckTone, static_cast<bool>(cb));
    if (!cb) return connection_.setExpectConnectAckToneCallback(nullptr);
    connection_.setExpectConnectAckToneCallback(
        [this, cb = std::move(cb)](uint16_t crc_domain, uint32_t window_ms, bool narrowband) {
            if (tracing()) {
                traceRecord(Kind::OutExpectConnectAckTone,
                            BodyWriter().u16(crc_domain).u32(window_ms).boolean(narrowband).take());
            }
            cb(crc_domain, window_ms, narrowband);
        });
}

void ProtocolEngine::setLocalCloseCallback(LocalCloseCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    on_local_close_ = std::move(cb);
}

bool ProtocolEngine::peerClosedGraceActive() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.peerClosedGraceActive();
}

bool ProtocolEngine::closeGraceActive() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.closeGraceActive();
}

bool ProtocolEngine::awaitingConnectAckConfirmation() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.awaitingConnectAckConfirmation();
}

bool ProtocolEngine::endCloseGraceForCall(uint32_t dst_hash) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    const bool answered = connection_.endCloseGraceForCall(dst_hash);
    if (tracing()) {
        traceRecord(Kind::EndCloseGrace, BodyWriter().u32(dst_hash).boolean(answered).take());
    }
    return answered;
}

void ProtocolEngine::setDataReceivedCallback(DataReceivedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    on_data_received_ = std::move(cb);
}

ProtocolEngine::PendingCallbackBatch ProtocolEngine::takePendingCallbacksLocked() {
    PendingCallbackBatch callbacks;
    callbacks.message_received = on_message_received_;
    callbacks.message_tx_status = on_message_tx_status_;
    callbacks.data_received = on_data_received_;
    callbacks.events = std::move(pending_callback_events_);
    pending_callback_events_.clear();
    return callbacks;
}

void ProtocolEngine::emitPendingCallbacks(PendingCallbackBatch callbacks) {
    for (const auto& event : callbacks.events) {
        switch (event.type) {
        case PendingCallbackEvent::Type::MESSAGE_RECEIVED:
            if (callbacks.message_received) {
                callbacks.message_received(event.message.from, event.message.text);
            }
            break;
        case PendingCallbackEvent::Type::MESSAGE_TX_STATUS:
            if (callbacks.message_tx_status) {
                callbacks.message_tx_status(event.tx_status);
            }
            break;
        case PendingCallbackEvent::Type::DATA_RECEIVED:
            if (callbacks.data_received) {
                callbacks.data_received(event.data.data, event.data.more_data);
            }
            break;
        }
    }
}

void ProtocolEngine::dispatchPendingCallbacks() {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (pending_callback_dispatch_active_ ||
            pending_callback_events_.empty()) {
            return;
        }
        pending_callback_dispatch_active_ = true;
    }

    // One dispatcher owns the FIFO across API calls and threads. Re-entrant or
    // concurrent calls only append under mutex; this loop picks their events up
    // after the current callback returns, so DELIVERED/FAILED cannot overtake an
    // earlier SUBMITTED batch merely because another thread won a scheduling race.
    while (true) {
        PendingCallbackBatch callbacks;
        {
            std::lock_guard<ProtocolEngineMutex> lock(mutex_);
            if (pending_callback_events_.empty()) {
                pending_callback_dispatch_active_ = false;
                return;
            }
            callbacks = takePendingCallbacksLocked();
        }
        emitPendingCallbacks(std::move(callbacks));
    }
}

bool ProtocolEngine::connect(const std::string& remote_call) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::Connect, BodyWriter().str(remote_call).take());
    bool result = connection_.connect(remote_call);
    if (result) {
        // The CONNECT opens the call (or waits for the channel to clear).
        notifyConnectionChanged(ConnectionState::CONNECTING, remote_call);
    }
    return result;
}

// The operator's answer leaves the engine as an automatic answer does: queued while the connection
// commits it, keyed on the next tick(). Keyed from inside the call, a CONNECT_ACK reached the front
// end while the station was still DISCONNECTED: the GUI's pre-connection carrier sense held it (the
// caller's CONNECT had just ended) and then discarded it as a stale probe once the session it opened
// was CONNECTED - the caller heard nothing and connected only on its retry, ~22 s later.
bool ProtocolEngine::acceptCall() {
    bool result = false;
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) traceRecord(Kind::AcceptCall);
        defer_tx_ = true;
        result = connection_.acceptCall();
        defer_tx_ = false;
    }
    dispatchPendingCallbacks();
    return result;
}

bool ProtocolEngine::rejectCall() {
    bool result = false;
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) traceRecord(Kind::RejectCall);
        defer_tx_ = true;
        result = connection_.rejectCall();
        defer_tx_ = false;
    }
    dispatchPendingCallbacks();
    return result;
}

bool ProtocolEngine::hasParkedCall() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.hasParkedCall();
}

void ProtocolEngine::dropParkedCall() {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::DropParkedCall);
    connection_.dropParkedCall();
}

uint32_t ProtocolEngine::parkedCallAnswerWindowMs() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.parkedCallAnswerWindowMs();
}

uint32_t ProtocolEngine::parkedCallSilenceLimitMs() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.parkedCallSilenceLimitMs();
}

void ProtocolEngine::disconnect() {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) traceRecord(Kind::Disconnect);
        connection_.disconnect();
        // disconnect() can complete synchronously (or be a no-op while already
        // disconnected). Never overwrite the terminal callback with a stale
        // DISCONNECTING notification after Connection has returned.
        if (connection_.getState() == ConnectionState::DISCONNECTING) {
            notifyConnectionChanged(ConnectionState::DISCONNECTING, "");
        }
    }
    dispatchPendingCallbacks();
}

void ProtocolEngine::abort() {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) traceRecord(Kind::Abort);
        connection_.abort();
        tx_queue_.clear();
        defer_tx_ = false;
    }
    dispatchPendingCallbacks();
}

void ProtocolEngine::abortTxNow() {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) traceRecord(Kind::AbortTxNow);
        connection_.abortTxNow();
        tx_queue_.clear();
        defer_tx_ = false;
    }
    dispatchPendingCallbacks();
}

bool ProtocolEngine::sendMessage(const std::string& text) {
    bool result = false;
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) traceRecord(Kind::SendTextMessage, BodyWriter().u32(static_cast<uint32_t>(text.size())).take());
        result = connection_.sendMessage(text);
    }
    dispatchPendingCallbacks();
    return result;
}

bool ProtocolEngine::sendBinary(const Bytes& data) {
    bool result = false;
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) traceRecord(Kind::SendBinary, BodyWriter().u32(static_cast<uint32_t>(data.size())).take());
        result = connection_.sendBinary(data);
    }
    dispatchPendingCallbacks();
    return result;
}

bool ProtocolEngine::isReadyToSend() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.isReadyToSend();
}

size_t ProtocolEngine::getTxBacklogBytes() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getTxBacklogBytes();
}

// --- File Transfer ---

bool ProtocolEngine::sendFile(const std::string& filepath) {
    bool result = false;
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) {
            // The file's size and its name's length only (the replay sends a file of that shape).
            std::error_code ec;
            const auto size = std::filesystem::file_size(filepath, ec);
            const auto name = std::filesystem::path(filepath).filename().string();
            traceRecord(Kind::SendFile, BodyWriter()
                                            .u32(ec ? 0u : static_cast<uint32_t>(size))
                                            .u16(static_cast<uint16_t>(name.size()))
                                            .take());
        }
        result = connection_.sendFile(filepath);
    }
    dispatchPendingCallbacks();
    return result;
}

void ProtocolEngine::setReceiveDirectory(const std::string& dir) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::ReceiveDirectory));
    connection_.setReceiveDirectory(dir);
}

void ProtocolEngine::cancelFileTransfer() {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) traceRecord(Kind::CancelFile);
        connection_.cancelFileTransfer();
    }
    dispatchPendingCallbacks();
}

bool ProtocolEngine::isFileTransferInProgress() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.isFileTransferInProgress();
}

FileTransferProgress ProtocolEngine::getFileProgress() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getFileProgress();
}

BurstActivity ProtocolEngine::getBurstActivity() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getBurstActivity();
}

void ProtocolEngine::setFileProgressCallback(FileProgressCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutFileProgress, static_cast<bool>(cb));
    if (!cb) return connection_.setFileProgressCallback(nullptr);
    connection_.setFileProgressCallback([this, cb = std::move(cb)](const FileTransferProgress& p) {
        if (tracing()) {
            traceRecord(Kind::OutFileProgress, BodyWriter()
                                                   .u32(p.total_bytes)
                                                   .u32(p.transferred_bytes)
                                                   .u32(p.received_bytes)
                                                   .boolean(p.is_sending)
                                                   .take());
        }
        cb(p);
    });
}

void ProtocolEngine::setFileReceivedCallback(FileReceivedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutContentFile, static_cast<bool>(cb));
    if (!cb) return connection_.setFileReceivedCallback(nullptr);
    connection_.setFileReceivedCallback(
        [this, cb = std::move(cb)](const std::string& path, bool success, const std::string& error) {
            if (tracing()) traceRecord(Kind::OutContentFile, BodyWriter().boolean(success).take());
            cb(path, success, error);
        });
}

void ProtocolEngine::setFileSentCallback(FileSentCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutFileSent, static_cast<bool>(cb));
    if (!cb) return connection_.setFileSentCallback(nullptr);
    connection_.setFileSentCallback([this, cb = std::move(cb)](bool success, const std::string& error) {
        if (tracing()) traceRecord(Kind::OutFileSent, BodyWriter().boolean(success).take());
        cb(success, error);
    });
}

void ProtocolEngine::onRxData(const Bytes& data, bool physical_turn_complete) {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) {
            traceRecord(Kind::RxData, BodyWriter()
                                          .bytes(trace::redactRxBytes(data))
                                          .boolean(physical_turn_complete)
                                          .take());
        }

        LOG_MODEM(INFO, "[%s] Protocol RX: %zu bytes from modem (buffer now %zu)",
                  connection_.getLocalCallsign().c_str(), data.size(), rx_buffer_.size() + data.size());

        rx_buffer_.insert(rx_buffer_.end(), data.begin(), data.end());

        defer_tx_ = true;
        // Provenance applies only to a frame completed by THIS modem callback.
        // It is passed by value into this parse attempt and never retained, so
        // malformed/incomplete input cannot lend completion proof to a later
        // unrelated frame.
        processRxBuffer(physical_turn_complete);
        defer_tx_ = false;
    }
    dispatchPendingCallbacks();
}

void ProtocolEngine::onAcceptedOFDMDataSync(float sync_correlation) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::DataSyncAccepted, BodyWriter().f32(sync_correlation).take());
    connection_.onAcceptedOFDMDataSync(sync_correlation);
}

bool ProtocolEngine::onToneBurstAck(
    const ultra::waveform::tone_burst_ack::ToneBurstAckDetection& detection) {
    bool consumed = false;
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) {
            BodyWriter w;
            trace::encodeToneDetection(w, detection);
            traceRecord(Kind::ToneAckDetection, w.take());
        }
        consumed = connection_.onToneBurstAck(detection);
    }
    dispatchPendingCallbacks();
    return consumed;
}

bool ProtocolEngine::isToneBurstAckCandidatePlausible(
    const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload) const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (!tracing()) return connection_.isToneBurstAckCandidatePlausible(payload);
    // It reads the clock (a crossing's launch-ACK copy): the call and its answer are recorded, the
    // answer after the clock reading it took.
    BodyWriter w;
    trace::encodeTonePayload(w, payload);
    Bytes head = w.take();
    traceRecord(Kind::ToneAckCandidate, head);
    const bool plausible = connection_.isToneBurstAckCandidatePlausible(payload);
    traceRecord(Kind::OutToneAckPlausible, BodyWriter().boolean(plausible).take());
    return plausible;
}

bool ProtocolEngine::connectAckToneExpected() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.connectAckToneExpected();
}

size_t ProtocolEngine::toneBurstAckInFlightSpan() const {
    // Lock-free (an atomic): called on the audio thread every tone-ACK detection pass.
    return connection_.toneBurstAckInFlightSpan();
}

void ProtocolEngine::onBurstGroupReceived(uint16_t group_seq,
                                          const std::vector<Bytes>& frames, bool all_ok,
                                          float quality, uint16_t frame_mask,
                                          uint8_t group_size,
                                          bool geometry_proven) {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) {
            trace::BurstGroupObs g;
            g.group_seq = group_seq;
            g.frames = frames;
            g.all_ok = all_ok;
            g.quality = quality;
            g.frame_mask = frame_mask;
            g.group_size = group_size;
            g.geometry_proven = geometry_proven;
            BodyWriter w;
            g.encode(w);
            traceRecord(Kind::BurstGroup, w.take());
        }
        connection_.onBurstGroupReceived(group_seq, frames, all_ok, quality, frame_mask,
                                         group_size, geometry_proven);
    }
    dispatchPendingCallbacks();
}

void ProtocolEngine::setBurstFrameTemporalCvs(const std::vector<float>& tcv) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) {
        BodyWriter w;
        trace::encodeFloats(w, tcv);
        traceRecord(Kind::FrameTemporalCvs, w.take());
    }
    connection_.setBurstFrameTemporalCvs(tcv);
}

void ProtocolEngine::setBurstFrameEvms(const std::vector<float>& evm_db,
                                       const std::vector<FrameCarrierReadings>& carriers) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) {
        BodyWriter w;
        trace::encodeFloats(w, evm_db);
        trace::encodeCarrierReadings(w, carriers);
        traceRecord(Kind::FrameEvms, w.take());
    }
    connection_.setBurstFrameEvms(evm_db, carriers);
}

void ProtocolEngine::onAnchoredBurstNoGroup(bool payload_seen) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::AnchoredNoGroup, BodyWriter().boolean(payload_seen).take());
    connection_.noteAnchoredBurstNoGroup(payload_seen);
}

void ProtocolEngine::onBurstOutcomeUnknown() {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::BurstOutcomeUnknown);
    connection_.noteBurstOutcomeUnknown();
}

void ProtocolEngine::onDescriptorModeChange(Modulation mod, CodeRate rate,
                                            int cw_per_frame) {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) {
            traceRecord(Kind::DescriptorModeChange, BodyWriter()
                                                        .u8(static_cast<uint8_t>(mod))
                                                        .u8(static_cast<uint8_t>(rate))
                                                        .i32(cw_per_frame)
                                                        .take());
        }
        connection_.onDescriptorModeChange(mod, rate, cw_per_frame);
    }
    dispatchPendingCallbacks();
}

float ProtocolEngine::lastGroupQuality() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.lastGroupQuality();
}

std::string ProtocolEngine::lastAdaptiveAction() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.lastAdaptiveAction();
}

void ProtocolEngine::processRxBuffer(bool input_physical_turn_complete) {
    // Look for v2 frame magic (2 bytes: 0x554C = "UL")
    while (!rx_buffer_.empty()) {
        constexpr uint8_t magic_bytes[2] = {
            static_cast<uint8_t>((v2::MAGIC_V2 >> 8) & 0xFF),  // 'U' = 0x55
            static_cast<uint8_t>(v2::MAGIC_V2 & 0xFF)          // 'L' = 0x4C
        };

        auto it = std::search(rx_buffer_.begin(), rx_buffer_.end(),
                              std::begin(magic_bytes), std::end(magic_bytes));
        if (it == rx_buffer_.end()) {
            if (rx_buffer_.size() > 1) {
                rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.end() - 1);
            }
            return;
        }

        if (it != rx_buffer_.begin()) {
            rx_buffer_.erase(rx_buffer_.begin(), it);
        }

        // Check if we have minimum v2 frame size
        if (rx_buffer_.size() < v2::ControlFrame::SIZE) {
            return;
        }

        // Parse header to determine frame type and size
        auto header = v2::parseHeader(rx_buffer_);
        if (!header.valid) {
            LOG_MODEM(TRACE, "Protocol: Invalid v2 header, skipping 1 byte");
            rx_buffer_.erase(rx_buffer_.begin());
            continue;
        }

        // Determine frame size based on type
        size_t frame_size = 0;
        bool frame_is_control = false;
        bool frame_is_connect = false;
        if (v2::isControlFrame(header.type)) {
            // Control frames (PROBE, ACK, etc): 20 bytes
            frame_size = v2::ControlFrame::SIZE;
            frame_is_control = true;
        } else if (v2::isConnectFrame(header.type)) {
            // Connect frames: header + 25B payload + 2B CRC = 44 bytes
            frame_size = v2::DataFrame::HEADER_SIZE + v2::ConnectFrame::PAYLOAD_SIZE + v2::DataFrame::CRC_SIZE;
            frame_is_connect = true;
        } else {
            // Data frame - need to read payload length from header
            // Header layout: [0-1] magic, [2] type, [3] flags, [4-5] seq,
            //                [6-8] src_hash, [9-11] dst_hash, [12] total_cw,
            //                [13-14] payload_len, [15-16] header_crc
            if (rx_buffer_.size() < v2::DataFrame::HEADER_SIZE) {
                return;  // Need more data
            }
            uint16_t payload_len = (static_cast<uint16_t>(rx_buffer_[13]) << 8) | rx_buffer_[14];
            frame_size = v2::DataFrame::HEADER_SIZE + payload_len + v2::DataFrame::CRC_SIZE;
        }

        if (rx_buffer_.size() < frame_size) {
            return;  // Need more data
        }

        // Extract frame bytes
        Bytes frame_data(rx_buffer_.begin(), rx_buffer_.begin() + frame_size);

        // Verify CRC
        bool crc_ok = false;
        if (frame_is_control) {
            auto ctrl = v2::ControlFrame::deserialize(frame_data);
            crc_ok = ctrl.has_value();
        } else if (frame_is_connect) {
            auto conn = v2::ConnectFrame::deserialize(frame_data);
            crc_ok = conn.has_value();
        } else {
            auto data_frame = v2::DataFrame::deserialize(frame_data);
            crc_ok = data_frame.has_value();
        }

        if (crc_ok) {
            const std::string local_call = connection_.getLocalCallsign();
            if (!v2::isAddressedToCallsign(header, local_call)) {
                LOG_MODEM(TRACE,
                          "[%s] RX << %s seq=%d for different station, dropping",
                          local_call.c_str(),
                          v2::frameTypeToString(header.type),
                          header.seq);
                rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + frame_size);
                continue;
            }

            LOG_MODEM(INFO, "[%s] RX << %s seq=%d (%zu bytes)",
                      local_call.c_str(),
                      v2::frameTypeToString(header.type), header.seq, frame_size);
            char fields[192];
            std::snprintf(fields, sizeof(fields),
                          "{\"frame_type\":\"%s\",\"seq\":%u,\"bytes\":%zu}",
                          v2::frameTypeToString(header.type),
                          static_cast<unsigned>(header.seq),
                          frame_size);
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "protocol", "frame.rx", fields);
            // A callback can contain leading buffered bytes or multiple frames.
            // The physical boundary belongs only to the final frame ending this
            // supplied callback; earlier concatenated members remain ordinary.
            const bool frame_closes_physical_turn =
                input_physical_turn_complete && rx_buffer_.size() == frame_size;
            rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + frame_size);
            connection_.onFrameReceived(frame_data, frame_closes_physical_turn);
        } else {
            LOG_MODEM(WARN, "Protocol: CRC failed, skipping frame");
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "protocol", "decode.fail", "{\"stage\":\"protocol_crc\"}");
            rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + frame_size);
        }
    }
}

void ProtocolEngine::tick(uint32_t elapsed_ms) {
    std::vector<PendingTxFrame> to_send;
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (trace::EngineTap* tap = tap_.load(std::memory_order_acquire)) tap->tick(elapsed_ms);
        if (connection_.isDisconnectTeardownActive()) {
            tx_queue_.erase(
                std::remove_if(tx_queue_.begin(), tx_queue_.end(),
                               [](const PendingTxFrame& pending) {
                                   return !isDisconnectTeardownControlFrame(pending.data);
                               }),
                tx_queue_.end());
        }
        to_send = std::move(tx_queue_);
        tx_queue_.clear();
    }

    for (const auto& tx_data : to_send) {
        if (on_tx_data_) {
            on_tx_data_(tx_data.data, tx_data.expect_full_ofdm_anchor_after_tx);
        }
    }

    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        connection_.tick(elapsed_ms);
    }
    dispatchPendingCallbacks();
}

ConnectionState ProtocolEngine::getState() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getState();
}

std::string ProtocolEngine::getRemoteCallsign() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getRemoteCallsign();
}

bool ProtocolEngine::isConnected() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.isConnected();
}

bool ProtocolEngine::isInitiator() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.isInitiator();
}

ConnectionStats ProtocolEngine::getStats() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getStats();
}

void ProtocolEngine::resetStats() {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::ResetStats);
    connection_.resetStats();
}

void ProtocolEngine::reset() {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        if (tracing()) traceRecord(Kind::Reset);
        connection_.reset();
        rx_buffer_.clear();
        tx_queue_.clear();
        defer_tx_ = false;
    }
    dispatchPendingCallbacks();
}

void ProtocolEngine::handleTxFrame(const Bytes& frame_data,
                                   bool expect_full_ofdm_anchor_after_tx) {
    if (connection_.isDisconnectTeardownActive() &&
        !isDisconnectTeardownControlFrame(frame_data)) {
        LOG_MODEM(WARN,
                  "Protocol teardown egress: dropped non-close frame before queue");
        return;
    }
    LOG_MODEM(INFO, "[%s] Protocol TX: %zu bytes -> modem%s",
              connection_.getLocalCallsign().c_str(), frame_data.size(),
              defer_tx_ ? " (queued)" : "");
    if (tracing()) {
        traceRecord(Kind::OutTxData, BodyWriter()
                                         .bytes(trace::redactDataFrame(frame_data))
                                         .boolean(expect_full_ofdm_anchor_after_tx)
                                         .take());
    }
    auto header = v2::parseHeader(frame_data);
    char fields[192];
    if (header.valid) {
        std::snprintf(fields, sizeof(fields),
                      "{\"frame_type\":\"%s\",\"seq\":%u,\"bytes\":%zu}",
                      v2::frameTypeToString(header.type),
                      static_cast<unsigned>(header.seq),
                      frame_data.size());
    } else {
        std::snprintf(fields, sizeof(fields), "{\"bytes\":%zu}", frame_data.size());
    }
    ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
        "protocol", "frame.tx", fields);

    if (defer_tx_) {
        tx_queue_.push_back(PendingTxFrame{frame_data, expect_full_ofdm_anchor_after_tx});
    } else if (on_tx_data_) {
        on_tx_data_(frame_data, expect_full_ofdm_anchor_after_tx);
    }
}

// --- Waveform Mode ---

WaveformMode ProtocolEngine::getNegotiatedMode() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getNegotiatedMode();
}

int ProtocolEngine::getCurrentBitrate_bps() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return estimatedBitrateBpsForMode(connection_.getNegotiatedMode());
}

void ProtocolEngine::setPreferredMode(WaveformMode mode) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::PreferredMode, std::move(BodyWriter().u8(static_cast<uint8_t>(mode)))));
    connection_.setPreferredMode(mode);
}

void ProtocolEngine::setModeCapabilities(uint8_t caps) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::ModeCapabilities, std::move(BodyWriter().u8(caps))));
    connection_.setModeCapabilities(caps);
}

bool ProtocolEngine::isPhyMaskV1Negotiated() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.isPhyMaskV1Negotiated();
}

void ProtocolEngine::setNarrowbandOverride(WaveformMode mode) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::NarrowbandOverride, std::move(BodyWriter().u8(static_cast<uint8_t>(mode)))));
    connection_.setNarrowbandOverride(mode);
}

void ProtocolEngine::noteInboundCallBandwidth(const Bytes& frame, bool narrowband) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) {
        traceRecord(Kind::InboundCallBandwidth,
                    BodyWriter().bytes(trace::redactRxBytes(frame)).boolean(narrowband).take());
    }
    connection_.noteInboundCallBandwidth(frame, narrowband);
}

void ProtocolEngine::setForcedModulation(Modulation mod) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::ForcedModulation, std::move(BodyWriter().u8(static_cast<uint8_t>(mod)))));
    connection_.setForcedModulation(mod);
}

void ProtocolEngine::setForcedCodeRate(CodeRate rate) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::ForcedCodeRate, std::move(BodyWriter().u8(static_cast<uint8_t>(rate)))));
    connection_.setForcedCodeRate(rate);
}

Modulation ProtocolEngine::getForcedModulation() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getForcedModulation();
}

CodeRate ProtocolEngine::getForcedCodeRate() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getForcedCodeRate();
}

void ProtocolEngine::setSoftCombiningHARQ(bool enable) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::SoftCombiningHarq, std::move(BodyWriter().boolean(enable))));
    connection_.setSoftCombiningHARQ(enable);
}

fec::SoftCombineBuffer* ProtocolEngine::softCombineBuffer() {
    return connection_.softCombineBuffer();
}

void ProtocolEngine::setModeNegotiatedCallback(ModeNegotiatedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutModeNegotiated, static_cast<bool>(cb));
    if (!cb) return connection_.setModeNegotiatedCallback(nullptr);
    connection_.setModeNegotiatedCallback([this, cb = std::move(cb)](WaveformMode mode) {
        if (tracing()) traceRecord(Kind::OutModeNegotiated, BodyWriter().u8(static_cast<uint8_t>(mode)).take());
        cb(mode);
    });
}

void ProtocolEngine::setConnectWaveformChangedCallback(ConnectWaveformChangedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutConnectWaveform, static_cast<bool>(cb));
    if (!cb) return connection_.setConnectWaveformChangedCallback(nullptr);
    connection_.setConnectWaveformChangedCallback([this, cb = std::move(cb)](WaveformMode mode) {
        if (tracing()) traceRecord(Kind::OutConnectWaveform, BodyWriter().u8(static_cast<uint8_t>(mode)).take());
        cb(mode);
    });
}

void ProtocolEngine::setPhyMaskV1NegotiatedCallback(PhyMaskV1NegotiatedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutPhyMaskV1, static_cast<bool>(cb));
    if (!cb) return connection_.setPhyMaskV1NegotiatedCallback(nullptr);
    connection_.setPhyMaskV1NegotiatedCallback([this, cb = std::move(cb)](bool enabled) {
        if (tracing()) traceRecord(Kind::OutPhyMaskV1, BodyWriter().boolean(enabled).take());
        cb(enabled);
    });
}

void ProtocolEngine::setHandshakeConfirmedCallback(HandshakeConfirmedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutHandshakeConfirmed, static_cast<bool>(cb));
    if (!cb) return connection_.setHandshakeConfirmedCallback(nullptr);
    connection_.setHandshakeConfirmedCallback([this, cb = std::move(cb)]() {
        if (tracing()) traceRecord(Kind::OutHandshakeConfirmed);
        cb();
    });
}

WaveformMode ProtocolEngine::getConnectWaveform() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getConnectWaveform();
}

void ProtocolEngine::setInitialConnectWaveform(WaveformMode mode) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::InitialConnectWaveform, std::move(BodyWriter().u8(static_cast<uint8_t>(mode)))));
    connection_.setInitialConnectWaveform(mode);
}

// --- Adaptive Data Mode ---

void ProtocolEngine::setMeasuredSNR(float snr_db, SNRSource source, bool data_aided) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) {
        traceRecord(Kind::MeasuredSnr, BodyWriter()
                                           .f32(snr_db)
                                           .u8(static_cast<uint8_t>(source))
                                           .boolean(data_aided)
                                           .take());
    }
    connection_.setMeasuredSNR(snr_db, source, data_aided);
}

void ProtocolEngine::setWaveformCrossingCallback(Connection::WaveformCrossingCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutWaveformCrossing, static_cast<bool>(cb));
    if (!cb) return connection_.setWaveformCrossingCallback(nullptr);
    connection_.setWaveformCrossingCallback(
        [this, cb = std::move(cb)](WaveformMode mode, Modulation mod, CodeRate rate, int cw_count,
                                   int carriers, int samples_per_symbol) {
            if (tracing()) {
                traceRecord(Kind::OutWaveformCrossing, BodyWriter()
                                                           .u8(static_cast<uint8_t>(mode))
                                                           .u8(static_cast<uint8_t>(mod))
                                                           .u8(static_cast<uint8_t>(rate))
                                                           .i32(cw_count)
                                                           .i32(carriers)
                                                           .i32(samples_per_symbol)
                                                           .take());
            }
            cb(mode, mod, rate, cw_count, carriers, samples_per_symbol);
        });
}

void ProtocolEngine::setRobustControlOnceCallback(std::function<void(Modulation)> cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutRobustControlOnce, static_cast<bool>(cb));
    if (!cb) return connection_.setRobustControlOnceCallback(nullptr);
    connection_.setRobustControlOnceCallback([this, cb = std::move(cb)](Modulation mod) {
        if (tracing()) traceRecord(Kind::OutRobustControlOnce, BodyWriter().u8(static_cast<uint8_t>(mod)).take());
        cb(mod);
    });
}

void ProtocolEngine::setLightControlOnceCallback(std::function<void()> cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutLightControlOnce, static_cast<bool>(cb));
    if (!cb) return connection_.setLightControlOnceCallback(nullptr);
    connection_.setLightControlOnceCallback([this, cb = std::move(cb)]() {
        if (tracing()) traceRecord(Kind::OutLightControlOnce);
        cb();
    });
}

void ProtocolEngine::setOwnTxReleaseMs(uint32_t ms) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::OwnTxReleaseMs, std::move(BodyWriter().u32(ms))));
    connection_.setOwnTxReleaseMs(ms);
}

void ProtocolEngine::setPeerTxReleaseCallback(std::function<void(uint32_t)> cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutPeerTxRelease, static_cast<bool>(cb));
    if (!cb) return connection_.setPeerTxReleaseCallback(nullptr);
    connection_.setPeerTxReleaseCallback([this, cb = std::move(cb)](uint32_t ms) {
        if (tracing()) traceRecord(Kind::OutPeerTxRelease, BodyWriter().u32(ms).take());
        cb(ms);
    });
}

void ProtocolEngine::setSessionAddressesCallback(Connection::SessionAddressesCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutSessionAddresses, static_cast<bool>(cb));
    if (!cb) return connection_.setSessionAddressesCallback(nullptr);
    connection_.setSessionAddressesCallback(
        [this, cb = std::move(cb)](uint32_t local_hash, uint32_t remote_hash) {
            if (tracing()) {
                traceRecord(Kind::OutSessionAddresses,
                            BodyWriter().u32(local_hash).u32(remote_hash).take());
            }
            cb(local_hash, remote_hash);
        });
}

void ProtocolEngine::setSessionCallsignsCallback(Connection::SessionCallsignsCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutSessionCallsigns, static_cast<bool>(cb));
    if (!cb) return connection_.setSessionCallsignsCallback(nullptr);
    connection_.setSessionCallsignsCallback(
        [this, cb = std::move(cb)](const std::string& local_call, uint32_t local_hash,
                                   const std::string& peer_call, uint32_t peer_hash) {
            if (tracing()) {
                traceRecord(Kind::OutSessionCallsigns,
                            BodyWriter().u32(local_hash).u32(peer_hash).take());
            }
            cb(local_call, local_hash, peer_call, peer_hash);
        });
}

void ProtocolEngine::setRxRungPriorCallback(Connection::RxRungPriorCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutRxRungPrior, static_cast<bool>(cb));
    if (!cb) return connection_.setRxRungPriorCallback(nullptr);
    connection_.setRxRungPriorCallback(
        [this, cb = std::move(cb)](bool valid, Modulation mod, CodeRate rate, int cw_count) {
            if (tracing()) {
                traceRecord(Kind::OutRxRungPrior, BodyWriter()
                                                      .boolean(valid)
                                                      .u8(static_cast<uint8_t>(mod))
                                                      .u8(static_cast<uint8_t>(rate))
                                                      .i32(cw_count)
                                                      .take());
            }
            cb(valid, mod, rate, cw_count);
        });
}

void ProtocolEngine::noteRxMcDpskModulation(Modulation mod) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::McDpskModulation, BodyWriter().u8(static_cast<uint8_t>(mod)).take());
    connection_.noteRxMcDpskModulation(mod);
}

void ProtocolEngine::noteRxMcDpskGeometry(int cw_count) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::McDpskGeometry, BodyWriter().i32(cw_count).take());
    connection_.noteRxMcDpskGeometry(cw_count);
}

void ProtocolEngine::noteBurstWindowAnchor(uint8_t epoch, uint16_t base_low) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::WindowAnchor, BodyWriter().u8(epoch).u16(base_low).take());
    connection_.noteBurstWindowAnchor(epoch, base_low);
}

void ProtocolEngine::noteRxMcDpskMargin(bool upper_rung_margin) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::McDpskMargin, BodyWriter().boolean(upper_rung_margin).take());
    connection_.noteRxMcDpskMargin(upper_rung_margin);
}

void ProtocolEngine::noteRxFrameMcDpsk(bool mcdpsk, Modulation mcdpsk_mod) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::RxFrameMcDpsk, BodyWriter().boolean(mcdpsk).u8(static_cast<uint8_t>(mcdpsk_mod)).take());
    connection_.noteRxFrameMcDpsk(mcdpsk, mcdpsk_mod);
}

void ProtocolEngine::noteRxWaveform(WaveformMode mode) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::RxWaveform, BodyWriter().u8(static_cast<uint8_t>(mode)).take());
    connection_.noteRxWaveform(mode);
}

void ProtocolEngine::noteRxMcDpskFrameLost(int modulation) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::McDpskFrameLost, BodyWriter().i32(modulation).take());
    connection_.noteRxMcDpskFrameLost(modulation);
}

void ProtocolEngine::onMcDpskBurstTailLost(int frames_delivered) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::McDpskTailLost, BodyWriter().i32(frames_delivered).take());
    connection_.noteMcDpskBurstTailLost(frames_delivered);
}

void ProtocolEngine::setPhysicalChannelStats(float mean_db, float spread_db,
                                             uint32_t n) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::PhysicalStats, BodyWriter().f32(mean_db).f32(spread_db).u32(n).take());
    connection_.setPhysicalChannelStats(mean_db, spread_db, n);
}

float ProtocolEngine::getMeasuredSNR() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getMeasuredSNR();
}

SNRSource ProtocolEngine::getMeasuredSNRSource() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getMeasuredSNRSource();
}

void ProtocolEngine::setChannelQuality(float snr_db, float fading_index,
                                       SNRSource source, bool data_aided, float physical_db) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) {
        trace::ChannelQualityObs o;
        o.snr_db = snr_db;
        o.fading_index = fading_index;
        o.source = source;
        o.data_aided = data_aided;
        o.physical_db = physical_db;
        BodyWriter w;
        o.encode(w);
        traceRecord(Kind::ChannelQuality, w.take());
    }
    connection_.setChannelQuality(snr_db, fading_index, source, data_aided, physical_db);
}

void ProtocolEngine::addChannelSnr(const snr_scale::ChannelSnr& channel, ReadingLevel level) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) {
        trace::ChannelSnrObs o;
        o.channel = channel;
        o.level = level;
        BodyWriter w;
        o.encode(w);
        traceRecord(Kind::ChannelSnr, w.take());
    }
    connection_.addChannelSnr(channel, level);
}

ChannelSnrEstimate ProtocolEngine::channelSnrEstimate(uint64_t max_age_ms, size_t max_frames) const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.channelSnrEstimate(max_age_ms, max_frames);
}

void ProtocolEngine::setChannelCoherence(float coherence_score, float doppler_hz,
                                         bool valid) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::ChannelCoherence, BodyWriter().f32(coherence_score).f32(doppler_hz).boolean(valid).take());
    connection_.setChannelCoherence(coherence_score, doppler_hz, valid);
}

void ProtocolEngine::setRxLevelVerdict(int verdict, uint32_t seq) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::RxLevelVerdict, BodyWriter().i32(verdict).u32(seq).take());
    connection_.setRxLevelVerdict(verdict, seq);
}

void ProtocolEngine::noteBurstChannelMeasured() {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) traceRecord(Kind::BurstChannelMeasured);
    connection_.noteBurstChannelMeasured();
}

bool ProtocolEngine::shouldUseRxFrameForChannelQuality(const Bytes& data) const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    const auto header = v2::parseHeader(data);
    if (!header.valid || !connection_.rxFrameMeasuresOurLink(data)) {
        return false;
    }

    if (connection_.getState() != ConnectionState::CONNECTED) {
        return true;
    }

    return v2::isDataFrame(header.type);
}

bool ProtocolEngine::rxFrameMeasuresOurLink(const Bytes& data) const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.rxFrameMeasuresOurLink(data);
}

float ProtocolEngine::getFadingIndex() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getFadingIndex();
}

uint32_t ProtocolEngine::expectedPeerResendMs() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.expectedPeerResendMs();
}

Modulation ProtocolEngine::getDataModulation() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getDataModulation();
}

CodeRate ProtocolEngine::getDataCodeRate() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getDataCodeRate();
}

void ProtocolEngine::setDataModeChangedCallback(DataModeChangedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutDataModeChanged, static_cast<bool>(cb));
    if (!cb) return connection_.setDataModeChangedCallback(nullptr);
    connection_.setDataModeChangedCallback(
        [this, cb = std::move(cb)](Modulation mod, CodeRate rate, int cw_count, float snr_db,
                                   float peer_fading_index, int carriers, int samples_per_symbol,
                                   bool snr_is_wire) {
            if (tracing()) {
                traceRecord(Kind::OutDataModeChanged, BodyWriter()
                                                          .u8(static_cast<uint8_t>(mod))
                                                          .u8(static_cast<uint8_t>(rate))
                                                          .i32(cw_count)
                                                          .f32(snr_db)
                                                          .f32(peer_fading_index)
                                                          .i32(carriers)
                                                          .i32(samples_per_symbol)
                                                          .boolean(snr_is_wire)
                                                          .take());
            }
            cb(mod, rate, cw_count, snr_db, peer_fading_index, carriers, samples_per_symbol,
               snr_is_wire);
        });
}

void ProtocolEngine::setTransmitBurstCallback(TransmitBurstCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutBurst, static_cast<bool>(cb));
    if (!cb) return connection_.setTransmitBurstCallback(nullptr);
    connection_.setTransmitBurstCallback(
        [this, cb = std::move(cb)](const std::vector<Bytes>& frames, uint16_t group_seq,
                                   uint8_t anchor_reason) {
            if (tracing()) {
                BodyWriter w;
                w.u16(group_seq).u8(anchor_reason);
                trace::encodeFrames(w, frames);
                traceRecord(Kind::OutBurst, w.take());
            }
            cb(frames, group_seq, anchor_reason);
        });
}

void ProtocolEngine::setOutboundCallStartCallback(OutboundCallStartCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutOutboundCallStart, static_cast<bool>(cb));
    if (!cb) return connection_.setOutboundCallStartCallback(nullptr);
    connection_.setOutboundCallStartCallback([this, cb = std::move(cb)]() {
        if (tracing()) traceRecord(Kind::OutOutboundCallStart);
        cb();
    });
}

// ---- What were inline forwards: each records its input or wraps its output for the trace ----

void ProtocolEngine::setTxPaprOffsetDb(float db) {
    // Lock-free on purpose (an atomic in Connection): callable from the TX path while a Connection
    // callback holds the engine mutex. Traced where Connection reads it (QueryTxPaprOffset): the
    // write lands from another thread at no defined point of the engine's sequence.
    connection_.setTxPaprOffsetDb(db);
}

void ProtocolEngine::noteStationIdLeadUnsent() {
    // Lock-free, any thread; traced where Connection reads it (QueryIdLeadUnsent).
    connection_.noteStationIdLeadUnsent();
}

void ProtocolEngine::setLockFreeInputSources(std::function<float()> papr_offset_db,
                                             std::function<bool()> id_lead_unsent) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    papr_offset_source_ = std::move(papr_offset_db);
    id_lead_unsent_source_ = std::move(id_lead_unsent);
    installLockFreeHooksLocked();
}

void ProtocolEngine::installLockFreeHooksLocked() {
    if (!tracing() && !papr_offset_source_ && !id_lead_unsent_source_) {
        connection_.setLockFreeReadHooks(nullptr, nullptr);
        return;
    }
    connection_.setLockFreeReadHooks(
        [this](float live) {
            const float v = papr_offset_source_ ? papr_offset_source_() : live;
            if (tracing()) traceRecord(Kind::QueryTxPaprOffset, BodyWriter().f32(v).take());
            return v;
        },
        [this](bool live) {
            const bool v = id_lead_unsent_source_ ? id_lead_unsent_source_() : live;
            if (tracing()) traceRecord(Kind::QueryIdLeadUnsent, BodyWriter().boolean(v).take());
            return v;
        });
}

void ProtocolEngine::setTransmitToneBurstAckCallback(TransmitToneBurstAckCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutToneAck, static_cast<bool>(cb));
    if (!cb) return connection_.setTransmitToneBurstAckCallback(TransmitToneBurstAckCallback{});
    connection_.setTransmitToneBurstAckCallback(TransmitToneBurstAckCallback(
        [this, cb = std::move(cb)](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload,
                                   bool inbound_group_complete) {
            if (tracing()) {
                BodyWriter w;
                trace::encodeTonePayload(w, payload);
                w.boolean(inbound_group_complete);
                traceRecord(Kind::OutToneAck, w.take());
            }
            cb(payload, inbound_group_complete);
        }));
}

void ProtocolEngine::setTransmitToneBurstAckCallback(LegacyTransmitToneBurstAckCallback cb) {
    // As Connection's own overload: the legacy form is always installed.
    setTransmitToneBurstAckCallback(TransmitToneBurstAckCallback(
        [cb = std::move(cb)](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload,
                             bool /*inbound_group_complete*/) { cb(payload); }));
}

void ProtocolEngine::setArmToneBurstAckMonitorCallback(ArmToneBurstAckMonitorCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutArmToneAckMonitor, static_cast<bool>(cb));
    if (!cb) return connection_.setArmToneBurstAckMonitorCallback(nullptr);
    connection_.setArmToneBurstAckMonitorCallback([this, cb = std::move(cb)](uint32_t window_ms) {
        if (tracing()) traceRecord(Kind::OutArmToneAckMonitor, BodyWriter().u32(window_ms).take());
        cb(window_ms);
    });
}

void ProtocolEngine::setDriveAdvisoryCallback(DriveAdvisoryCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutDriveAdvisory, static_cast<bool>(cb));
    if (!cb) return connection_.setDriveAdvisoryCallback(nullptr);
    connection_.setDriveAdvisoryCallback([this, cb = std::move(cb)](uint8_t advisory, uint8_t group_seq) {
        if (tracing()) traceRecord(Kind::OutDriveAdvisory, BodyWriter().u8(advisory).u8(group_seq).take());
        cb(advisory, group_seq);
    });
}

void ProtocolEngine::setTxActiveProvider(std::function<bool()> provider) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::QueryTxActive, static_cast<bool>(provider));
    if (!provider) return connection_.setTxActiveProvider(nullptr);
    connection_.setTxActiveProvider([this, provider = std::move(provider)]() {
        const bool active = provider();
        if (tracing()) traceRecord(Kind::QueryTxActive, BodyWriter().boolean(active).take());
        return active;
    });
}

void ProtocolEngine::setChannelBusyQuery(std::function<bool()> query) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::QueryChannelBusy, static_cast<bool>(query));
    if (!query) return connection_.setChannelBusyQuery(nullptr);
    connection_.setChannelBusyQuery([this, query = std::move(query)]() {
        const bool busy = query();
        if (tracing()) traceRecord(Kind::QueryChannelBusy, BodyWriter().boolean(busy).take());
        return busy;
    });
}

void ProtocolEngine::setRxActivityQuery(std::function<bool(uint32_t within_ms)> query) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::QueryRxActivity, static_cast<bool>(query));
    if (!query) return connection_.setRxActivityQuery(nullptr);
    connection_.setRxActivityQuery([this, query = std::move(query)](uint32_t within_ms) {
        const bool active = query(within_ms);
        if (tracing()) {
            traceRecord(Kind::QueryRxActivity, BodyWriter().u32(within_ms).boolean(active).take());
        }
        return active;
    });
}

void ProtocolEngine::setHalfDuplexInteractive(bool v) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    if (tracing()) {
        traceRecord(Kind::ConfigSet, configBody(trace::ConfigKey::HalfDuplexInteractive,
                                                std::move(BodyWriter().boolean(v))));
    }
    connection_.setHalfDuplexInteractive(v);
}

void ProtocolEngine::setDataTurnAcquiredCallback(DataTurnAcquiredCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutDataTurnAcquired, static_cast<bool>(cb));
    if (!cb) return connection_.setDataTurnAcquiredCallback(nullptr);
    connection_.setDataTurnAcquiredCallback([this, cb = std::move(cb)]() {
        if (tracing()) traceRecord(Kind::OutDataTurnAcquired);
        cb();
    });
}

void ProtocolEngine::setFullOFDMAnchorExpectedCallback(FullOFDMAnchorExpectedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    noteSlotLocked(Kind::OutFullAnchorExpected, static_cast<bool>(cb));
    if (!cb) return connection_.setFullOFDMAnchorExpectedCallback(nullptr);
    connection_.setFullOFDMAnchorExpectedCallback([this, cb = std::move(cb)]() {
        if (tracing()) traceRecord(Kind::OutFullAnchorExpected);
        cb();
    });
}

} // namespace protocol
} // namespace ultra
