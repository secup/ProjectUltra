#include "protocol_engine.hpp"
#include "protocol/waveform_selection.hpp"
#include "diagnostics/diagnostics_recorder.hpp"
#include "ultra/logging.hpp"
#include <algorithm>
#include <cstdio>
#include <utility>

namespace ultra {
namespace protocol {

namespace {

bool isDisconnectTeardownControlFrame(const Bytes& frame_data) {
    return v2::isDisconnectTeardownFrame(frame_data);
}

}  // namespace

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
        PendingCallbackEvent event;
        event.type = PendingCallbackEvent::Type::MESSAGE_RECEIVED;
        event.message.from = connection_.getRemoteCallsign();
        event.message.text = text;
        pending_callback_events_.push_back(std::move(event));
    });

    connection_.setMessageTxStatusCallback([this](const Connection::MessageTxStatusEvent& event) {
        PendingCallbackEvent pending;
        pending.type = PendingCallbackEvent::Type::MESSAGE_TX_STATUS;
        pending.tx_status = event;
        pending_callback_events_.push_back(std::move(pending));
    });

    connection_.setDataReceivedCallback([this](const Bytes& data, bool more_data) {
        PendingCallbackEvent event;
        event.type = PendingCallbackEvent::Type::DATA_RECEIVED;
        event.data.data = data;
        event.data.more_data = more_data;
        pending_callback_events_.push_back(std::move(event));
    });

    connection_.setIncomingCallCallback([this](const std::string& from) {
        if (on_incoming_call_) {
            on_incoming_call_(from);
        }
    });

    connection_.setPeerClosedCallback([this]() {
        if (on_peer_closed_) {
            on_peer_closed_();
        }
    });

    connection_.setLocalCloseCallback([this]() {
        if (on_local_close_) {
            on_local_close_();
        }
    });

    // Forward internal state changes (like PROBING → CONNECTING)
    connection_.setStateChangedCallback([this](ConnectionState state, const std::string& info) {
        notifyConnectionChanged(state, info);
    });

    // This internal edge must exist even when a frontend does not subscribe to
    // teardown notifications. A response generated earlier in the same modem RX
    // callback can be sitting in tx_queue_ when a later concatenated DISCONNECT
    // activates the close quarantine. Purge that stale response before tick()
    // hands anything to the physical frontend.
    connection_.setDisconnectTeardownCallback([this](bool active) {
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
}

std::string ProtocolEngine::getLocalCallsign() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getLocalCallsign();
}

void ProtocolEngine::setAutoAccept(bool auto_accept) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setAutoAccept(auto_accept);
}

void ProtocolEngine::setAnswerProbes(bool answer) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setAnswerProbes(answer);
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
    connection_.setStationIdCallback(std::move(cb));
}

void ProtocolEngine::setStationIdLeadCallback(Connection::StationIdLeadCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setStationIdLeadCallback(std::move(cb));
}

void ProtocolEngine::setTransmitConnectAckToneCallback(
    Connection::TransmitConnectAckToneCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setTransmitConnectAckToneCallback(std::move(cb));
}

void ProtocolEngine::setExpectConnectAckToneCallback(Connection::ExpectConnectAckToneCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setExpectConnectAckToneCallback(std::move(cb));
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

bool ProtocolEngine::endCloseGraceForPing() {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.endCloseGraceForPing();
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
    bool result = connection_.connect(remote_call);
    if (result) {
        // Connection now starts with PROBING state (fast presence check)
        notifyConnectionChanged(ConnectionState::PROBING, remote_call);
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
        connection_.abort();
        tx_queue_.clear();
        defer_tx_ = false;
    }
    dispatchPendingCallbacks();
}

void ProtocolEngine::abortTxNow() {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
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
        result = connection_.sendMessage(text);
    }
    dispatchPendingCallbacks();
    return result;
}

bool ProtocolEngine::sendBinary(const Bytes& data) {
    bool result = false;
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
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
        result = connection_.sendFile(filepath);
    }
    dispatchPendingCallbacks();
    return result;
}

void ProtocolEngine::setReceiveDirectory(const std::string& dir) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setReceiveDirectory(dir);
}

void ProtocolEngine::cancelFileTransfer() {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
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
    connection_.setFileProgressCallback(std::move(cb));
}

void ProtocolEngine::setFileReceivedCallback(FileReceivedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setFileReceivedCallback(std::move(cb));
}

void ProtocolEngine::setFileSentCallback(FileSentCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setFileSentCallback(std::move(cb));
}

void ProtocolEngine::onRxData(const Bytes& data, bool physical_turn_complete) {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);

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
    connection_.onAcceptedOFDMDataSync(sync_correlation);
}

bool ProtocolEngine::onToneBurstAck(
    const ultra::waveform::tone_burst_ack::ToneBurstAckDetection& detection) {
    bool consumed = false;
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
        consumed = connection_.onToneBurstAck(detection);
    }
    dispatchPendingCallbacks();
    return consumed;
}

bool ProtocolEngine::isToneBurstAckCandidatePlausible(
    const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload) const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.isToneBurstAckCandidatePlausible(payload);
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
        connection_.onBurstGroupReceived(group_seq, frames, all_ok, quality, frame_mask,
                                         group_size, geometry_proven);
    }
    dispatchPendingCallbacks();
}

void ProtocolEngine::setBurstFrameTemporalCvs(const std::vector<float>& tcv) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setBurstFrameTemporalCvs(tcv);
}

void ProtocolEngine::setBurstFrameEvms(const std::vector<float>& evm_db,
                                       const std::vector<FrameCarrierReadings>& carriers) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setBurstFrameEvms(evm_db, carriers);
}

void ProtocolEngine::onAnchoredBurstNoGroup(bool payload_seen) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.noteAnchoredBurstNoGroup(payload_seen);
}

void ProtocolEngine::onBurstOutcomeUnknown() {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.noteBurstOutcomeUnknown();
}

void ProtocolEngine::onDescriptorModeChange(Modulation mod, CodeRate rate,
                                            int cw_per_frame) {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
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
    connection_.resetStats();
}

void ProtocolEngine::reset() {
    {
        std::lock_guard<ProtocolEngineMutex> lock(mutex_);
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
    connection_.setPreferredMode(mode);
}

void ProtocolEngine::setModeCapabilities(uint8_t caps) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setModeCapabilities(caps);
}

bool ProtocolEngine::isPhyMaskV1Negotiated() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.isPhyMaskV1Negotiated();
}

void ProtocolEngine::setNarrowbandOverride(WaveformMode mode) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setNarrowbandOverride(mode);
}

void ProtocolEngine::setForcedModulation(Modulation mod) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setForcedModulation(mod);
}

void ProtocolEngine::setForcedCodeRate(CodeRate rate) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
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
    connection_.setSoftCombiningHARQ(enable);
}

fec::SoftCombineBuffer* ProtocolEngine::softCombineBuffer() {
    return connection_.softCombineBuffer();
}

void ProtocolEngine::setModeNegotiatedCallback(ModeNegotiatedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setModeNegotiatedCallback(std::move(cb));
}

void ProtocolEngine::setConnectWaveformChangedCallback(ConnectWaveformChangedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setConnectWaveformChangedCallback(std::move(cb));
}

void ProtocolEngine::setPhyMaskV1NegotiatedCallback(PhyMaskV1NegotiatedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setPhyMaskV1NegotiatedCallback(std::move(cb));
}

void ProtocolEngine::setHandshakeConfirmedCallback(HandshakeConfirmedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setHandshakeConfirmedCallback(std::move(cb));
}

WaveformMode ProtocolEngine::getConnectWaveform() const {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    return connection_.getConnectWaveform();
}

void ProtocolEngine::setInitialConnectWaveform(WaveformMode mode) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setInitialConnectWaveform(mode);
}

// --- Adaptive Data Mode ---

void ProtocolEngine::setMeasuredSNR(float snr_db, SNRSource source, bool data_aided) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setMeasuredSNR(snr_db, source, data_aided);
}

void ProtocolEngine::setWaveformCrossingCallback(Connection::WaveformCrossingCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setWaveformCrossingCallback(std::move(cb));
}

void ProtocolEngine::setRobustControlOnceCallback(std::function<void(Modulation)> cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setRobustControlOnceCallback(std::move(cb));
}

void ProtocolEngine::setLightControlOnceCallback(std::function<void()> cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setLightControlOnceCallback(std::move(cb));
}

void ProtocolEngine::setOwnTxReleaseMs(uint32_t ms) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setOwnTxReleaseMs(ms);
}

void ProtocolEngine::setPeerTxReleaseCallback(std::function<void(uint32_t)> cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setPeerTxReleaseCallback(std::move(cb));
}

void ProtocolEngine::setSessionAddressesCallback(Connection::SessionAddressesCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setSessionAddressesCallback(std::move(cb));
}

void ProtocolEngine::setSessionCallsignsCallback(Connection::SessionCallsignsCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setSessionCallsignsCallback(std::move(cb));
}

void ProtocolEngine::setRxRungPriorCallback(Connection::RxRungPriorCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setRxRungPriorCallback(std::move(cb));
}

void ProtocolEngine::noteRxMcDpskModulation(Modulation mod) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.noteRxMcDpskModulation(mod);
}

void ProtocolEngine::noteRxMcDpskGeometry(int cw_count) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.noteRxMcDpskGeometry(cw_count);
}

void ProtocolEngine::noteBurstWindowAnchor(uint8_t epoch, uint16_t base_low) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.noteBurstWindowAnchor(epoch, base_low);
}

void ProtocolEngine::noteRxMcDpskMargin(bool upper_rung_margin) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.noteRxMcDpskMargin(upper_rung_margin);
}

void ProtocolEngine::noteRxFrameMcDpsk(bool mcdpsk, Modulation mcdpsk_mod) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.noteRxFrameMcDpsk(mcdpsk, mcdpsk_mod);
}

void ProtocolEngine::noteRxWaveform(WaveformMode mode) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.noteRxWaveform(mode);
}

void ProtocolEngine::noteRxMcDpskFrameLost(int modulation) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.noteRxMcDpskFrameLost(modulation);
}

void ProtocolEngine::onMcDpskBurstTailLost(int frames_delivered) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.noteMcDpskBurstTailLost(frames_delivered);
}

void ProtocolEngine::setPhysicalChannelStats(float mean_db, float spread_db,
                                             uint32_t n) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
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
    connection_.setChannelQuality(snr_db, fading_index, source, data_aided, physical_db);
}

void ProtocolEngine::setChannelCoherence(float coherence_score, float doppler_hz,
                                         bool valid) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setChannelCoherence(coherence_score, doppler_hz, valid);
}

void ProtocolEngine::setRxLevelVerdict(int verdict, uint32_t seq) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setRxLevelVerdict(verdict, seq);
}

void ProtocolEngine::noteBurstChannelMeasured() {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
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
    connection_.setDataModeChangedCallback(std::move(cb));
}

void ProtocolEngine::setTransmitBurstCallback(TransmitBurstCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setTransmitBurstCallback(std::move(cb));
}

void ProtocolEngine::setPingTxCallback(PingTxCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setPingTxCallback(std::move(cb));
}

void ProtocolEngine::setPingReceivedCallback(PingReceivedCallback cb) {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.setPingReceivedCallback(std::move(cb));
}

void ProtocolEngine::onPingReceived() {
    std::lock_guard<ProtocolEngineMutex> lock(mutex_);
    connection_.onPongReceived();
}

} // namespace protocol
} // namespace ultra
