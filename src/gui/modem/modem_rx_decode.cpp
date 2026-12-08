// ModemEngine RX Decode Implementation
// Frame delivery and notification helpers

#include "modem_engine.hpp"
#include "diagnostics/diagnostics_recorder.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/logging.hpp"

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;

// ============================================================================
// FRAME DELIVERY AND NOTIFICATION
// ============================================================================

bool ModemEngine::deliverFrame(const DecodeResult& result) {
    const Bytes& frame_data = result.frame_data;
    // Prefer the LIVE local callsign (tracks runtime MYCALL changes); fall back to the logging
    // label only when it was never set (preserves prior GUI behavior where label == callsign).
    // Using the stale label here silently dropped inbound frames addressed to the operator's
    // current callsign when it diverged from the config label (BUG-CALLSIGN-FILTER).
    const std::string local_call =
        !filter_callsign_.empty()
            ? filter_callsign_
            : ((log_prefix_.empty() || log_prefix_ == "MODEM") ? std::string{} : log_prefix_);
    auto header = v2::parseHeader(frame_data);
    if (header.valid && !v2::isAddressedToCallsign(header, local_call)) {
        LOG_MODEM(TRACE, "[%s] deliverFrame: dropping frame for different station",
                  log_prefix_.c_str());
        return false;
    }

    char fields[256];
    std::snprintf(fields, sizeof(fields),
                  "{\"snr_db\":%.1f,\"cfo_hz\":%.1f,"
                  "\"cw_ok\":%d,\"cw_failed\":%d,"
                  "\"snr_source\":\"%s\"}",
                  result.snr_db, result.cfo_hz,
                  result.codewords_ok, result.codewords_failed,
                  snrSourceToString(result.snr_source));
    ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
        "phy", "frame.rx", fields);

    LOG_MODEM(INFO, "[%s] deliverFrame: %zu bytes, callback=%s",
              log_prefix_.c_str(), frame_data.size(),
              raw_data_callback_ ? "set" : "NOT SET");

    updateStats([](LoopbackStats& s) {
        s.frames_received++;
        s.synced = true;
    });

    if (rx_frame_waveform_cb_) {
        rx_frame_waveform_cb_(result.decoded_mcdpsk, result.decoded_mcdpsk_mod);
    }
    if (raw_data_callback_) {
        raw_data_callback_(frame_data, result.physical_turn_complete);
    }

    last_rx_complete_time_ = std::chrono::steady_clock::now();
    return true;
}

void ModemEngine::notifyFrameParsed(const Bytes& frame_data, protocol::v2::FrameType frame_type) {
    if (!status_callback_) return;

    std::string type_str;
    switch (frame_type) {
        case v2::FrameType::PROBE: type_str = "PROBE"; break;
        case v2::FrameType::PROBE_ACK: type_str = "PROBE_ACK"; break;
        case v2::FrameType::CONNECT: type_str = "CONNECT"; break;
        case v2::FrameType::CONNECT_ACK: type_str = "CONNECT_ACK"; break;
        case v2::FrameType::DISCONNECT: type_str = "DISCONNECT"; break;
        case v2::FrameType::DATA: type_str = "DATA"; break;
        case v2::FrameType::ACK: type_str = "ACK"; break;
        case v2::FrameType::NACK: type_str = "NACK"; break;
        default: type_str = "FRAME"; break;
    }

    // Try parsing for more details
    auto connect = v2::ConnectFrame::deserialize(frame_data);
    if (connect) {
        // Shown only (the RX log): off the air, in the callsign alphabet (INV-OFFAIR-001).
        std::string src = displaySafeCallsign(connect->getSrcCallsign());
        if (src.empty()) {
            src = "UNKNOWN";
        }
        // The frame names only its sender; the receiver is this station (hash-addressed CONNECT_ACK
        // / NAK carry no destination callsign): its log prefix, else UNKNOWN.
        const std::string dst =
            (!log_prefix_.empty() && log_prefix_ != "MODEM") ? log_prefix_ : std::string("UNKNOWN");

        status_callback_("[" + type_str + "] " + src + " -> " + dst);
        return;
    }

    auto data = v2::DataFrame::deserialize(frame_data);
    if (data && !data->payload.empty()) {
        return;
    }

    if (frame_type == v2::FrameType::ACK ||
        frame_type == v2::FrameType::NACK ||
        type_str == "FRAME") {
        return;
    }

    status_callback_("[" + type_str + "] Received");
}

void ModemEngine::updateStats(std::function<void(LoopbackStats&)> updater) {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    updater(stats_);
}

} // namespace gui
} // namespace ultra
