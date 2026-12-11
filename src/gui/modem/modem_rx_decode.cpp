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
    // The station's LIVE callsign (setLocalCallsign; tracks runtime MYCALL changes), never the log
    // label: a label used as the address filter dropped frames addressed to the operator's current
    // callsign once it diverged from the label (BUG-CALLSIGN-FILTER), and every frame not addressed
    // to a monitor receiver named for its log (BUG-LOG-LABEL-ADDRESS-FILTER). No callsign: no filter.
    const std::string local_call = filter_callsign_.str();
    auto header = v2::parseHeader(frame_data);
    if (header.valid && !v2::isAddressedToCallsign(header, local_call)) {
        LOG_MODEM(TRACE, "[%s] deliverFrame: dropping frame for different station",
                  log_prefix_.c_str());
        return false;
    }

    const SnrReading reading = frameSnrReading(result);
    const int64_t heard_ms = clock_.ms();
    char channel_field[48] = "";
    if (reading.channel.estimated()) {
        std::snprintf(channel_field, sizeof(channel_field), ",\"channel_db\":%.1f",
                      reading.channel.boundDb());
    }
    char fields[288];
    std::snprintf(fields, sizeof(fields),
                  "{\"snr_db\":%.1f,\"cfo_hz\":%.1f,"
                  "\"cw_ok\":%d,\"cw_failed\":%d,"
                  "\"snr_source\":\"%s\"%s}",
                  result.snr_db, result.cfo_hz,
                  result.codewords_ok, result.codewords_failed,
                  snrSourceToString(result.snr_source), channel_field);
    ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
        "phy", "frame.rx", fields);

    LOG_MODEM(INFO, "[%s] deliverFrame: %zu bytes, callback=%s",
              log_prefix_.c_str(), frame_data.size(),
              raw_data_callback_ ? "set" : "NOT SET");

    updateStats([](LoopbackStats& s) {
        s.frames_received++;
        s.synced = true;
    });
    if (reading.channel.estimated()) {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        heard_channel_ = {reading.channel, heard_ms};
    }

    if (rx_frame_waveform_cb_) {
        rx_frame_waveform_cb_(result.decoded_mcdpsk, result.decoded_mcdpsk_mod);
    }
    if (raw_data_callback_) {
        raw_data_callback_(frame_data, result.physical_turn_complete, reading);
    }

    last_rx_complete_ms_ = clock_.ms();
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
            (log_prefix_.str() != "" && log_prefix_.str() != "MODEM") ? log_prefix_.str()
                                                                      : std::string("UNKNOWN");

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
