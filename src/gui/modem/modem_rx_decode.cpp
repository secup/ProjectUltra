// ModemEngine RX Decode Implementation
// Frame delivery and notification helpers

#include "modem_engine.hpp"
#include "diagnostics/diagnostics_recorder.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/logging.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <variant>

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;

// ============================================================================
// FRAME DELIVERY AND NOTIFICATION
// ============================================================================

bool ModemEngine::framePeerEvidence(const DecodeResult& result) const {
    const std::string local_call = filter_callsign_.str();
    if (local_call.empty()) return true;
    const auto header = v2::parseHeader(result.frame_data);
    if (!header.valid) return true;  // compact: the session pair's CRC
    if (header.dst_hash != v2::hashCallsign(local_call)) return false;  // another's, or broadcast
    const uint32_t peer = mcdpsk_peer_hash_.load(std::memory_order_relaxed);
    // In a session the peer is known: a third station calling this one is not it. Before the
    // session (the handshake) the frame addressed here is the caller's or the called station's.
    return !(connected_.load(std::memory_order_relaxed) && peer != 0 && header.src_hash != peer);
}

namespace {
// A frame's own fading evidence as journal fields (INV-FADING-EVIDENCE-001), empty when it measured
// none: ff_index / ff_freq / ff_temp (the waveform's index and its terms), ff_z (the temporal term
// against its no-fading null), ff_zd / ff_zsd / ff_zsk (the design channel's z: mean, spread, skew), ff_k / ff_nc
// (symbols, carriers), coh / dop (the decoder's Doppler verdict at the frame).
std::string fadingEvidenceJournalFields(const FadingEvidence& ff) {
    if (!ff.measured) return {};
    std::string out;
    char buf[40];
    auto put = [&](const char* key, float v, int decimals) {
        if (!std::isfinite(v)) return;
        std::snprintf(buf, sizeof(buf), ",\"%s\":%.*f", key, decimals, static_cast<double>(v));
        out += buf;
    };
    put("ff_index", ff.index, 3);
    put("ff_freq", ff.frequency, 3);
    put("ff_temp", ff.temporal, 3);
    put("ff_z", ff.temporal_z, 2);
    put("ff_zd", ff.temporal_z_design, 2);
    put("ff_zsd", ff.temporal_z_design_sd, 2);
    put("ff_zsk", ff.temporal_z_design_skew, 2);
    if (ff.symbols > 0) out += ",\"ff_k\":" + std::to_string(ff.symbols);
    if (ff.carriers > 0) out += ",\"ff_nc\":" + std::to_string(ff.carriers);
    if (ff.coherence_valid) {
        put("coh", ff.coherence_score, 3);
        put("dop", ff.doppler_hz, 2);
    }
    return out;
}
}  // namespace

rx_event::FrameEvidence ModemEngine::frameEvidenceOf(const DecodeResult& result) {
    rx_event::FrameEvidence ev;
    ev.decoded = result.success;
    ev.fading = result.frame_fading;
    ev.channel = result.channel_snr;
    ev.mcdpsk = result.decoded_mcdpsk;
    ev.mcdpsk_mod = result.decoded_mcdpsk_mod;
    if (result.has_evm_snr_db && std::isfinite(result.evm_snr_db)) ev.evm_snr_db = result.evm_snr_db;
    ev.carriers = result.frame_carriers;
    // -1 is the demodulator's "unmeasured"; a measured autocovariance may be slightly negative (as
    // finalizeGroupEvmSnr reads a member's).
    if (std::isfinite(result.pilot_temporal_autocov) && result.pilot_temporal_autocov > -0.5f) {
        ev.temporal_cv = result.pilot_temporal_autocov;
    }
    ev.codewords_ok = result.codewords_ok;
    ev.codewords_failed = result.codewords_failed;
    ev.frame_evidence = result.frame_evidence;
    ev.sync_correlation = result.sync_correlation;
    return ev;
}

bool ModemEngine::deliverFrame(const DecodeResult& result, const PendingRx& item) {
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

    SnrReading reading = frameSnrReading(result);
    if (item.source_fading_valid) reading.fading_index = item.source_fading;
    reading.frame_fading = result.frame_fading;
    const int64_t heard_ms = clock_.ms();
    // channel_db is the value a consumer acts on (a bound's edge when the reading is outside its
    // estimator's certified range); ch_status and ch_est_db say which, and what was read.
    char channel_field[112] = "";
    if (reading.channel.estimated()) {
        std::snprintf(channel_field, sizeof(channel_field),
                      ",\"channel_db\":%.1f,\"ch_status\":\"%s\",\"ch_est_db\":%.1f",
                      reading.channel.boundDb(),
                      snr_scale::channelStatusToString(reading.channel.status),
                      reading.channel.db);
    }
    // rx_sample: the station clock when the frame was delivered - the receive audio fed so far, so
    // the frame ends at or before that sample of the station's receive recording (`-rec`
    // <base>_rx.f32 holds exactly the fed samples). tools/rig_snr_truth.py places frames with it.
    // fading: the delivering decoder's reading (SnrReading::fading_index), absent when unmeasured.
    // fading: the delivering decoder's latched index (SnrReading::fading_index), absent when unmeasured;
    // ff_*: the frame's own evidence (fadingEvidenceJournalFields).
    std::string fading_field;
    if (std::isfinite(reading.fading_index)) {
        char latched[32];
        std::snprintf(latched, sizeof(latched), ",\"fading\":%.3f", reading.fading_index);
        fading_field = latched;
    }
    fading_field += fadingEvidenceJournalFields(reading.frame_fading);
    char fields[576];
    std::snprintf(fields, sizeof(fields),
                  "{\"snr_db\":%.1f,\"cfo_hz\":%.1f,"
                  "\"cw_ok\":%d,\"cw_failed\":%d,"
                  "\"snr_source\":\"%s\"%s%s,\"wf\":\"%s\",\"rx_sample\":%llu}",
                  result.snr_db, result.cfo_hz,
                  result.codewords_ok, result.codewords_failed,
                  snrSourceToString(result.snr_source), channel_field, fading_field.c_str(),
                  result.decoded_mcdpsk ? modulationToString(result.decoded_mcdpsk_mod) : "OFDM",
                  static_cast<unsigned long long>(item.rx_sample));
    ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
        "phy", "frame.rx", fields);

    LOG_MODEM(INFO, "[%s] deliverFrame: %zu bytes, callback=%s",
              log_prefix_.c_str(), frame_data.size(),
              (static_cast<bool>(rx_event_sink_) || static_cast<bool>(raw_data_callback_)) ? "set"
                                                                                           : "NOT SET");

    updateStats([](LoopbackStats& s) {
        s.frames_received++;
        s.synced = true;
    });
    if (reading.channel.estimated()) {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        heard_channel_ = {reading.channel, heard_ms};
    }

    rx_event::Frame frame;
    frame.data = frame_data;
    frame.physical_turn_complete = result.physical_turn_complete;
    frame.reading = reading;
    frame.evidence = frameEvidenceOf(result);
    frame.evidence.decoder = item.source_primary ? rx_event::FrameEvidence::Decoder::Primary
                                                 : rx_event::FrameEvidence::Decoder::Listener;
    frame.evidence.rx_ms = item.emit_ms;
    // The Doppler verdict of the decoder that decoded it, at capture (INV-RX-THREAD-001).
    frame.evidence.doppler_score = item.doppler_score;
    frame.evidence.doppler_hz = item.doppler_hz;
    frame.evidence.doppler_valid = item.doppler_valid;
    emitRxEvent(frame);

    last_rx_complete_ms_ = clock_.ms();
    return true;
}

namespace {
template <class... Ts>
struct Overloaded : Ts... {
    using Ts::operator()...;
};
template <class... Ts>
Overloaded(Ts...) -> Overloaded<Ts...>;
}  // namespace

// INV-RX-EVENT-001: the sink first, then the event's kind's callback (the views), in the order the
// per-kind callbacks fired before slice 5a (a frame: its waveform, then its bytes).
void ModemEngine::emitRxEvent(const rx_event::RxEvent& event) {
    if (const auto sink = rx_event_sink_.get()) (*sink)(event);
    std::visit(
        Overloaded{
            [&](const rx_event::Frame& e) {
                if (const auto cb = rx_frame_waveform_cb_.get()) (*cb)(e.evidence.mcdpsk, e.evidence.mcdpsk_mod);
                if (const auto cb = raw_data_callback_.get()) {
                    (*cb)(e.data, e.physical_turn_complete, e.reading);
                }
            },
            [](const rx_event::FrameFailed&) {},
            [&](const rx_event::Group& e) {
                if (const auto cb = burst_group_callback_.get()) {
                    (*cb)(e.group_seq, e.frames, e.all_ok, e.quality, e.frame_mask, e.group_size,
                          e.geometry_proven);
                }
            },
            [&](const rx_event::WaveformObserved& e) {
                if (const auto cb = rx_waveform_observed_cb_.get()) (*cb)(e.mode);
            },
            [&](const rx_event::DataSyncAccepted& e) {
                if (const auto cb = data_sync_accepted_callback_.get()) (*cb)(e.sync_correlation);
            },
            [&](const rx_event::AnchoredNoGroup& e) {
                if (const auto cb = anchored_no_group_cb_.get()) (*cb)(e.payload_seen);
            },
            [&](const rx_event::BurstOutcomeUnknown&) {
                if (const auto cb = burst_outcome_unknown_cb_.get()) (*cb)();
            },
            [&](const rx_event::McDpskFrameLost& e) {
                if (const auto cb = mcdpsk_frame_lost_cb_.get()) (*cb)(e.modulation);
            },
            [&](const rx_event::McDpskBurstTailLost& e) {
                if (const auto cb = mcdpsk_burst_tail_lost_cb_.get()) (*cb)(e.frames_delivered);
            },
            [&](const rx_event::McDpskMargin& e) {
                if (const auto cb = mcdpsk_margin_cb_.get()) (*cb)(e.upper_rung_margin);
            },
            [&](const rx_event::McDpskGeometry& e) {
                if (const auto cb = mcdpsk_geometry_cb_.get()) (*cb)(e.cw_count);
            },
            [&](const rx_event::DescriptorModeChange& e) {
                if (const auto cb = descriptor_mode_change_cb_.get()) (*cb)(e.mod, e.rate, e.cw_per_frame);
            },
            [&](const rx_event::BurstWindowAnchor& e) {
                if (const auto cb = burst_window_anchor_cb_.get()) (*cb)(e.epoch, e.base_low);
            },
        },
        event);
}

void ModemEngine::journalBurstGroupFrames(const StreamingDecoder& decoder, uint16_t group_seq,
                                          uint16_t frame_mask, uint8_t group_size) const {
    const auto& channel = decoder.getLastGroupChannelSnrFrames();
    const auto& evm = decoder.getLastGroupEvmSnrFrames();
    const auto& fading = decoder.getLastGroupFadingEvidenceFrames();
    const size_t n = std::max<size_t>(group_size, channel.size());
    const unsigned long long rx_sample = static_cast<unsigned long long>(clock_.samples());
    for (size_t i = 0; i < n && i < 16; ++i) {
        const bool ok = ((frame_mask >> i) & 1u) != 0;
        char channel_field[112] = "";
        if (i < channel.size() && channel[i].estimated()) {
            std::snprintf(channel_field, sizeof(channel_field),
                          ",\"channel_db\":%.1f,\"ch_status\":\"%s\",\"ch_est_db\":%.1f",
                          channel[i].boundDb(), snr_scale::channelStatusToString(channel[i].status),
                          channel[i].db);
        }
        char evm_field[32] = "";
        if (i < evm.size() && std::isfinite(evm[i])) {
            std::snprintf(evm_field, sizeof(evm_field), ",\"evm_db\":%.1f", evm[i]);
        }
        const std::string fading_field =
            i < fading.size() ? fadingEvidenceJournalFields(fading[i]) : std::string();
        char fields[512];
        std::snprintf(fields, sizeof(fields),
                      "{\"group_seq\":%u,\"idx\":%zu,\"n\":%u,\"ok\":%d%s%s%s,\"wf\":\"OFDM\","
                      "\"rx_sample\":%llu}",
                      static_cast<unsigned>(group_seq), i, static_cast<unsigned>(group_size), ok ? 1 : 0,
                      channel_field, evm_field, fading_field.c_str(), rx_sample);
        ultra::diagnostics::DiagnosticsRecorder::instance().emitText("phy", "burst.frame", fields);
    }
}

void ModemEngine::notifyFrameParsed(const Bytes& frame_data, protocol::v2::FrameType frame_type) {
    const auto status = status_callback_.get();
    if (!status) return;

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

        (*status)("[" + type_str + "] " + src + " -> " + dst);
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

    (*status)("[" + type_str + "] Received");
}

void ModemEngine::updateStats(std::function<void(LoopbackStats&)> updater) {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    updater(stats_);
}

} // namespace gui
} // namespace ultra
