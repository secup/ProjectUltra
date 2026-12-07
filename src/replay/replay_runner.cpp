#include "replay/replay_runner.hpp"

#include "fec/soft_combine.hpp"
#include "gui/modem/modem_engine.hpp"
#include "gui/modem/station_action.hpp"
#include "io/wav_io.hpp"
#include "protocol/frame_v2.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <thread>
#include <vector>

namespace ultra::replay {
namespace {

using ultra::gui::DecodeResult;
using ultra::gui::ModemEngine;
namespace v2 = ultra::protocol::v2;

std::string fnv1a64Hex(const std::vector<uint8_t>& bytes) {
    uint64_t h = 0xcbf29ce484222325ULL;
    for (uint8_t b : bytes) {
        h ^= b;
        h *= 0x100000001b3ULL;
    }
    char buf[17];
    std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(h));
    return buf;
}

// The mode the receiver held when it delivered a frame: the engine's waveform and its active
// decoder's constellation and rate (a burst descriptor or an MC-DPSK rung retry moves those
// without the protocol, so the engine's data mode alone would mislabel them). A frame the decode
// reports as MC-DPSK (handshake and control frames, MC-DPSK session data) is labelled MC-DPSK at
// the constellation it decoded at: an idle engine's waveform is the session one it would enter.
ModeSpec modeOf(const ModemEngine& modem, int64_t t_ms, const DecodeResult* result = nullptr,
                bool mcdpsk = false) {
    ModeSpec mode;
    mode.t_ms = t_ms;
    mode.waveform = modem.getWaveformMode();
    mode.has_waveform = true;
    mode.modulation = modem.getDecoderModulation();
    mode.has_modulation = true;
    mode.code_rate = modem.getDecoderCodeRate();
    mode.has_code_rate = true;
    if (mcdpsk || (result && result->decoded_mcdpsk)) {
        mode.waveform = protocol::WaveformMode::MC_DPSK;
        if (result && result->decoded_mcdpsk_mod != Modulation::AUTO) {
            mode.modulation = result->decoded_mcdpsk_mod;
        }
    }
    return mode;
}

void fillHeader(FrameObservation& frame, const Bytes& data) {
    auto header = v2::parseHeader(data);
    if (header.valid) {
        frame.frame_seq = header.seq;
        frame.has_frame_seq = true;
        frame.frame_type = v2::frameTypeToString(header.type);
        frame.payload_len = header.payload_len;
        frame.total_cw = header.total_cw;
    }
}

std::filesystem::path audioPathForSide(const Bundle& bundle, const std::string& side) {
    if (side == "rx") {
        return bundle.rx_audio_path;
    }
    if (side == "tx") {
        return bundle.tx_audio_path;
    }
    throw std::runtime_error("audio side must be rx or tx");
}

} // namespace

ReplayTimeline runReplay(const Bundle& bundle,
                         const ParsedTimeline& live,
                         const ReplayOptions& options) {
    ReplayTimeline replay;
    const auto audio_path = audioPathForSide(bundle, options.audio_side);
    if (!std::filesystem::exists(audio_path)) {
        throw std::runtime_error("selected audio file is missing: " + audio_path.string());
    }

    auto wav = tools::io::loadWavMono48k(audio_path.string());
    if (wav.samples_48k.empty()) {
        replay.warnings.push_back("selected audio file has no samples; replay produced no frames");
        return replay;
    }
    if (wav.source_rate != tools::io::kWavTargetSampleRate) {
        replay.warnings.push_back("audio was resampled to 48 kHz for replay");
    }

    // The station's receiver as ultra_gui runs it (ModemEngine: both dual-listen decoders, the
    // engine's MC-DPSK profile, geometry and delivery rules), in synchronous mode: every block is
    // fed and processed on this thread, in order - no decode thread, no scheduling.
    ModemEngine modem;
    modem.setSynchronousMode(true);
    if (!bundle.local_call.empty()) {
        // The GUI labels its modem with its callsign, and the label filters what it delivers.
        modem.setLogPrefix(bundle.local_call);
        modem.setLocalCallsign(bundle.local_call);
    } else {
        replay.warnings.push_back(
            "manifest has no local_call: the replay delivers frames addressed to any station");
    }
    fec::SoftCombineBuffer harq;  // the GUI hands its modem the connection's chase buffer
    modem.setSoftCombineBuffer(&harq);

    int64_t now_ms = bundle.audio_start_t_ms;
    std::optional<DecodeResult> last_result;
    modem.setDecodeObserver([&](const DecodeResult& r) { last_result = r; });
    modem.setRawDataCallback([&](const Bytes& data, bool /*physical_turn_complete*/) {
        FrameObservation frame;
        frame.origin = FrameObservation::Origin::Replay;
        frame.t_ms = now_ms;
        frame.mode = modeOf(modem, now_ms, last_result ? &*last_result : nullptr);
        frame.source_event = "replay.frame";
        frame.frame_bytes = static_cast<int>(data.size());
        frame.payload_hash = fnv1a64Hex(data);
        if (last_result) {
            frame.cw_ok = last_result->codewords_ok;
            frame.cw_failed = last_result->codewords_failed;
            frame.snr_db = last_result->snr_db;
            frame.cfo_hz = last_result->cfo_hz;
            frame.sync_corr = last_result->sync_correlation;
            last_result.reset();
        }
        fillHeader(frame, data);
        replay.frames.push_back(std::move(frame));
    });
    modem.setBurstGroupCallback([&](uint16_t group_seq, const std::vector<Bytes>& frames,
                                    bool all_ok, float /*quality*/, uint16_t frame_mask,
                                    uint8_t group_size, bool geometry_proven) {
        // One line for the group itself (a group abandoned with no member decoded has no
        // member lines): its size, decoded count, mask and whether its geometry was proven.
        {
            FrameObservation group;
            group.origin = FrameObservation::Origin::Replay;
            group.t_ms = now_ms;
            group.mode = modeOf(modem, now_ms);
            group.source_event = "replay.burst_group";
            group.frame_type = "GROUP";
            group.burst_group = group_seq;
            group.decode_failed = !all_ok;
            group.total_cw = group_size;
            group.cw_ok = static_cast<int>(frames.size());
            group.cw_failed = std::max(0, static_cast<int>(group_size) - static_cast<int>(frames.size()));
            group.payload_hash = fnv1a64Hex({static_cast<uint8_t>(frame_mask & 0xFFu),
                                             static_cast<uint8_t>(frame_mask >> 8),
                                             static_cast<uint8_t>(geometry_proven ? 1 : 0)});
            replay.frames.push_back(std::move(group));
        }
        // `frames` holds the decoded members only, in order; `frame_mask` bit i says member i
        // decoded (16 bits, the tone-ACK mask width: members past it are decoded ones only).
        const size_t members = std::max<size_t>(group_size, frames.size());
        size_t next_frame = 0;
        for (size_t i = 0; i < members; ++i) {
            FrameObservation frame;
            frame.origin = FrameObservation::Origin::Replay;
            frame.t_ms = now_ms;
            frame.mode = modeOf(modem, now_ms);
            frame.source_event = "replay.burst_group";
            frame.burst_group = group_seq;
            frame.burst_index = static_cast<int>(i);
            const bool ok = next_frame < frames.size() &&
                            (i >= 16 || ((frame_mask >> i) & 1u) != 0);
            frame.decode_failed = !ok;
            if (ok) {
                const Bytes& data = frames[next_frame++];
                frame.frame_bytes = static_cast<int>(data.size());
                frame.payload_hash = fnv1a64Hex(data);
                fillHeader(frame, data);
            }
            replay.frames.push_back(std::move(frame));
        }
    });
    // The tone-ACK monitor's detections (the sender's receive path); no acceptance predicate:
    // the connection's plausibility check is protocol state the replay does not have. Hooked
    // where the front ends hook Connection::onToneBurstAck (wireModemToProtocol); each detection
    // is recorded twice: as a TONE_ACK / TONE_NACK frame (hashed payload) and field by field in
    // tone_acks.
    modem.setToneBurstAckCallback(
        [&](const waveform::tone_burst_ack::ToneBurstAckDetection& d) {
            FrameObservation frame;
            frame.origin = FrameObservation::Origin::Replay;
            frame.t_ms = now_ms;
            frame.mode = modeOf(modem, now_ms);
            frame.source_event = "replay.tone_ack";
            frame.frame_type =
                d.payload.type == waveform::tone_burst_ack::AckType::Nack ? "TONE_NACK" : "TONE_ACK";
            frame.frame_seq = d.payload.group_seq;
            frame.has_frame_seq = true;
            const std::vector<uint8_t> fields = {
                d.payload.group_seq,
                static_cast<uint8_t>(d.payload.frame_mask & 0xFFu),
                static_cast<uint8_t>(d.payload.frame_mask >> 8),
                d.payload.rate_hint,
                static_cast<uint8_t>(d.payload.type),
                d.payload.drive_advisory,
                d.payload.move_epoch,
                static_cast<uint8_t>(d.symbol_ms_used & 0xFFu),
                static_cast<uint8_t>(d.hamming_corrected_blocks & 0xFF)};
            frame.payload_hash = fnv1a64Hex(fields);
            frame.cfo_hz = d.frequency_offset_hz;
            replay.frames.push_back(std::move(frame));

            ToneAckObservation ack;
            ack.t_ms = now_ms;
            ack.stream_offset = d.detected_stream_offset;
            ack.nack = d.payload.type == waveform::tone_burst_ack::AckType::Nack;
            ack.group_seq = d.payload.group_seq;
            ack.frame_mask = d.payload.frame_mask;
            ack.rate_hint = d.payload.rate_hint;
            ack.rung_cmd = d.payload.rung_cmd;
            ack.drive_advisory = d.payload.drive_advisory;
            ack.move_epoch = d.payload.move_epoch;
            ack.symbol_ms = static_cast<int>(d.symbol_ms_used);
            ack.hamming_corrected_blocks = d.hamming_corrected_blocks;
            replay.tone_acks.push_back(ack);
        });
    modem.setPingObserver([&](float snr_db, float cfo_hz) {
        FrameObservation frame;
        frame.origin = FrameObservation::Origin::Replay;
        frame.t_ms = now_ms;
        frame.mode = modeOf(modem, now_ms, nullptr, /*mcdpsk=*/true);  // a PING is the connect chirp
        frame.source_event = "replay.ping";
        frame.frame_type = "PING";
        frame.snr_db = snr_db;
        frame.cfo_hz = cfo_hz;
        replay.frames.push_back(std::move(frame));
    });

    // A session already connected when the audio starts (a fixture, a mid-session capture):
    // join it as the GUI's --monitor mode does.
    const ModeSpec& initial = live.initial_mode;
    if (initial.has_connected && initial.connected) {
        if (!bundle.local_call.empty() && !bundle.peer_call.empty()) {
            modem.setMcDpskSessionAddresses(v2::hashCallsign(bundle.local_call),
                                            v2::hashCallsign(bundle.peer_call));
        }
        modem.joinConnectedSession(
            initial.has_waveform ? initial.waveform : protocol::WaveformMode::MC_DPSK,
            initial.has_modulation ? initial.modulation : Modulation::DQPSK,
            initial.has_code_rate ? initial.code_rate : CodeRate::R1_4);
    }

    // What StationCore and wireModemToProtocol do to the modem for each protocol event (the
    // station's own TX side - PONG, ACKs, CONNECT_ACK - is not replayed: only its receiver).
    const gui::StationAddresses addresses =
        gui::stationAddressesFor(bundle.local_call, bundle.peer_call);
    size_t next_action = 0;
    size_t next_mode = 0;
    auto applyDue = [&](int64_t t_ms) {
        while (next_action < live.actions.size() &&
               live.actions[next_action].t_ms + options.action_delay_ms <= t_ms) {
            gui::applyStationAction(modem, live.actions[next_action], addresses);
            ++next_action;
        }
        // The report's mode timeline (what the journal said, as the replay reached it).
        while (next_mode < live.mode_events.size() && live.mode_events[next_mode].t_ms <= t_ms) {
            replay.mode_events.push_back(live.mode_events[next_mode]);
            ++next_mode;
        }
    };

    const size_t block_samples = std::max<size_t>(1, options.block_samples);
    const size_t drain_samples = static_cast<size_t>(
        (static_cast<int64_t>(std::max(0, options.drain_ms)) *
         static_cast<int64_t>(tools::io::kWavTargetSampleRate)) / 1000);
    const size_t total_samples = wav.samples_48k.size() + drain_samples;

    size_t cursor = 0;
    std::vector<float> block;
    block.reserve(block_samples);

    while (cursor < total_samples) {
        now_ms = bundle.audio_start_t_ms +
            static_cast<int64_t>((cursor * 1000ull) / tools::io::kWavTargetSampleRate);
        applyDue(now_ms);

        const size_t count = std::min(block_samples, total_samples - cursor);
        block.assign(count, 0.0f);
        for (size_t i = 0; i < count; ++i) {
            const size_t idx = cursor + i;
            if (idx < wav.samples_48k.size()) {
                block[i] = wav.samples_48k[idx];
            }
        }

        modem.feedAudio(block.data(), block.size());
        modem.processRxBuffer();
        cursor += count;

        if (options.realtime) {
            const auto sleep_us = static_cast<int64_t>(
                (count * 1000000ull) / tools::io::kWavTargetSampleRate);
            std::this_thread::sleep_for(std::chrono::microseconds(sleep_us));
        }
    }

    if (next_action < live.actions.size()) {
        replay.warnings.push_back(
            std::to_string(live.actions.size() - next_action) +
            " station actions occurred after available audio and were not applied");
    }
    return replay;
}

} // namespace ultra::replay
