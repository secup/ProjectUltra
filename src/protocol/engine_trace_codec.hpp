#pragma once
// The bodies of the engine-trace records (engine_trace.hpp): one encode/decode pair per record kind
// that carries more than a scalar. The tap in ProtocolEngine encodes, the replay decodes; both sides
// use these, so they cannot drift apart.

#include "protocol/connection.hpp"
#include "protocol/engine_trace.hpp"
#include "waveform/tone_burst_ack/tone_burst_ack_monitor.hpp"

#include <cmath>
#include <vector>

namespace ultra {
namespace protocol {
namespace trace {

// ConfigSet bodies: u8 key, then the value.
enum class ConfigKey : uint8_t {
    EngineConfig = 1,         // the ConnectionConfig the trace starts from
    LocalCallsign = 2,        // str
    AutoAccept = 3,           // bool
    AnswerCalls = 4,          // bool
    PreferredMode = 5,        // u8 WaveformMode
    ModeCapabilities = 6,     // u8
    NarrowbandOverride = 7,   // u8 WaveformMode
    ForcedModulation = 8,     // u8 Modulation
    ForcedCodeRate = 9,       // u8 CodeRate
    SoftCombiningHarq = 10,   // bool
    // 11: reserved, was InitialConnectWaveform (no host ever set it; deleted 2026-12-11, Layer 8 slice 3)
    OwnTxReleaseMs = 12,      // u32
    HalfDuplexInteractive = 13,   // bool
    // 14: reserved, was TxPaprOffsetDb (never written; deleted 2026-12-11 with the PAPR correction, R27)
    ReceiveDirectory = 15,    // nothing: a path is never recorded (the replay uses a temp dir)
};

inline void encodeConnectionConfig(BodyWriter& w, const ConnectionConfig& c) {
    w.u32(c.arq.ack_timeout_ms).i32(c.arq.max_retries).u64(c.arq.window_size)
        .u32(c.arq.sack_delay_ms).u32(0);  // reserved: the retired ACK batch size
    w.u32(c.disconnect_timeout_ms).i32(c.connect_retries).boolean(c.auto_accept)
        .boolean(c.answer_calls).u8(c.mode_capabilities)
        .u8(static_cast<uint8_t>(c.preferred_mode)).u8(static_cast<uint8_t>(c.forced_modulation))
        .u8(static_cast<uint8_t>(c.forced_code_rate)).i32(c.fixed_frame_codewords)
        .i32(c.mc_dpsk_num_carriers).i32(c.mc_dpsk_samples_per_symbol);
}

inline ConnectionConfig decodeConnectionConfig(BodyReader& r) {
    ConnectionConfig c;
    c.arq.ack_timeout_ms = r.u32();
    c.arq.max_retries = r.i32();
    c.arq.window_size = static_cast<size_t>(r.u64());
    c.arq.sack_delay_ms = r.u32();
    (void)r.u32();  // reserved: the retired ACK batch size
    c.disconnect_timeout_ms = r.u32();
    c.connect_retries = r.i32();
    c.auto_accept = r.boolean();
    c.answer_calls = r.boolean();
    c.mode_capabilities = r.u8();
    c.preferred_mode = static_cast<WaveformMode>(r.u8());
    c.forced_modulation = static_cast<Modulation>(r.u8());
    c.forced_code_rate = static_cast<CodeRate>(r.u8());
    c.fixed_frame_codewords = r.i32();
    c.mc_dpsk_num_carriers = r.i32();
    c.mc_dpsk_samples_per_symbol = r.i32();
    return c;
}

inline void encodeTonePayload(BodyWriter& w, const waveform::tone_burst_ack::ToneBurstAckPayload& p) {
    w.u8(p.group_seq).u16(p.frame_mask).u8(p.rate_hint).u8(static_cast<uint8_t>(p.type))
        .u8(p.drive_advisory).u8(p.move_epoch).u8(p.rung_cmd);
}

inline waveform::tone_burst_ack::ToneBurstAckPayload decodeTonePayload(BodyReader& r) {
    waveform::tone_burst_ack::ToneBurstAckPayload p;
    p.group_seq = r.u8();
    p.frame_mask = r.u16();
    p.rate_hint = r.u8();
    p.type = static_cast<waveform::tone_burst_ack::AckType>(r.u8());
    p.drive_advisory = r.u8();
    p.move_epoch = r.u8();
    p.rung_cmd = r.u8();
    return p;
}

inline void encodeToneDetection(BodyWriter& w,
                                const waveform::tone_burst_ack::ToneBurstAckDetection& d) {
    encodeTonePayload(w, d.payload);
    w.u64(d.detected_stream_offset).f32(d.correlation_peak).f32(d.noise_ratio)
        .f32(d.min_symbol_confidence).i32(d.hamming_corrected_blocks).u32(d.symbol_ms_used)
        .f32(d.frequency_offset_hz).f32(d.frequency_prior_hz);
}

inline waveform::tone_burst_ack::ToneBurstAckDetection decodeToneDetection(BodyReader& r) {
    waveform::tone_burst_ack::ToneBurstAckDetection d;
    d.payload = decodeTonePayload(r);
    d.detected_stream_offset = r.u64();
    d.correlation_peak = r.f32();
    d.noise_ratio = r.f32();
    d.min_symbol_confidence = r.f32();
    d.hamming_corrected_blocks = r.i32();
    d.symbol_ms_used = r.u32();
    d.frequency_offset_hz = r.f32();
    d.frequency_prior_hz = r.f32();
    return d;
}

inline void encodeFloats(BodyWriter& w, const std::vector<float>& v) {
    w.u32(static_cast<uint32_t>(v.size()));
    for (const float x : v) w.f32(x);
}

inline std::vector<float> decodeFloats(BodyReader& r) {
    const uint32_t n = r.u32();
    std::vector<float> v;
    for (uint32_t i = 0; i < n && r.ok(); ++i) v.push_back(r.f32());
    return v;
}

inline void encodeCarrierReadings(BodyWriter& w, const std::vector<FrameCarrierReadings>& frames) {
    w.u32(static_cast<uint32_t>(frames.size()));
    for (const auto& f : frames) {
        w.u8(static_cast<uint8_t>(f.frame_mod)).u32(static_cast<uint32_t>(f.carriers.size()));
        for (const auto& c : f.carriers) w.f64(c.reading_db).f64(c.weight);
    }
}

inline std::vector<FrameCarrierReadings> decodeCarrierReadings(BodyReader& r) {
    const uint32_t n = r.u32();
    std::vector<FrameCarrierReadings> frames;
    for (uint32_t i = 0; i < n && r.ok(); ++i) {
        FrameCarrierReadings f;
        f.frame_mod = static_cast<Modulation>(r.u8());
        const uint32_t m = r.u32();
        for (uint32_t k = 0; k < m && r.ok(); ++k) {
            CarrierReading c;
            c.reading_db = r.f64();
            c.weight = r.f64();
            f.carriers.push_back(c);
        }
        frames.push_back(std::move(f));
    }
    return frames;
}

// DATA frames go through redactDataFrame; every other frame whole.
inline void encodeFrames(BodyWriter& w, const std::vector<Bytes>& frames) {
    w.u32(static_cast<uint32_t>(frames.size()));
    for (const auto& f : frames) w.bytes(redactDataFrame(f));
}

inline std::vector<Bytes> decodeFrames(BodyReader& r) {
    const uint32_t n = r.u32();
    std::vector<Bytes> frames;
    for (uint32_t i = 0; i < n && r.ok(); ++i) frames.push_back(r.bytes());
    return frames;
}

struct BurstGroupObs {
    uint16_t group_seq = 0;
    std::vector<Bytes> frames;
    bool all_ok = false;
    float quality = 0.0f;
    uint16_t frame_mask = 0;
    uint8_t group_size = 0;
    bool geometry_proven = false;

    void encode(BodyWriter& w) const {
        w.u16(group_seq);
        encodeFrames(w, frames);
        w.boolean(all_ok).f32(quality).u16(frame_mask).u8(group_size).boolean(geometry_proven);
    }
    static BurstGroupObs decode(BodyReader& r) {
        BurstGroupObs g;
        g.group_seq = r.u16();
        g.frames = decodeFrames(r);
        g.all_ok = r.boolean();
        g.quality = r.f32();
        g.frame_mask = r.u16();
        g.group_size = r.u8();
        g.geometry_proven = r.boolean();
        return g;
    }
};

struct ChannelQualityObs {
    float snr_db = 0.0f;
    float fading_index = 0.0f;
    SNRSource source = SNRSource::NONE;
    bool data_aided = false;
    // (Until 2026-12-11 an f32 physical_db followed: the connect pick's physical cap, deleted, R27.)

    void encode(BodyWriter& w) const {
        w.f32(snr_db).f32(fading_index).u8(static_cast<uint8_t>(source)).boolean(data_aided);
    }
    static ChannelQualityObs decode(BodyReader& r) {
        ChannelQualityObs o;
        o.snr_db = r.f32();
        o.fading_index = r.f32();
        o.source = static_cast<SNRSource>(r.u8());
        o.data_aided = r.boolean();
        return o;
    }
};

// A decoded frame's channel SNR (ProtocolEngine::addChannelSnr).
struct ChannelSnrObs {
    snr_scale::ChannelSnr channel;
    ReadingLevel level = ReadingLevel::Unknown;

    void encode(BodyWriter& w) const {
        w.f32(channel.db).f32(channel.lo_db).f32(channel.hi_db)
            .u8(static_cast<uint8_t>(channel.status)).u8(static_cast<uint8_t>(level));
    }
    static ChannelSnrObs decode(BodyReader& r) {
        ChannelSnrObs o;
        o.channel.db = r.f32();
        o.channel.lo_db = r.f32();
        o.channel.hi_db = r.f32();
        o.channel.status = static_cast<snr_scale::ChannelStatus>(r.u8());
        o.level = static_cast<ReadingLevel>(r.u8());
        return o;
    }
};

// One frame's own fading evidence (ProtocolEngine::noteFrameFadingEvidence): the whole
// FadingEvidence, so a later consumer of any field replays from today's traces.
struct FrameFadingObs {
    FadingEvidence evidence;
    uint64_t modem_ms = 0;
    bool decoded = false;
    bool above_knee = false;

    void encode(BodyWriter& w) const {
        const FadingEvidence& e = evidence;
        w.boolean(e.measured).f32(e.index).f32(e.frequency).f32(e.temporal).f32(e.temporal_z)
            .f32(e.temporal_z_design).f32(e.temporal_z_design_sd).f32(e.temporal_z_design_skew)
            .i32(e.symbols).i32(e.carriers).boolean(e.coherence_valid).f32(e.coherence_score)
            .f32(e.doppler_hz).u64(modem_ms).boolean(decoded).boolean(above_knee);
        // Appended 2026-12-12, written only when set: a record from before (and any frame without a
        // floor) keeps its exact bytes, so older traces replay unchanged.
        if (e.decision_cells != 0) w.i32(e.decision_cells);
    }
    static FrameFadingObs decode(BodyReader& r) {
        FrameFadingObs o;
        FadingEvidence& e = o.evidence;
        e.measured = r.boolean();
        e.index = r.f32();
        e.frequency = r.f32();
        e.temporal = r.f32();
        e.temporal_z = r.f32();
        e.temporal_z_design = r.f32();
        e.temporal_z_design_sd = r.f32();
        e.temporal_z_design_skew = r.f32();
        e.symbols = r.i32();
        e.carriers = r.i32();
        e.coherence_valid = r.boolean();
        e.coherence_score = r.f32();
        e.doppler_hz = r.f32();
        o.modem_ms = r.u64();
        o.decoded = r.boolean();
        o.above_knee = r.boolean();
        e.decision_cells = r.atEnd() ? 0 : r.i32();  // appended 2026-12-12: older traces, no floor
        return o;
    }
};

}  // namespace trace
}  // namespace protocol
}  // namespace ultra
