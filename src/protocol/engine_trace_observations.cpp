#include "protocol/engine_trace_observations.hpp"

#include "protocol/engine_trace_codec.hpp"
#include "protocol/engine_trace_decisions.hpp"

#include <cmath>
#include <limits>
#include <cstdio>

namespace ultra {
namespace protocol {
namespace trace {

namespace {

int popcount16(uint16_t v) {
    int n = 0;
    for (; v; v &= static_cast<uint16_t>(v - 1)) ++n;
    return n;
}

}  // namespace

std::vector<LinkObservation> extractObservations(const std::vector<Record>& records) {
    std::vector<LinkObservation> out;
    // The session's mode, carried from observation to observation.
    WaveformMode waveform = WaveformMode::MC_DPSK;
    Modulation mod = Modulation::AUTO;
    CodeRate rate = CodeRate::AUTO;
    int cw = 0;
    Impairments imp;  // the latest values persist: an estimator's verdict outlives its frame

    LinkObservation cur;  // what arrived since the previous ACK
    std::vector<float> evms;
    bool in_mcdpsk_frame = false;
    // An MC-DPSK frame's channel SNR (Kind::ChannelSnr, the dial scale, INV-SNR-SCALE-001): the
    // binding adds it with the frame's other feeds, before or after the frame's RxFrameMcDpsk
    // record, so it waits here for the frame it belongs to. (Until 2026-12-11 the ChannelQuality
    // record carried it as physical_db, deleted with the connect pick's physical cap, R27.)
    float mcdpsk_channel_db = std::numeric_limits<float>::quiet_NaN();
    auto attach_mcdpsk_channel = [&] {
        if (!in_mcdpsk_frame || cur.frames.empty() || !std::isfinite(mcdpsk_channel_db)) return;
        FrameSnr& f = cur.frames.back();
        f.channel_valid = true;
        f.channel_db = mcdpsk_channel_db;
        f.channel_src = ChannelSnrSource::McDpskPhysical;
        mcdpsk_channel_db = std::numeric_limits<float>::quiet_NaN();
    };

    auto reset_pending = [&] {
        cur = LinkObservation{};
        evms.clear();
        in_mcdpsk_frame = false;
        mcdpsk_channel_db = std::numeric_limits<float>::quiet_NaN();
    };
    reset_pending();

    for (const Record& rec : records) {
        BodyReader r(rec.body);
        switch (rec.kind) {
            case Kind::OutDataModeChanged: {
                mod = static_cast<Modulation>(r.u8());
                rate = static_cast<CodeRate>(r.u8());
                cw = r.i32();
                break;
            }
            case Kind::OutWaveformCrossing: {
                waveform = static_cast<WaveformMode>(r.u8());
                mod = static_cast<Modulation>(r.u8());
                rate = static_cast<CodeRate>(r.u8());
                cw = r.i32();
                if (waveform == WaveformMode::OFDM_CHIRP) cur.crossed_to_ofdm = true;
                break;
            }
            case Kind::OutModeNegotiated:
            case Kind::RxWaveform:
                waveform = static_cast<WaveformMode>(r.u8());
                break;
            case Kind::DescriptorModeChange: {
                mod = static_cast<Modulation>(r.u8());
                rate = static_cast<CodeRate>(r.u8());
                cw = r.i32();
                break;
            }
            case Kind::McDpskModulation:
                if (waveform == WaveformMode::MC_DPSK) mod = static_cast<Modulation>(r.u8());
                break;
            case Kind::RxLevelVerdict:
                cur.rx_level_valid = true;
                cur.rx_level_verdict = r.i32();
                break;
            case Kind::FrameEvms:
                evms = decodeFloats(r);
                cur.frame_evm_db = evms;
                cur.frame_carriers = decodeCarrierReadings(r);
                break;
            case Kind::FrameTemporalCvs:
                cur.frame_tcv = decodeFloats(r);
                break;
            case Kind::BurstChannelMeasured:
                cur.channel_measured = true;
                break;
            case Kind::BurstGroup: {
                const BurstGroupObs g = BurstGroupObs::decode(r);
                cur.event = ObservationEvent::OfdmGroup;
                cur.group_seq = g.group_seq;
                cur.frames_m = g.group_size;
                cur.mask = g.frame_mask;
                cur.delivered_k = static_cast<uint8_t>(popcount16(g.frame_mask));
                cur.all_ok = g.all_ok;
                cur.geometry_proven = g.geometry_proven;
                const size_t n = std::max<size_t>(g.group_size, evms.size());
                cur.frames.assign(n, FrameSnr{});
                for (size_t i = 0; i < n; ++i) {
                    FrameSnr& f = cur.frames[i];
                    f.decoded = i < 16 && ((g.frame_mask >> i) & 1u);
                    if (i < evms.size() && std::isfinite(evms[i])) {
                        f.decoding_valid = true;
                        f.decoding_db = evms[i];
                        f.decoding_src = DecodingSnrSource::OfdmEvm;
                    }
                    // The LTS meter's per-frame channel reading is not in the trace.
                    f.channel_src = ChannelSnrSource::OfdmLts;
                }
                break;
            }
            case Kind::AnchoredNoGroup:
                cur.event = ObservationEvent::AnchoredNoGroup;
                cur.payload_seen = r.boolean();
                break;
            case Kind::McDpskMargin:
                cur.upper_rung_margin = r.boolean();
                break;
            case Kind::RxFrameMcDpsk: {
                const bool mcdpsk = r.boolean();
                if (!mcdpsk) break;
                cur.event = ObservationEvent::McDpskFrames;
                cur.frames.push_back(FrameSnr{});
                in_mcdpsk_frame = true;
                attach_mcdpsk_channel();
                break;
            }
            case Kind::McDpskFrameLost:
                cur.event = ObservationEvent::McDpskFrames;
                cur.frames.push_back(FrameSnr{});
                in_mcdpsk_frame = false;
                break;
            case Kind::ChannelQuality: {
                const ChannelQualityObs q = ChannelQualityObs::decode(r);
                if (std::isfinite(q.fading_index)) {
                    imp.fading_valid = true;
                    imp.fading_index = q.fading_index;
                }
                if (in_mcdpsk_frame && !cur.frames.empty()) {
                    FrameSnr& f = cur.frames.back();
                    if (q.data_aided && std::isfinite(q.snr_db)) {
                        f.decoding_valid = true;
                        f.decoding_db = q.snr_db;
                        f.decoding_src = DecodingSnrSource::McDpskDataAided;
                    }
                }
                break;
            }
            case Kind::ChannelCoherence: {
                const float score = r.f32();
                const float doppler = r.f32();
                const bool valid = r.boolean();
                imp.coherence_valid = valid;
                imp.coherence_score = score;
                imp.doppler_valid = valid && std::isfinite(doppler);
                imp.doppler_hz = doppler;
                break;
            }
            case Kind::ChannelSnr: {
                const ChannelSnrObs c = ChannelSnrObs::decode(r);
                if (c.level != ReadingLevel::Ofdm &&
                    c.channel.status == snr_scale::ChannelStatus::Measured &&
                    std::isfinite(c.channel.db)) {
                    mcdpsk_channel_db = c.channel.db;
                    attach_mcdpsk_channel();
                }
                break;
            }
            case Kind::RxData:
                if (in_mcdpsk_frame && !cur.frames.empty()) {
                    FrameSnr& f = cur.frames.back();
                    f.decoded = true;
                    ++cur.delivered_k;
                    cur.frames_m = static_cast<uint8_t>(cur.frames.size());
                    in_mcdpsk_frame = false;
                }
                break;
            case Kind::OutContentFile:
            case Kind::OutContentMessage:
                cur.content_complete = true;
                break;
            case Kind::OutToneAck: {
                const auto p = decodeTonePayload(r);
                cur.ack_complete = r.boolean();
                cur.ack_word = static_cast<uint8_t>((p.rate_hint & 0x7) | ((p.rung_cmd & 0x3) << 3));
                cur.ack_nack = p.type == waveform::tone_burst_ack::AckType::Nack;
                cur.ack_advisory = p.drive_advisory;
                cur.ack_group = p.group_seq;
                if (cur.event == ObservationEvent::McDpskFrames) {
                    cur.frames_m = static_cast<uint8_t>(cur.frames.size());
                    cur.all_ok = cur.delivered_k == cur.frames_m;
                }
                cur.t_ms = rec.t_ms;
                cur.waveform = waveform;
                cur.mod = mod;
                cur.rate = rate;
                cur.cw = cw;
                cur.imp = imp;
                out.push_back(cur);
                reset_pending();
                break;
            }
            default:
                break;
        }
    }
    return out;
}

std::string describeObservation(const LinkObservation& o) {
    static const char* kEvent[] = {"ofdm-group", "anchored-no-group", "mcdpsk-frames", "other"};
    char head[256];
    std::snprintf(head, sizeof head, "%llu %s burst=%u %s %s %s cw=%d k=%u/%u mask=0x%04x proven=%d",
                  static_cast<unsigned long long>(o.t_ms), kEvent[static_cast<int>(o.event)],
                  o.group_seq, waveformModeToString(o.waveform), modulationToString(o.mod),
                  codeRateToString(o.rate), o.cw, o.delivered_k, o.frames_m, o.mask,
                  o.geometry_proven ? 1 : 0);
    std::string s = head;
    s += " snr=[";
    for (size_t i = 0; i < o.frames.size(); ++i) {
        const FrameSnr& f = o.frames[i];
        char cell[64];
        char ch[16] = "-";
        char dec[16] = "-";
        if (f.channel_valid) std::snprintf(ch, sizeof ch, "%.1f", f.channel_db);
        if (f.decoding_valid) std::snprintf(dec, sizeof dec, "%.1f", f.decoding_db);
        std::snprintf(cell, sizeof cell, "%s%s/%s%s", i ? " " : "", ch, dec, f.decoded ? "" : "x");
        s += cell;
    }
    s += "]";
    char tail[192];
    char fading[16] = "-";
    char coh[16] = "-";
    char dop[16] = "-";
    char lvl[16] = "-";
    if (o.imp.fading_valid) std::snprintf(fading, sizeof fading, "%.2f", o.imp.fading_index);
    if (o.imp.coherence_valid) std::snprintf(coh, sizeof coh, "%.2f", o.imp.coherence_score);
    if (o.imp.doppler_valid) std::snprintf(dop, sizeof dop, "%.2f", o.imp.doppler_hz);
    if (o.rx_level_valid) std::snprintf(lvl, sizeof lvl, "%d", o.rx_level_verdict);
    std::snprintf(tail, sizeof tail,
                  " fading=%s coh=%s doppler=%s level=%s margin=%d done=%d -> %s g=%u word=%u %s adv=%u",
                  fading, coh, dop, lvl, o.upper_rung_margin ? 1 : 0, o.content_complete ? 1 : 0,
                  o.ack_nack ? "NACK" : "ACK", o.ack_group, o.ack_word, describeRungWord(o.ack_word).c_str(),
                  o.ack_advisory);
    s += tail;
    return s;
}

}  // namespace trace
}  // namespace protocol
}  // namespace ultra
