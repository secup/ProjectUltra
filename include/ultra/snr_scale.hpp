#pragma once

// One channel-SNR scale (INV-SNR-SCALE-001, 2026-12-10).
//
// A transmitter is peak-limited: every burst leaves at the same peak A, and each part of it (a span: a
// chirp, a training, a payload, an LTS) rides at its own in-band power under the peak power A^2 / 2,
// set by its waveform, its clip and the TX filter. A power-ratio SNR measured on a span (the MC-DPSK
// physical SNR, the OFDM LTS meter) is therefore
//     span SNR = PEP SNR + levelDb(span),   PEP SNR = (A^2 / 2) / N_inband,
// and ONE channel SNR follows from any span:
//     channel SNR = span SNR - levelDb(span) - kPepOverChannelDb.
// The channel scale is the gate's dial: OTASim's hardware TX puts the peak at 0.5 and sizes the noise
// from the 0.3048 reference RMS, so the dial is the PEP SNR less 10 log10((0.5^2 / 2) / 0.3048^2). A
// channel SNR is a property of the path (the peer's peak, the loss, this receiver's noise), the same
// whichever waveform it was read on; a DECODING SNR (MC-DPSK data-aided, OFDM EVM) is what the
// demodulator sees, the clip's distortion included, and stays on its waveform.
//
// The levels are MEASURED on the production TX render, never fitted to readings: CTest SnrTruth
// (MC-DPSK spans) and SnrTruthOfdm (each rung's LTS span) re-render them noise-free and fail when an
// entry is off by more than its tolerance; re-read the table from those tests' output whenever a frame's
// layout, a clip headroom, the chirp lift or the TX filter changes.
//
// Referenced to the AUDIO sample peak, as every TX path here normalizes. An SSB transmitter limits the
// RF envelope (the analytic signal after its filter), which overshoots the audio peak by a waveform's
// own amount (16-FSK +2.8 dB, DPSK +0.65 dB through a 300-2700 Hz filter): BUG-TX-RF-ENVELOPE-NOT-AUDIO-PEAK.

#include "ultra/peak_control.hpp"
#include "ultra/types.hpp"

#include <array>
#include <algorithm>
#include <cmath>
#include <utility>
#include <limits>

namespace ultra::snr_scale {

// 10 log10((0.5^2 / 2) / 0.30482664^2): the gate's hardware TX peak (kHardwareTxDefaultPeakTarget) over
// its noise reference (the PING's in-band RMS, encodePing).
inline constexpr float kPepOverChannelDb = 1.2869f;

enum class Span : uint8_t {
    McDpskChirp,     // the dual chirp in front of an MC-DPSK frame, lifted to the burst's peak
    McDpskTraining,  // the training symbols (a v2 control frame's physical SNR is read here)
    McDpskPayload,   // a compact DATA frame's data symbols (its physical SNR is read here)
    OfdmLts,         // an OFDM frame's two-symbol LTS (the LTS meter)
    OfdmData,        // an OFDM frame's data symbols (what the rung's decoder sees; the anchors' scale)
};

struct SpanId {
    Span span = Span::McDpskTraining;
    Modulation mod = Modulation::AUTO;  // MC-DPSK: the frame's modulation; OFDM: the rung's
    CodeRate rate = CodeRate::AUTO;     // OFDM: the rung's
    bool control = false;               // MC-DPSK: a v2 control frame (the control clip)
    bool narrow = false;                // 500 Hz: OFDM_NARROW, or the MC-DPSK handshake profile
};

namespace detail {

// MC-DPSK (wideband, 8 carriers, 1024-sample symbols), dB under A^2 / 2. CTest SnrTruth, 2026-12-10.
struct McDpskLevel {
    float production, linear;  // peak control on / off (ULTRA_PEAK_CONTROL=0)
};
inline constexpr McDpskLevel kChirpControl{-1.45f, -1.24f};
inline constexpr McDpskLevel kChirpData{-1.24f, -1.24f};
inline constexpr McDpskLevel kTrainingControl{-9.29f, -9.34f};
inline constexpr McDpskLevel kTrainingDpskData{-9.14f, -9.34f};
inline constexpr McDpskLevel kTrainingMfskData{-9.34f, -9.34f};
inline constexpr McDpskLevel kPayloadDbpsk{-3.58f, -9.35f};
inline constexpr McDpskLevel kPayloadDqpsk{-3.50f, -9.35f};
inline constexpr McDpskLevel kPayloadMfsk{-0.26f, -0.26f};  // 16-FSK and 16-FSK-F: constant envelope
// MC-DPSK 500 Hz (the handshake profile, mc_dpsk_presets::narrowband: 4 carriers 1289-1711 Hz,
// 1024-sample symbols, DBPSK; no M-FSK frame fits it, handshake_mfsk::fits). No peak control profile
// covers it (ModemEngine::applyPeakControl): a linear TX, the training's power under the burst's own
// crest. Four equal carriers reach their coherent sum in every frame, so that crest is 10 log10(4):
// the training and data ride 6.02 dB under the peak (-6.05 in band), the same in each of 12 renders
// (sd < 0.01 dB); the 1 s narrowband chirp at -0.47. CTest SnrTruth, 2026-12-11.
inline constexpr float kNarrowChirpControl = -0.47f;
inline constexpr float kNarrowTrainingControl = -6.05f;

// OFDM LTS span, dB under A^2 / 2, per rung, wideband (59 carriers) and 500 Hz (21 carriers), on the
// production TX (peak control on): CTest SnrTruthOfdm, four warm bursts of different payloads, each
// level within ~0.1 dB across bursts, anchored or chirpless, of 1 to 16 frames (the clip is referenced
// to the OFDM symbols alone, INV-TX-CLIP-REFERENCE-001; the LTS pair leaves it exact,
// INV-TX-LTS-REPEAT-001). Taken over the LTS symbols' BODIES, the meter's FFT windows: the LTS is one
// fixed sequence whose CP carries less than its body's power, so the CP-inclusive span sat 0.1-0.3 dB
// lower and the channel SNR read that much high (BUG-OFDM-LTS-LEVEL-CP). 2026-12-11.
struct OfdmLevel {
    Modulation mod;
    CodeRate rate;
    float wide, narrow;
};
inline constexpr std::array<OfdmLevel, 12> kOfdmLts{{
    {Modulation::QPSK, CodeRate::R1_4, -3.19f, -2.38f},
    {Modulation::QPSK, CodeRate::R1_2, -3.16f, -2.57f},
    {Modulation::QPSK, CodeRate::R2_3, -3.22f, -2.57f},
    {Modulation::QPSK, CodeRate::R3_4, -3.71f, -3.02f},
    {Modulation::QAM8, CodeRate::R2_3, -4.27f, -3.53f},
    {Modulation::QAM8, CodeRate::R3_4, -4.26f, -3.55f},
    {Modulation::QAM16, CodeRate::R1_2, -5.00f, -4.23f},
    {Modulation::QAM16, CodeRate::R2_3, -4.95f, -4.22f},
    {Modulation::QAM16, CodeRate::R3_4, -4.96f, -4.22f},
    {Modulation::QAM32, CodeRate::R2_3, -5.74f, -5.10f},
    {Modulation::QAM64, CodeRate::R2_3, -6.72f, -6.08f},
    {Modulation::QAM64, CodeRate::R3_4, -6.72f, -6.15f},
}};
// A linear TX (ULTRA_PEAK_CONTROL=0, a test arm): the burst's own random crest sets its level, the same
// for every constellation (OFDM symbols are Gaussian-like): the mean over 48 bursts per geometry (LTS
// bodies); one burst scatters ~0.5 dB around it (and longer bursts sit lower).
inline constexpr float kOfdmLtsLinearWide = -10.16f;
inline constexpr float kOfdmLtsLinearNarrow = -9.70f;
// OFDM data span, dB under A^2 / 2, the same measurement (CTest SnrTruthOfdm's level table, data-CE):
// the denser the constellation, the further peak control backs its data off the peak.
inline constexpr std::array<OfdmLevel, 12> kOfdmData{{
    {Modulation::QPSK, CodeRate::R1_4, -3.64f, -2.97f},
    {Modulation::QPSK, CodeRate::R1_2, -3.95f, -3.29f},
    {Modulation::QPSK, CodeRate::R2_3, -3.99f, -3.27f},
    {Modulation::QPSK, CodeRate::R3_4, -4.38f, -3.68f},
    {Modulation::QAM8, CodeRate::R2_3, -4.82f, -4.14f},
    {Modulation::QAM8, CodeRate::R3_4, -4.82f, -4.16f},
    {Modulation::QAM16, CodeRate::R1_2, -5.46f, -4.77f},
    {Modulation::QAM16, CodeRate::R2_3, -5.44f, -4.75f},
    {Modulation::QAM16, CodeRate::R3_4, -5.42f, -4.76f},
    {Modulation::QAM32, CodeRate::R2_3, -6.11f, -5.47f},
    {Modulation::QAM64, CodeRate::R2_3, -6.94f, -6.28f},
    {Modulation::QAM64, CodeRate::R3_4, -6.90f, -6.29f},
}};
inline constexpr float kOfdmDataLinearWide = -10.21f;
inline constexpr float kOfdmDataLinearNarrow = -9.71f;

inline float pick(const McDpskLevel& l) { return peak_control::enabled() ? l.production : l.linear; }

}  // namespace detail

// The span's in-band power under the transmitter's peak power A^2 / 2 (dB, <= 0); NaN when not tabled.
inline float levelDb(const SpanId& id) {
    constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
    switch (id.span) {
        case Span::McDpskChirp:
            if (id.narrow) return id.control ? detail::kNarrowChirpControl : kNaN;
            return detail::pick(id.control ? detail::kChirpControl : detail::kChirpData);
        case Span::McDpskTraining:
            if (id.narrow) return id.control ? detail::kNarrowTrainingControl : kNaN;
            if (id.control) return detail::pick(detail::kTrainingControl);
            return detail::pick(isMfskModulation(id.mod) ? detail::kTrainingMfskData : detail::kTrainingDpskData);
        case Span::McDpskPayload:
            if (id.narrow) return kNaN;  // a 500 Hz frame is a DBPSK control frame: read on its training
            // 16-FSK: one constant envelope, control (the M-FSK CONNECT) or data alike
            if (isMfskModulation(id.mod)) return detail::pick(detail::kPayloadMfsk);
            if (id.control) return kNaN;  // a DPSK control frame's physical is read on its training
            if (id.mod == Modulation::DBPSK) return detail::pick(detail::kPayloadDbpsk);
            if (id.mod == Modulation::DQPSK) return detail::pick(detail::kPayloadDqpsk);
            return kNaN;
        case Span::OfdmLts:
            for (const auto& r : detail::kOfdmLts) {
                if (r.mod != id.mod || r.rate != id.rate) continue;
                if (!peak_control::enabled()) {
                    return id.narrow ? detail::kOfdmLtsLinearNarrow : detail::kOfdmLtsLinearWide;
                }
                return id.narrow ? r.narrow : r.wide;
            }
            return kNaN;
        case Span::OfdmData:
            for (const auto& r : detail::kOfdmData) {
                if (r.mod != id.mod || r.rate != id.rate) continue;
                if (!peak_control::enabled()) {
                    return id.narrow ? detail::kOfdmDataLinearNarrow : detail::kOfdmDataLinearWide;
                }
                return id.narrow ? r.narrow : r.wide;
            }
            return kNaN;
    }
    return kNaN;
}

// The channel SNR (the dial) a span's power-ratio SNR implies; NaN when the span is not tabled.
inline float channelDb(float span_snr_db, const SpanId& id) {
    return span_snr_db - levelDb(id) - kPepOverChannelDb;
}
// The inverse: the in-band SNR a span gets on a channel (the dial); NaN when the span is not tabled.
// The rung anchors are on an OFDM data span's in-band SNR (rung_catalog.hpp): a pick made on the
// channel SNR judges each rung at what its own data will see.
inline float spanSnrDb(float channel_db, const SpanId& id) {
    return channel_db + kPepOverChannelDb + levelDb(id);
}

// A frame's channel SNR and how far it can be trusted. An estimator is certified over a range of its
// span's SNR (CTests SnrTruth / SnrTruthOfdm: unbiased within 1 dB there, judged on every frame whose
// TRUE level lies inside it); outside it a reading is a bound, never a value: below, the noise
// reference's own error dominates the excess power (MC-DPSK physical) or the meter censors (OFDM,
// BUG-OFDM-LTS-METER-LOW-CENSOR); above, the transmitter's distortion floors it.
//
// `db` is the estimate whatever the status (NaN only when nothing was measured), `lo_db` / `hi_db` the
// certified range on the dial. Why both: one frame's reading scatters (0.6 dB per OFDM frame
// wideband, 1 dB at 500 Hz), so near an edge the status depends on the frame's own noise - a channel
// just under the range reads "measured" only on the frames that read high. A consumer that keeps only
// the measured frames there is biased (+1.9 dB on one 32QAM frame at a true 9.5 dB, 2026-12-11);
// one that pools `db` over every frame is not, wherever the estimator is unbiased (the OFDM meter
// to its censor at ~0 dB per carrier), and judges the POOL against the range.
enum class ChannelStatus : uint8_t {
    NotMeasured = 0,  // the frame measured no channel SNR (db NaN)
    Measured,         // db inside [lo_db, hi_db]
    AtMost,           // db below lo_db: the channel is at most ~lo_db
    AtLeast,          // db above hi_db: the channel is at least ~hi_db
};

inline const char* channelStatusToString(ChannelStatus s) {
    switch (s) {
        case ChannelStatus::Measured: return "measured";
        case ChannelStatus::AtMost:   return "at_most";
        case ChannelStatus::AtLeast:  return "at_least";
        case ChannelStatus::NotMeasured:
        default:                      return "not_measured";
    }
}

struct ChannelSnr {
    float db = std::numeric_limits<float>::quiet_NaN();     // the estimate (dial scale)
    float lo_db = std::numeric_limits<float>::quiet_NaN();  // the estimator's certified range (dial)
    float hi_db = std::numeric_limits<float>::quiet_NaN();
    ChannelStatus status = ChannelStatus::NotMeasured;
    bool measured() const { return status == ChannelStatus::Measured && std::isfinite(db); }
    bool estimated() const { return status != ChannelStatus::NotMeasured && std::isfinite(db); }
    // The value a bound stands for: the range's edge on the side the reading fell (db when measured).
    float boundDb() const {
        return status == ChannelStatus::AtMost ? lo_db : status == ChannelStatus::AtLeast ? hi_db : db;
    }
};

// A span reading and its estimator's certified range [lo, hi] (span SNR) -> the channel SNR.
inline ChannelSnr fromSpan(float span_snr_db, const SpanId& id, float lo, float hi) {
    ChannelSnr out;
    if (!std::isfinite(span_snr_db) || !std::isfinite(levelDb(id))) return out;
    out.db = channelDb(span_snr_db, id);
    out.lo_db = channelDb(lo, id);
    out.hi_db = channelDb(hi, id);
    out.status = span_snr_db < lo   ? ChannelStatus::AtMost
               : span_snr_db > hi   ? ChannelStatus::AtLeast
                                    : ChannelStatus::Measured;
    return out;
}

// The certified ranges (span SNR, dB), CTest SnrTruth / SnrTruthOfdm, 2026-12-10.
inline constexpr float kMcDpskPhysicalPayloadLoDb = -10.0f;  // a compact DATA frame's payload
inline constexpr float kMcDpskPhysicalTrainingLoDb = -6.0f;  // a v2 control frame's training
inline constexpr float kMcDpskPhysicalHiDb = 40.0f;
inline constexpr float kMfskDataAidedLoDb = -12.0f;  // 16-FSK: constant envelope, never clipped
inline constexpr float kMfskDataAidedHiDb = 16.0f;   // the tones' image cross-talk floors it above
inline constexpr float kOfdmLtsLoDb = 2.0f;
inline float ofdmLtsHiDb(bool narrow) {
    // The LTS pair's clip floor on the production TX; a linear TX reads to 40 dB.
    if (!peak_control::enabled()) return 40.0f;
    return narrow ? 20.0f : 28.0f;
}

// An MC-DPSK frame's channel SNR from its physical reading (the span's own power ratio,
// PhysicalSnr::span_db), and for a decoded 16-FSK frame from its data-aided reading inside that
// reading's certified range (`mfsk_data_aided_span_db`, the payload span's own scale: 16-FSK is never
// clipped, so its decoding SNR is its channel SNR on that span). `training`: the physical was read on the training span.
inline ChannelSnr mcDpskChannel(float physical_span_db, bool training, Modulation mod, bool control,
                                float mfsk_data_aided_span_db = std::numeric_limits<float>::quiet_NaN(),
                                bool narrow = false) {
    SpanId id;
    id.span = training ? Span::McDpskTraining : Span::McDpskPayload;
    id.mod = mod;
    id.control = control;
    id.narrow = narrow;
    ChannelSnr out = fromSpan(physical_span_db, id,
                              training ? kMcDpskPhysicalTrainingLoDb : kMcDpskPhysicalPayloadLoDb,
                              kMcDpskPhysicalHiDb);
    if (isMfskModulation(mod) && std::isfinite(mfsk_data_aided_span_db)) {
        // 16-FSK has two estimators on one span; together they cover the union of their ranges, and
        // inside its own the data-aided reading is the estimate: it takes its noise from the frame's
        // own non-signal tones, where the power ratio divides by a noise reference measured beside the
        // frame and multiplies that reference's error by 1 + 1/snr (x6 at -7 dB). CTest SnrTruth,
        // 2026-12-11: the data-aided within 0.35 dB (sd <= 0.16) of the truth from -11 to +15 dB on
        // the CONNECT and DATA frames alike, the power ratio up to 1.0 dB low (sd 1.2) below -3 dB.
        SpanId payload{Span::McDpskPayload, mod};
        ChannelSnr da = fromSpan(mfsk_data_aided_span_db, payload, kMfskDataAidedLoDb, kMfskDataAidedHiDb);
        if (da.status == ChannelStatus::Measured || out.status == ChannelStatus::NotMeasured) {
            std::swap(out, da);
        }
        if (da.status != ChannelStatus::NotMeasured) {
            out.lo_db = std::min(out.lo_db, da.lo_db);
            out.hi_db = std::max(out.hi_db, da.hi_db);
        }
    }
    return out;
}

// An OFDM frame's channel SNR from its LTS meter reading (the LTS span's in-band SNR).
inline ChannelSnr ofdmChannel(float lts_db, Modulation mod, CodeRate rate, bool narrow) {
    SpanId id{Span::OfdmLts, mod, rate};
    id.narrow = narrow;
    return fromSpan(lts_db, id, kOfdmLtsLoDb, ofdmLtsHiDb(narrow));
}

}  // namespace ultra::snr_scale
