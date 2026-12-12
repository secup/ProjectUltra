#pragma once

// SnrScale (phy/core): the receiver's SNR scales and every constant that converts between them - the
// one channel scale and each span's level under the TX peak (below), the reading offsets of the
// per-waveform reading scales (kMfskOverDbpskReadingDb, mcDpskDbpskDataOverControlReadingDb) and the
// tone ACK staircase's sweep axis (kAckSweepToDialDb). Not here: the in-band noise convention
// (ultra/in_band.hpp, the reference filter every estimator and the simulator share) and each OFDM
// rung's crest under the handshake (tx_level::ofdmBelowHandshakeDb, read from the rung catalog).
//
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

// 10 log10((0.5^2 / 2) / 0.30482664^2) = 1.28804: the gate's hardware TX peak
// (kHardwareTxDefaultPeakTarget) over its noise reference (the PING's in-band RMS, encodePing; the
// simulator's ota_channel_core::kModemReferenceInBandRms). A literal because std::log10 is not
// constexpr before C++26; CTest SnrReading holds it to the formula over those two constants (it read
// 1.2869, 0.0011 dB off its own formula, until 2026-12-12).
inline constexpr float kPepOverChannelDb = 1.28804f;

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
// production TX (peak control on): CTest SnrTruthOfdm, eight warm bursts of different payloads per rung
// (sd 0.02-0.06 dB), anchored or chirpless, of 1 to 16 frames (the clip is referenced to the OFDM
// symbols alone, INV-TX-CLIP-REFERENCE-001; the LTS is not clipped and leaves at the clipped data's
// Bussgang gain, INV-TX-LTS-UNCLIPPED-001, so it sits 0.2-0.3 dB under the data's power at the QPSK
// rungs - their clip's distortion power - and within 0.1 dB at the dense ones). Taken over the LTS
// symbols' BODIES, the meter's FFT windows (BUG-OFDM-LTS-LEVEL-CP: the old LTS's CP carried less than
// its body's power). Re-measured 2026-12-12 for the low-crest LTS (INV-OFDM-LTS-CREST-001): the LTS
// 0.65-1.0 dB lower at the QPSK / 8PSK rungs (it was clipped less than the data and sat above them),
// the data within 0.07 dB.
struct OfdmLevel {
    Modulation mod;
    CodeRate rate;
    float wide, narrow;
};
inline constexpr std::array<OfdmLevel, 12> kOfdmLts{{
    {Modulation::QPSK, CodeRate::R1_4, -3.85f, -3.17f},
    {Modulation::QPSK, CodeRate::R1_2, -4.16f, -3.43f},
    {Modulation::QPSK, CodeRate::R2_3, -4.18f, -3.43f},
    {Modulation::QPSK, CodeRate::R3_4, -4.50f, -3.77f},
    {Modulation::QAM8, CodeRate::R2_3, -4.92f, -4.19f},
    {Modulation::QAM8, CodeRate::R3_4, -4.91f, -4.23f},
    {Modulation::QAM16, CodeRate::R1_2, -5.47f, -4.76f},
    {Modulation::QAM16, CodeRate::R2_3, -5.45f, -4.74f},
    {Modulation::QAM16, CodeRate::R3_4, -5.46f, -4.77f},
    {Modulation::QAM32, CodeRate::R2_3, -6.09f, -5.44f},
    {Modulation::QAM64, CodeRate::R2_3, -6.89f, -6.21f},
    {Modulation::QAM64, CodeRate::R3_4, -6.90f, -6.25f},
}};
// A linear TX (ULTRA_PEAK_CONTROL=0, a test arm): the burst's own random crest sets its level, the same
// for every constellation (OFDM symbols are Gaussian-like): the mean over 48 bursts per geometry (LTS
// bodies); one burst scatters ~0.5 dB around it (and longer bursts sit lower). Unchanged to 0.01 dB by
// the low-crest LTS (2026-12-12): the data sets a linear burst's peak.
inline constexpr float kOfdmLtsLinearWide = -10.16f;
inline constexpr float kOfdmLtsLinearNarrow = -9.70f;
// OFDM data span, dB under A^2 / 2, the same measurement (CTest SnrTruthOfdm's level table, data-CE):
// the denser the constellation, the further peak control backs its data off the peak.
inline constexpr std::array<OfdmLevel, 12> kOfdmData{{
    {Modulation::QPSK, CodeRate::R1_4, -3.58f, -2.92f},
    {Modulation::QPSK, CodeRate::R1_2, -3.94f, -3.24f},
    {Modulation::QPSK, CodeRate::R2_3, -3.95f, -3.25f},
    {Modulation::QPSK, CodeRate::R3_4, -4.33f, -3.66f},
    {Modulation::QAM8, CodeRate::R2_3, -4.84f, -4.14f},
    {Modulation::QAM8, CodeRate::R3_4, -4.82f, -4.15f},
    {Modulation::QAM16, CodeRate::R1_2, -5.45f, -4.75f},
    {Modulation::QAM16, CodeRate::R2_3, -5.43f, -4.74f},
    {Modulation::QAM16, CodeRate::R3_4, -5.43f, -4.75f},
    {Modulation::QAM32, CodeRate::R2_3, -6.13f, -5.47f},
    {Modulation::QAM64, CodeRate::R2_3, -6.93f, -6.27f},
    {Modulation::QAM64, CodeRate::R3_4, -6.90f, -6.28f},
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
    // The estimate's own standard deviation over noise (dB; NaN: not modelled): its sampling
    // error, from the sample counts it was read over (preferInFrame).
    float sd_db = std::numeric_limits<float>::quiet_NaN();
    ChannelStatus status = ChannelStatus::NotMeasured;
    bool measured() const { return status == ChannelStatus::Measured && std::isfinite(db); }
    bool estimated() const { return status != ChannelStatus::NotMeasured && std::isfinite(db); }
    // The reading's two-sigma limits (dB) from its sampling error, taken in the LINEAR domain: a
    // power ratio near its floor errs far further low in dB than high (snr = R - 1 with R's error
    // symmetric: 1.5 sigma of R under a true -6 dB span reads -13 dB). db +- nothing when sd_db is
    // not modelled.
    float upperDb() const {
        if (!std::isfinite(sd_db)) return db;
        return db + static_cast<float>(10.0 * std::log10(1.0 + 2.0 * sd_db / kDbPerNeper));
    }
    float lowerDb() const {
        if (!std::isfinite(sd_db)) return db;
        return db + static_cast<float>(10.0 * std::log10(std::max(1.0 - 2.0 * sd_db / kDbPerNeper, 1.0e-3)));
    }
    // The value a bound stands for: the range's edge on the side the reading fell, widened to the
    // reading's own two-sigma limit (an "at most" from a reading whose upper limit clears the edge
    // says at most that limit); db when measured.
    float boundDb() const {
        if (status == ChannelStatus::AtMost) return std::max(lo_db, upperDb());
        if (status == ChannelStatus::AtLeast) return std::min(hi_db, lowerDb());
        return db;
    }
    static constexpr double kDbPerNeper = 4.342944819032518;  // 10 / ln 10: dB per relative unit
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
// An OFDM frame's LTS span over the receiver's noise floor: as the MC-DPSK training span's (a span
// of similar length), to the same top (the power ratio counts the transmitter's own distortion as
// signal, as the channel SNR does).
inline constexpr float kOfdmLtsPowerLoDb = kMcDpskPhysicalTrainingLoDb;
inline constexpr float kOfdmLtsPowerHiDb = kMcDpskPhysicalHiDb;
inline float ofdmLtsHiDb(bool narrow) {
    // The LTS pair's clip floor on the production TX; a linear TX reads to 40 dB.
    if (!peak_control::enabled()) return 40.0f;
    return narrow ? 20.0f : 28.0f;
}

// Two readings of one frame's channel SNR (INV-SNR-SCALE-001, 2026-12-11):
//  - the POWER RATIO, the span's received power over a noise reference measured beside the frame
//    (MC-DPSK: the burst's gap or the receiver's floor; OFDM: the floor). It is the channel SNR by
//    definition - P / N - at any SNR on any channel, but it multiplies its reference's error by
//    1 + 1/snr: noisy at low SNR.
//  - the IN-FRAME reading, whose noise is measured inside the frame (16-FSK: the non-signal tones;
//    OFDM: the LTS pair's difference). Precise at low SNR; but everything that is not the expected
//    signal counts as its noise: on a channel with delay spread or Doppler the multipath echo of the
//    previous tone, or the channel's motion between the two LTS symbols, is SELF-NOISE, which only
//    LOWERS the reading (CTest SnrTruth / SnrTruthOfdm, TRUTH_CHANNEL=moderate|poor: the 16-FSK
//    data-aided reading 1-2 dB low at 8 dB and 10-20 dB low at 25-35 dB, the LTS meter 3.5-8 dB low
//    at 22-30 dB, where the power ratio stays within 0.2 dB).
// The in-frame reading is the channel SNR unless it lies significantly BELOW the power ratio: more
// than kSelfNoiseZ standard deviations of their difference (both readings' sampling errors in
// quadrature), the evidence of self-noise; then the power ratio is. One-sided: self-noise cannot
// raise the in-frame reading, while a reading above the power ratio is the reference's error (or a
// noise rise the reference missed), where the in-frame reading is the better one. Outside its
// certified range the in-frame reading is a bound and the power ratio stands. The certified range
// is the union of the two.
inline constexpr double kSelfNoiseZ = 2.0;  // the decoder's other two-sigma tests (the noise rise)
inline ChannelSnr preferInFrame(ChannelSnr power, float power_sd_db, ChannelSnr in_frame, float in_frame_sd_db) {
    power.sd_db = power_sd_db;
    in_frame.sd_db = in_frame_sd_db;
    if (!in_frame.estimated()) return power;
    if (!power.estimated()) return in_frame;
    bool use_in_frame = in_frame.status == ChannelStatus::Measured;
    if (use_in_frame && std::isfinite(power_sd_db)) {
        const double s_in = std::isfinite(in_frame_sd_db) ? static_cast<double>(in_frame_sd_db) : 0.0;
        const double s = std::sqrt(static_cast<double>(power_sd_db) * power_sd_db + s_in * s_in);
        use_in_frame = static_cast<double>(in_frame.db) >= static_cast<double>(power.db) - kSelfNoiseZ * s;
    }
    ChannelSnr out = use_in_frame ? in_frame : power;
    const ChannelSnr& other = use_in_frame ? power : in_frame;
    out.lo_db = std::min(out.lo_db, other.lo_db);
    out.hi_db = std::max(out.hi_db, other.hi_db);
    return out;
}

// An MC-DPSK frame's channel SNR from its physical reading (the span's own power ratio,
// PhysicalSnr::span_db), and for a decoded 16-FSK frame from its data-aided reading inside that
// reading's certified range (`mfsk_data_aided_span_db`, the payload span's own scale: 16-FSK is never
// clipped, so its decoding SNR is its channel SNR on that span). `training`: the physical was read on the training span.
inline ChannelSnr mcDpskChannel(float physical_span_db, bool training, Modulation mod, bool control,
                                float mfsk_data_aided_span_db = std::numeric_limits<float>::quiet_NaN(),
                                bool narrow = false,
                                float physical_sd_db = std::numeric_limits<float>::quiet_NaN()) {
    SpanId id;
    id.span = training ? Span::McDpskTraining : Span::McDpskPayload;
    id.mod = mod;
    id.control = control;
    id.narrow = narrow;
    ChannelSnr out = fromSpan(physical_span_db, id,
                              training ? kMcDpskPhysicalTrainingLoDb : kMcDpskPhysicalPayloadLoDb,
                              kMcDpskPhysicalHiDb);
    if (isMfskModulation(mod) && std::isfinite(mfsk_data_aided_span_db)) {
        // 16-FSK has two estimators on one span (preferInFrame). The data-aided reading takes its
        // noise from the frame's own non-signal tones: on AWGN within 0.35 dB (sd <= 0.16) of the
        // truth from -11 to +15 dB, where the power ratio reads up to 1.0 dB low (sd 1.2) below -3 dB
        // (CTest SnrTruth, 2026-12-11). Its own sampling error is left out of the test: 15 noise
        // tones x >= 162 symbols put it under 0.1 dB, beside the power ratio's >= 0.37.
        SpanId payload{Span::McDpskPayload, mod};
        const ChannelSnr da =
            fromSpan(mfsk_data_aided_span_db, payload, kMfskDataAidedLoDb, kMfskDataAidedHiDb);
        return preferInFrame(out, physical_sd_db, da, std::numeric_limits<float>::quiet_NaN());
    }
    out.sd_db = physical_sd_db;
    return out;
}

// An OFDM frame's channel SNR from its LTS meter reading (the LTS span's in-band SNR from the pair's
// difference, `lts_sd_db` its sampling error) and the LTS span's power over the receiver's noise
// floor (`power_span_db`, NaN when the floor is not learned; preferInFrame).
inline ChannelSnr ofdmChannel(float lts_db, Modulation mod, CodeRate rate, bool narrow,
                              float lts_sd_db = std::numeric_limits<float>::quiet_NaN(),
                              float power_span_db = std::numeric_limits<float>::quiet_NaN(),
                              float power_sd_db = std::numeric_limits<float>::quiet_NaN()) {
    SpanId id{Span::OfdmLts, mod, rate};
    id.narrow = narrow;
    const ChannelSnr meter = fromSpan(lts_db, id, kOfdmLtsLoDb, ofdmLtsHiDb(narrow));
    const ChannelSnr power = fromSpan(power_span_db, id, kOfdmLtsPowerLoDb, kOfdmLtsPowerHiDb);
    return preferInFrame(power, power_sd_db, meter, lts_sd_db);
}

// ---- The reading scales and the tone ACK's sweep axis --------------------------------------------

// A 16-FSK payload's in-band level over the DBPSK CONNECT's data span, both leaving the production TX
// (ModemEngine: peak control, the chirp lift, the TX filter) at one peak: the 16-FSK payload is constant
// envelope at the peak, the CONNECT's 8-carrier sum (h = 6 control clip) rides below it. A 16-FSK frame's
// readings are reported less this, on the DBPSK control scale every MC-DPSK threshold was calibrated on.
// MEASURED on the TX render: CTest SnrTruth prints it ("16-FSK payload over the DBPSK CONNECT's data
// span, same peak": +7.06 dB; +9.11 on a linear TX). It was 6.5 until 2026-12-10, fitted on the GUI gate
// to readings that carried the 16-FSK estimator's own errors (BUG-MFSK-READING-CEILING, fixed); with the
// estimator certified against the truth the constant is the TX level gap alone. To be replaced by the
// one-scale channel SNR (every span's level below the peak, measured; docs/KNOWN_BUGS.md
// BUG-FOLLOW-ENTRY-TWO-SCALES).
inline constexpr float kMfskOverDbpskReadingDb = 7.06f;

// How far above the control frames' reading scale a DBPSK DATA frame of the session reads: both are
// the same 8-carrier DPSK payload, the data clipped at its own chooseHeadroom choice and the control
// frame at kMcDpskControlHeadroomDb, so G(h_data) - G(h_control) on the MC-DPSK curve (+2.94 dB:
// 5.62 at h=0 vs 2.68 at h=6; GUI gate at AWGN 3 dB: DBPSK data read -0.2 where the handshake
// read -3.2). 0 with peak control off. The curve and the headroom choice are peak control's
// (ultra/peak_control.hpp).
inline float mcDpskDbpskDataOverControlReadingDb() {
    if (!peak_control::enabled()) return 0.0f;
    const auto& curve = peak_control::mcDpsk8x1024Curve();
    const peak_control::Choice data = peak_control::chooseHeadroomOnCurve(
        curve, peak_control::mcDpskToneBandThresholdDb(/*dqpsk=*/false, 8, 1024));
    const float g_data = data.h_db < 0.0f ? 0.0f : data.curve_g_db;
    return g_data - peak_control::curveGainAtDb(curve, peak_control::kMcDpskControlHeadroomDb);
}

// THE TONE ACK SWEEP'S AXIS AND THE DIAL. The staircase table (waveform/tone_burst_ack/
// tone_burst_constants.hpp, symbolMsForSNR) is on tools/measure_ack_staircase's SNR axis: the
// noise sized from the modem reference RMS (0.3048 in band), the ACK as the encoder renders it, at its
// peak kToneAmplitude. The dial (the channel SNR, INV-SNR-SCALE-001) sizes the same noise and puts the
// burst at the radio's peak (0.5 on the gate's hardware TX): the same ACK-to-noise ratio sits
// 20 log10(0.45 / 0.5) = 0.92 dB lower on the dial. CTest SnrTruth renders both ACKs and checks this
// against the in-band power each puts on the air (the TX filter included).
inline constexpr float kAckSweepToDialDb = -0.92f;

}  // namespace ultra::snr_scale
