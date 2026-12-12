// StreamingDecoder module: a frame's metrics - its SNR readings (routed, physical, channel), the
// fading evidence and the Doppler-coherence verdict (populateDecodeMetrics and its stages). They
// read the frame's demodulation, not the sync (moved from streaming_sync_acquisition.cpp,
// ARCHITECTURE_PLAN Layer 2 slice 3).

#include "ultra/snr_scale.hpp"
#include "streaming_decoder.hpp"
#include "waveform/mc_dpsk_waveform.hpp"
#include "ultra/in_band.hpp"
#include "ultra/logging.hpp"
#include "protocol/connection_policy.hpp"  // kCoherence{Good,Moderate}Threshold (single source of truth)
#include "ofdm/lts_cfo_update.hpp"         // kEvidenceChi (the fading index's LTS evidence)
#include <cmath>
#include <limits>

namespace ultra {
namespace gui {

void StreamingDecoder::populateDecodeMetrics(DecodeResult& result, bool is_ofdm,
                                             float residual_cfo_hz,
                                             bool channel_evidence_ok,
                                             bool frame_decoded) const {
    stampRxSignal();  // decoder evidence of incoming signal (per-frame)
    // Per-frame physical channel SNR from the waveform (power ratio over one of the frame's spans
    // vs THIS frame's burst-time noise ref) — never a handshake-latched value.
    // Which span: the payload, the span the frame's data and its reading experience (handoff §2
    // option (a), payload-referenced), on the scale of the frame's reading. Only a DPSK v2 control
    // frame (the handshake) speaks with its training span, the span the connect pick's physical
    // bound was measured on. A DPSK training is not its data's level: its fixed carrier pattern
    // sends it 2.0 dB under a DQPSK data span (measured on the TX audio), and at in-band 2 dB its
    // span read ~6 dB under the frame's own reading and its burst's continuation frames
    // (BUG-MCDPSK-PHYSICAL-TRAINING-SPAN; the other ~4 dB is open, BUG-MCDPSK-TRAINING-PHYSICAL-LOW).
    // Which frames: the 3 dB presence test keeps a noise-only span (a failed frame, a sync on
    // noise) out; a frame whose CRC passed has answered presence, so its reading stands down to
    // 0 dB of excess. Without that no MC-DPSK DATA frame below a physical 0 dB (DQPSK at in-band
    // ~1-3 dB) carried one, and the follow, which crosses up only on a physically bounded reading,
    // never crossed from DQPSK (BUG-PHYSICAL-SNR-PRESENCE-GATE-ON-DECODED).
    // The physical span reading the frame's channel SNR is derived from (NaN: none), and its span.
    float channel_span_db = std::numeric_limits<float>::quiet_NaN();
    float channel_span_sd_db = std::numeric_limits<float>::quiet_NaN();
    bool channel_on_training = false;
    bool channel_control = false;
    Modulation channel_mod = Modulation::AUTO;
    if (!is_ofdm && waveform_) {
        const Modulation mod = result.decoded_mcdpsk_mod != Modulation::AUTO
                                   ? result.decoded_mcdpsk_mod
                                   : waveform_->getModulation();
        const bool dpsk_control = !isMfskModulation(mod) &&
                                  !(result.success && protocol::v2::isDataFrame(result.frame_type));
        // A DPSK frame whose training did not measure falls to its payload (a burst continuation
        // has no training span).
        const PhysicalSnr training = waveform_->physicalSnr(PhysicalSpan::Training);
        const PhysicalSnr chosen = (dpsk_control && training.measured)
                                       ? training
                                       : waveform_->physicalSnr(PhysicalSpan::Payload);
        if (chosen.present || (result.success && chosen.measured)) {
            // A 16-FSK payload is published on the DPSK scale (BUG-MFSK-PHYSICAL-SNR-SCALE) by the
            // FRAME's constellation: the M-FSK handshake frame is demodulated by a waveform set to
            // DBPSK, which published its payload raw, 7.06 dB high (CTest SnrTruth, 2026-12-11).
            const float phys = isMfskModulation(mod) ? chosen.span_db - kMfskOverDbpskReadingDb : chosen.db;
            last_physical_snr_db_.store(phys);
            last_physical_snr_valid_.store(true);
            notePhysicalSnrSample(mcDpskPhysicalSampleOf(result, phys));  // §5: distribution ring
            result.has_physical_snr_db = std::isfinite(phys);
            result.physical_snr_db = phys;
            channel_span_db = chosen.span_db;
            channel_span_sd_db = chosen.span_sd_db;
            channel_on_training = dpsk_control && training.measured;
        }
        channel_control = dpsk_control;
        channel_mod = mod;
    }
    result.sync_correlation = sync_correlation_;
    result.sync_quality_db = result.snr_db;
    const IdleNoise idle = idleNoise();
    result.has_idle_in_band_snr_db = idle.snr_valid && std::isfinite(idle.snr_db);
    result.idle_in_band_snr_db = idle.snr_db;

    if (is_ofdm && waveform_) {
        populateOfdmDecodeMetrics(result, channel_evidence_ok, frame_decoded);
    } else {
        populateMcDpskDecodeMetrics(result, residual_cfo_hz);
        if (waveform_) {
            // The frame's own fading measurement (INV-FADING-EVIDENCE-001): the waveform's terms
            // from its last demodulation, this frame's (a read: nothing latches here).
            float frequency = NAN, temporal = NAN;
            if (waveform_->getFadingComponents(frequency, temporal) &&
                (std::isfinite(frequency) || std::isfinite(temporal))) {
                result.frame_fading.measured = true;
                result.frame_fading.index = waveform_->getFadingIndex();
                result.frame_fading.frequency = frequency;
                result.frame_fading.temporal = temporal;
                // The temporal term's significance and its design-channel triple, from the same
                // demodulation (INV-MCDPSK-TEMPORAL-Z-001); fading_cfar::classify reads them.
                IWaveform::TemporalFadingZ tz;
                if (waveform_->getTemporalFadingZ(tz)) {
                    result.frame_fading.temporal_z = tz.z;
                    result.frame_fading.temporal_z_design = tz.design;
                    result.frame_fading.temporal_z_design_sd = tz.design_sd;
                    result.frame_fading.temporal_z_design_skew = tz.design_skew;
                }
            }
            // A decoded 16-FSK frame's data-aided reading is its payload's channel SNR too (never
            // clipped), certified lower than the physical: on its own span's scale (it is published
            // on the DPSK scale, kMfskOverDbpskReadingDb under it).
            const float mfsk_data_aided =
                (result.success && isMfskModulation(channel_mod) && result.has_mcdpsk_data_aided_snr_db)
                    ? result.mcdpsk_data_aided_snr_db + kMfskOverDbpskReadingDb
                    : std::numeric_limits<float>::quiet_NaN();
            // Each profile its own span levels (CTest SnrTruth): the wideband 8-carrier session
            // profile, and the 500 Hz 4-carrier handshake profile (a linear TX).
            result.channel_snr =
                snr_scale::mcDpskChannel(channel_span_db, channel_on_training, channel_mod, channel_control,
                                         mfsk_data_aided, waveformIsNarrowbandMcDpsk(), channel_span_sd_db);
        }
    }
}

// An OFDM frame's metrics: the OFDM SNR estimates (the broadband one routed), EVM, carriers, LTS
// fading/timing, pilot statistics and the Doppler-coherence verdict.
void StreamingDecoder::populateOfdmDecodeMetrics(DecodeResult& result,
                                                 bool channel_evidence_ok,
                                                 bool frame_decoded) const {
    result.ofdm_internal_snr_db = waveform_->estimatedSNR();
    result.has_ofdm_broadband_snr_db = waveform_->hasLastOFDMBroadbandSNREstimate();
    result.ofdm_broadband_snr_db = waveform_->getLastOFDMBroadbandSNREstimate();
    // One finalized, one-shot observation from THIS physical demodulation
    // pass.  A no-process erasure therefore cannot reuse the preceding
    // frame's EVM, and the group tail is available before its callback.
    result.has_evm_snr_db = waveform_->takeEvmSnrEstimate(
        result.evm_snr_db, result.evm_carrier_count);
    waveform_->takeFrameCarriers(result.frame_carriers);
    result.lts_timing_offset_samples = waveform_->getLastTimingOffsetSamples();
    // The session index (its admission: a real LTS pair or a decoded frame). Not gated on the LTS
    // timing estimate: the phase slope carries the channel's mean delay too (ITU Poor, 2 ms, put 3 of
    // 5 decoded members of a gate recording beyond the fading meter's 24 samples, Good 5 dB 16 of 30).
    result.lts_fading_index = sessionFadingIndex(result.success || channel_evidence_ok, &result.frame_fading);
    result.pilot_frequency_cv = waveform_->getLastPilotFrequencyCV();
    result.pilot_temporal_cv = waveform_->getLastPilotTemporalCV();
    result.pilot_temporal_autocov = waveform_->getLastPilotTemporalAutocov();
    result.pilot_symbol_mean_cv = waveform_->getLastPilotSymbolMeanCV();
    result.lts_residual_cfo_hz = waveform_->getLastLTSResidualCFOHz();
    noteDopplerCoherenceSnapshot(result, channel_evidence_ok);
    // The Doppler verdict as this frame left it (the decoder's, never another's).
    if (result.frame_fading.measured) {
        result.frame_fading.coherence_valid = result.doppler_coherence_valid;
        result.frame_fading.coherence_score = result.doppler_coherence_score;
        result.frame_fading.doppler_hz = result.doppler_hz;
    }
    result.snr_source = SNRSource::SYNC_QUALITY;
    if (result.has_ofdm_broadband_snr_db) {
        // §5: the recalibrated OFDM broadband reading is truth-calibrated
        // (OFDMSnrCalibration ±1.5 dB) — feed the channel-SNR distribution
        // ring so the mean±spread display keeps updating through OFDM
        // transfers (MC-DPSK frames stop at the handshake).
        notePhysicalSnrSample(PhysicalSnrSample{result.ofdm_broadband_snr_db, ReadingLevel::Ofdm,
                                                waveform_->getModulation()});
        result.snr_db = result.ofdm_broadband_snr_db;
        result.snr_source = SNRSource::OFDM_BROADBAND;
        result.snr_mod = waveform_->getModulation();
        result.snr_rate = waveform_->getCodeRate();

        last_ofdm_broadband_snr_db_valid_.store(true);
        last_ofdm_broadband_snr_db_.store(result.ofdm_broadband_snr_db);
    }
    // The frame's channel SNR: its own LTS readings (none carried over from an earlier frame), at its
    // burst's rung level (the whole burst is clipped at the rung's headroom) - the meter, and the LTS
    // span's power over the receiver's noise floor (snr_scale::preferInFrame: the power ratio where
    // the meter reads multipath self-noise). The floor's own sampling error is left out: it sums
    // the noise periodograms of every learned bin over many blocks, far below the span's.
    // A power ratio speaks for a frame only over a span PROVEN to hold it (as an MC-DPSK physical's
    // presence test or CRC): the meter's reading (the LTS pair correlated over the carriers: its
    // signal over twice its noise, which noise alone passes well under 1 % of the time) or the
    // frame's CRC (result.success, or the burst path's pre-decode verdict, frame_decoded). A burst
    // member that merely demodulated (channel_evidence_ok: process-valid and above the erasure RMS,
    // which noise passes at any level) proves nothing: one placed off its frame reads the noise's
    // power (-7..-12 dB on failed 500 Hz members at a true 0..5 dB, SnrTruthOfdm on ITU Good,
    // BUG-OFDM-POWER-RATIO-UNPROVEN-SPAN).
    (void)channel_evidence_ok;
    float lts_frame_db = NAN, lts_frame_sd_db = NAN;
    const bool meter = waveform_->frameLtsSnrDb(lts_frame_db, lts_frame_sd_db);
    const bool frame_present = meter || result.success || frame_decoded;
    float power_span_db = NAN, power_sd_db = NAN;
    double lts_power = 0.0;
    size_t lts_outputs = 0;
    if (frame_present && waveform_->frameLtsSpanPower(lts_power, lts_outputs)) {
        const IdleNoise floor = idleNoise();
        if (floor.valid && lts_power > floor.in_band_power) {
            power_span_db = static_cast<float>(
                10.0 * std::log10((lts_power - floor.in_band_power) / floor.in_band_power));
            power_sd_db = in_band::powerRatioSdDb(power_span_db, in_band::meanPowerRelativeSd(lts_outputs));
        }
    }
    result.ofdm_lts_power_span_db = power_span_db;
    if (meter || std::isfinite(power_span_db)) {
        result.channel_snr = snr_scale::ofdmChannel(
            meter ? lts_frame_db : NAN, waveform_->getModulation(), waveform_->getCodeRate(),
            mode_ == protocol::WaveformMode::OFDM_NARROW, lts_frame_sd_db, power_span_db, power_sd_db);
    }
    // Frame-local EVM provenance is independent of whether the broadband
    // estimator happened to publish.  Always overwrite validity so a failed
    // or no-process frame cannot leave a previous value live.
    last_evm_snr_db_valid_.store(result.has_evm_snr_db);
    last_evm_snr_db_.store(result.has_evm_snr_db ? result.evm_snr_db : 0.0f);
    LOG_MODEM(DEBUG, "[%s] OFDM quality: sync_quality=%.1f dB "
              "ofdm_broadband=%s%.1f dB ofdm_internal=%.1f dB "
              "idle_in_band=%s%.1f dB routed_snr=%.1f dB (%s) fading=%.3f",
              log_prefix_.c_str(), result.sync_quality_db,
              result.has_ofdm_broadband_snr_db ? "" : "unavailable/",
              result.ofdm_broadband_snr_db, result.ofdm_internal_snr_db,
              result.has_idle_in_band_snr_db ? "" : "unavailable/",
              result.idle_in_band_snr_db, result.snr_db,
              snrSourceToString(result.snr_source),
              result.lts_fading_index);
}

// The session fading index (INV-OFDM-FADING-INDEX-001, ofdm/fading_index.hpp): the pooled readings of
// the recent evidence LTSs against the session's static carrier power profile; NaN while the pool
// cannot resolve the class boundary. An LTS is evidence when its pair is a real training pair
// (chi >= lts_cfo::kEvidenceChi: ~Exp(1) on noise or a misplaced window, P_fa 1e-3; faded or not) or
// its frame decoded - NOT only when it decoded: near the floor the frames that decode are the ones
// without deep notches, and a decoded-only pool read ITU Poor 3 dB as AWGN. The same LTS is asked for
// several times (the burst member's meter, its metrics template, the group's re-population): each
// serial joins the profile and the pool at most once.
float StreamingDecoder::sessionFadingIndex(bool decoded, FadingEvidence* frame) const {
    if (frame) *frame = FadingEvidence{};
    if (!waveform_) return 0.0f;
    if (fading_profile_reset_requested_.exchange(false, std::memory_order_acq_rel)) {
        fading_profile_.reset();
        fading_serial_ = 0;
        fading_serial_added_ = false;
        fading_serial_reading_ = {};
        fading_serial_profiled_ = false;
    }
    ofdm::fading_index::LtsPowers powers;
    const uint64_t serial = waveform_->getLastLtsPowers(powers);
    if (serial == 0) {
        // An OFDM frame with no LTS measured nothing; MC-DPSK has its own index.
        if (protocol::isOFDMMode(mode_)) return std::numeric_limits<float>::quiet_NaN();
        float frequency = 0.0f, temporal = 0.0f;
        if (waveform_->getFadingComponents(frequency, temporal)) {  // measurement only
            last_fading_frequency_.store(frequency, std::memory_order_relaxed);
            last_fading_temporal_.store(temporal, std::memory_order_relaxed);
            last_fading_components_valid_.store(true, std::memory_order_release);
        }
        return waveform_->getFadingIndex();
    }
    const double t_s = static_cast<double>(fading_stream_pos_) /
                       static_cast<double>(ultra::waveform::tone_burst_ack::kSampleRate);
    if (serial != fading_serial_) {
        fading_serial_ = serial;
        fading_serial_added_ = false;
        fading_serial_reading_ = {};
        fading_serial_profiled_ = false;
    }
    const bool evidence =
        decoded || static_cast<double>(waveform_->getLastLTSPairChi()) >= lts_cfo::kEvidenceChi;
    if (evidence && !fading_serial_added_) {
        fading_serial_reading_ = fading_profile_.add(powers, t_s, &fading_serial_profiled_);
        fading_serial_added_ = true;
    }
    // The LTS's own evidence: only an LTS that joined the pool measured the channel (a pair that is
    // not a real training pair measured noise). Its temporal term needs the static profile: before
    // one exists, the reading holds the static response too.
    if (frame && fading_serial_added_ && fading_serial_reading_.valid()) {
        const ofdm::fading_index::Reading& r = fading_serial_reading_;
        frame->measured = true;
        frame->index = ofdm::fading_index::indexOf(r.c);
        frame->frequency = ofdm::fading_index::frameIndex(powers);
        if (fading_serial_profiled_) {
            frame->temporal = frame->index;
            frame->temporal_z = r.var > 0.0 ? static_cast<float>(r.c / std::sqrt(r.var))
                                            : std::numeric_limits<float>::quiet_NaN();
        }
    }
    return fading_profile_.published(t_s);
}

// Good/Moderate discriminator: feed one per-frame |H|^2 snapshot (the LTS channel
// magnitude) into the decoder-hosted Doppler-coherence estimator. populateDecodeMetrics
// runs ~once per decoded OFDM frame, so the snapshot cadence IS the inter-frame spacing
// (~1-2 s) — the lag at which Good (slow fading) and Moderate (fast) diverge. Hosting it
// here (not in the demodulator) survives the per-group demodulator recreation.
void StreamingDecoder::noteDopplerCoherenceSnapshot(DecodeResult& result,
                                                    bool channel_evidence_ok) const {
    const float lts_mag = waveform_->getLastLTSChannelMagnitude();
    // ESTIMATOR HYGIENE: feed the coherence estimator ONLY from
    // successful decodes. Failed/false-lock attempts (noise windows, our own
    // deferred-ACK echo) contribute |H| snapshots of TONES (across-carrier
    // CV ~3) — a few such snapshots poison the cumulative lag-1 score below
    // the Moderate threshold, coherenceAdjustedFadingIndex then PINS
    // effective fading high while the real channel reads low, and the
    // ladder grinds to the R1/4 basement on a strong link. The decode verdict
    // is the admission ticket for channel-statistics evidence.
    // `result.success` alone is FALSE by construction on the burst path —
    // populateDecodeMetrics is handed a default-constructed metrics TEMPLATE
    // built BEFORE the LDPC verdict exists, which would starve this estimator
    // to ZERO snapshots on the wideband file path (coherenceScore() 0.0f,
    // valid() false, blind-CV fallback for every rate decision).
    // `channel_evidence_ok` carries the caller's REAL verdict where one exists;
    // evidence is still admitted ONLY on a successful decode.
    if ((result.success || channel_evidence_ok) &&
        std::isfinite(lts_mag) && lts_mag > 0.0f) {
        doppler_coherence_.addSnapshot(lts_mag * lts_mag);
    }
    result.doppler_coherence_score = doppler_coherence_.coherenceScore();
    result.doppler_hz = doppler_coherence_.dopplerHz();
    result.doppler_coherence_valid = doppler_coherence_.valid();
    last_doppler_coherence_score_.store(result.doppler_coherence_score);
    last_doppler_hz_.store(result.doppler_hz);
    last_doppler_coherence_valid_.store(result.doppler_coherence_valid);
    if (result.doppler_coherence_valid) {
        const float sc = result.doppler_coherence_score;
        const bool confident_good = sc >= protocol::connection_policy::kCoherenceGoodThreshold;
        const bool confident_mod = sc <= protocol::connection_policy::kCoherenceModerateThreshold;
        const char* cls = confident_good ? "GOOD"
                                         : (confident_mod ? "MODERATE/POOR" : "uncertain");
        // ADAPTIVITY_AUDIT Case #2: de-pessimize the Wiener correlation model ONLY on a
        // confident Good (slower 0.1 Hz / 1 ms keeps more pilot history -> better
        // estimate). Uncertain / Moderate keep the env-aware Moderate-HF default — and the
        // per-group demod rebuild resets the override, so we never strand a stale Good.
        // 1 ms, not ITU Good's 0.5 ms path spacing: two paths tau apart decorrelate in frequency
        // like a uniform profile ~sqrt(3) tau wide (CTest WienerInterpolator: at 0.5 ms the MSE
        // on an ITU Good channel is 2.5x that at 1 ms).
        if (confident_good) waveform_->setWienerChannelParams(0.1f, 1.0e-3f);
        // Read-only: the scale-invariant coherence-AREA verdict, logged alongside the lag-1
        // score for live cross-platform validation (the area is the radio-agnostic
        // discriminator; hysteresis kCoherenceAreaEnterGood/ExitGood, connection_policy_channel.hpp
        // — see docs/SCALE_INVARIANT_COHERENCE_DISC_2026_06_20.md). No decision reads it.
        const float area = doppler_coherence_.coherenceArea();
        const char* acls = (area >= protocol::connection_policy::kCoherenceAreaEnterGood) ? "GOOD"
                         : (area <  protocol::connection_policy::kCoherenceAreaExitGood) ? "MOD/POOR"
                                                                                        : "uncertain";
        LOG_MODEM(INFO,
                  "[%s] Doppler coherence: score=%.3f doppler=%.3f Hz [%s] area=%.3f [%s] (snaps=%zu) "
                  "vs fading_index=%.3f%s",
                  log_prefix_.c_str(), sc, result.doppler_hz, cls, area, acls,
                  doppler_coherence_.readingCount(), result.lts_fading_index,
                  confident_good ? " (Wiener->Good 0.1Hz/1ms)" : "");
    }
}

// A non-OFDM (MC-DPSK) frame's metrics: the training and data-aided SNRs (routed as the
// level-invariant in-band SNR), or the idle in-band SNR; the OFDM fields cleared.
void StreamingDecoder::populateMcDpskDecodeMetrics(
    DecodeResult& result, float residual_cfo_hz) const {
    result.snr_source = SNRSource::SYNC_QUALITY;
    const auto* mc_waveform = dynamic_cast<const MCDPSKWaveform*>(waveform_.get());
    const bool training_snr_valid =
        mc_waveform && mc_waveform->hasEstimatedSNR() &&
        std::isfinite(mc_waveform->estimatedSNR());
    const bool data_aided_snr_valid =
        mc_waveform && mc_waveform->hasDataAidedSNR() &&
        std::isfinite(mc_waveform->getDataAidedSNRdB());
    if (training_snr_valid) {
        result.has_mcdpsk_training_snr_db = true;
        result.mcdpsk_training_snr_db = mc_waveform->estimatedSNR();
    }
    if (data_aided_snr_valid) {
        result.has_mcdpsk_data_aided_snr_db = true;
        result.mcdpsk_data_aided_snr_db = mc_waveform->getDataAidedSNRdB();
    }
    // The ratiometric MC-DPSK training SNR routes for connected data AND the
    // un-connected handshake (CONNECT/CONNECT_ACK) frames. The idle_in_band
    // meter is noise-only and ASSUMES the received signal sits at the reference
    // level (kModemReferenceInBandRms); on a real radio the RX level is several
    // dB below it, so idle over-reads by the level deficit and picks a
    // too-aggressive connect rate (BUG-CONNECT-SNR-LEVEL). The training SNR
    // (10*log10(signal_power/residual_power), both in-band) is a pure ratio of
    // measured powers -> level-invariant by construction.
    if (mode_ == protocol::WaveformMode::MC_DPSK && training_snr_valid) {
        // #58 BUG-CONNECT-SNR-VARIANCE: prefer the whole-frame data-aided
        // fade-AVERAGED estimate over the single-fade-state training
        // snapshot when this frame's LDPC decode SUCCEEDED
        // (decode-then-measure). Same source tag: same basis, lower
        // variance: the training window is ONE fade state, the frame's
        // CWs span seconds. Fall back to the training value otherwise.
        const bool route_data_aided = result.success && data_aided_snr_valid;
        result.snr_db = route_data_aided ? result.mcdpsk_data_aided_snr_db
                                         : result.mcdpsk_training_snr_db;
        result.snr_source = SNRSource::MCDPSK_IN_BAND;
        result.mcdpsk_snr_routed_data_aided = route_data_aided;
        if (data_aided_snr_valid) {
            LOG_MODEM(INFO,
                      "[%s] MC-DPSK SNR: training=%.1f data_aided=%.1f (routed=%s)",
                      log_prefix_.c_str(), result.mcdpsk_training_snr_db,
                      result.mcdpsk_data_aided_snr_db,
                      route_data_aided ? "data_aided" : "training");
        } else {
            LOG_MODEM(INFO,
                      "[%s] MC-DPSK SNR: training=%.1f data_aided=n/a (routed=training)",
                      log_prefix_.c_str(), result.mcdpsk_training_snr_db);
        }
    } else if (result.has_idle_in_band_snr_db) {
        result.snr_db = result.idle_in_band_snr_db;
        result.snr_source = SNRSource::IDLE_IN_BAND;
    }
    result.ofdm_internal_snr_db = 0.0f;
    result.has_ofdm_broadband_snr_db = false;
    result.ofdm_broadband_snr_db = 0.0f;
    result.lts_fading_index = 0.0f;
    result.lts_residual_cfo_hz = residual_cfo_hz;
    last_ofdm_broadband_snr_db_valid_.store(false);
    last_ofdm_broadband_snr_db_.store(0.0f);
    last_evm_snr_db_valid_.store(false);
    last_evm_snr_db_.store(0.0f);
    LOG_MODEM(DEBUG, "[%s] non-OFDM quality: sync_quality=%.1f dB "
              "idle_in_band=%s%.1f dB routed_snr=%.1f dB (%s)",
              log_prefix_.c_str(), result.sync_quality_db,
              result.has_idle_in_band_snr_db ? "" : "unavailable/",
              result.idle_in_band_snr_db, result.snr_db,
              snrSourceToString(result.snr_source));

    excludeImplausibleUsableSnr(result);
}

// ═══ SNR-SANITY (handoff §4): usable can NEVER exceed channel ═══
// The demod-usable (effective) SNR is the channel's physical S:N minus
// implementation loss — physics forbids usable > channel. When this
// frame carries BOTH a routed usable reading and the per-frame physical
// measurement, a violation beyond the combined measurement slop means
// ONE OF THE METERS IS BROKEN for this frame: log it and downgrade the
// routed source to SYNC_QUALITY, which acceptsRateSelectionSNR already
// rejects — the suspect reading cannot steer a rate decision. One
// frame, never a latch. Margin 2.0 dB = the physical readout's known
// −0.66 dB noise-ref residual + both estimators' per-frame variance;
// tighten alongside the §2 residual fix. This exact invariant caught
// a miscalibrated OFDM estimator from a single operator log line.
// ATTRIBUTION THRESHOLD: the gate may only
// EXCLUDE a reading when its physical reference is a DISTRIBUTION
// (>=3 ring samples — the display's own trust bar), not a single
// snapshot. At the handshake the ring holds 1-2 samples in an unknown
// fade state; excluding the connect frame's ONLY reading would leave the
// entry pick blind (protocol default 15.0/source-none -> DQPSK
// fallback). Single-sample disagreement is logged by the WARN below
// when it trips with n>=3; below that, silence — a snapshot cannot
// convict a meter.
// Two rules for exclusion authority.
// (1) NEVER pre-connected — at the handshake the physical entry CAP
//     already bounds a hot reading physically, so exclusion buys
//     nothing there and a false conviction blinds the entry pick
//     entirely (15.0/source-none default -> DQPSK fallback, against a
//     single trough/ref-glitch physical sample).
// (2) Convict against the ring DISTRIBUTION (mean + spread + margin),
//     never a single sample — on fading, usable and any one physical
//     sample are different fade instants; the invariant usable<=channel
//     only binds same-moment or distribution-vs-distribution.
// (3) Like with like: the reference is the ring's samples at this frame's level and modulation. A
//     physical reading is the power of its own frame's span, so frames sent at different levels read
//     one channel at different values; against a ring of 16-FSK-F frames every DQPSK DATA reading
//     (~4 dB above them on a peak-limited TX) was convicted, and the waveform follow judged a DQPSK
//     spell on the last 16-FSK-F reading (BUG-SNR-SANITY-CROSS-LEVEL).
void StreamingDecoder::excludeImplausibleUsableSnr(DecodeResult& result) const {
    if (result.snr_source != SNRSource::MCDPSK_IN_BAND) return;
    const PhysicalSnrSample self = mcDpskPhysicalSampleOf(result, result.snr_db);
    if (self.level == ReadingLevel::Unknown) return;
    float ph_mean = 0.0f, ph_spread = 0.0f;
    const size_t ph_n = physicalSnrStatsAt(self.level, self.mod, ph_mean, ph_spread);
    if (result.snr_source == SNRSource::MCDPSK_IN_BAND &&
        connected_ &&
        ph_n >= 3 &&
        result.snr_db > ph_mean + ph_spread + 2.0f) {
        LOG_MODEM(WARN,
                  "[%s] SNR-SANITY: usable %.1f dB EXCEEDS channel "
                  "%.1f±%.1f dB (n=%zu, margin 2.0) — meter suspect, "
                  "reading excluded from rate selection for this frame",
                  log_prefix_.c_str(), result.snr_db, ph_mean, ph_spread,
                  ph_n);
        result.snr_source = SNRSource::SYNC_QUALITY;
    }
}

}  // namespace gui
}  // namespace ultra
