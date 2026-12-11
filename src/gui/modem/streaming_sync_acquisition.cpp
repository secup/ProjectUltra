// StreamingDecoder module

#include "ultra/snr_scale.hpp"
#include "streaming_decoder.hpp"
#include "sync/acquisition_mode.hpp"
#include "streaming_decode_policy.hpp"
#include "sync/signal_policy.hpp"
#include "waveform/mc_dpsk_waveform.hpp"
#include "waveform/ofdm_chirp_waveform.hpp"
#include "ultra/in_band.hpp"
#include "ultra/logging.hpp"
#include "protocol/connection_policy.hpp"  // kCoherence{Good,Moderate}Threshold (single source of truth)
#include "ofdm/lts_cfo_update.hpp"         // kEvidenceChi (the fading index's LTS evidence)
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>

namespace ultra {
namespace gui {

namespace decode_policy = streaming_decode_policy;
namespace signal_policy = ::ultra::sync::signal_policy;

namespace {

// Search buffer sizing depends on sync mode:
// - Chirp sync (disconnected): needs ~120k samples for dual chirp correlation
// - Light sync (connected, LTS): needs only ~24k samples (LTS is ~1024 samples)
// Using a smaller buffer when connected cuts per-hop latency from ~2.8s to <1s
constexpr size_t CHIRP_MAX_SEARCH = 120000;   // ~2.5s for dual chirp detection
constexpr size_t LIGHT_SEARCH_SIZE = 9600;    // ~0.20s for connected LTS-only detection

}  // namespace

float StreamingDecoder::cfoAcquisitionRangeHz() const {
    if (const auto* ofdm = dynamic_cast<const OFDMChirpWaveform*>(waveform_.get())) {
        const auto& c = ofdm->getConfig();
        return sync::cfoAcquisitionRangeHzForChirp(c.chirp_f_start, c.chirp_f_end);
    }
    if (const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get())) {
        const auto& c = mc->getConfig();
        return sync::cfoAcquisitionRangeHzForChirp(c.chirp_f_start, c.chirp_f_end);
    }
    return sync::kCfoAcquisitionRangeHz;
}

float StreamingDecoder::chirpPhantomBoundHz() const {
    if (const auto* ofdm = dynamic_cast<const OFDMChirpWaveform*>(waveform_.get())) {
        const auto& c = ofdm->getConfig();
        return signal_policy::chirpMultipathPhantomBoundHz(c.chirp_f_start, c.chirp_f_end,
                                                           c.chirp_duration_ms);
    }
    if (const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get())) {
        const auto& c = mc->getConfig();
        return signal_policy::chirpMultipathPhantomBoundHz(c.chirp_f_start, c.chirp_f_end,
                                                           c.chirp_duration_ms);
    }
    return signal_policy::kWidebandChirpPhantomBoundHz;
}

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
    // Which frames: the 3 dB presence test keeps a noise-only span (a PING training span, a failed
    // frame) out; a frame whose CRC passed has answered presence, so its reading stands down to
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
    result.lts_fading_index = sessionFadingIndex(result.success || channel_evidence_ok);
    result.pilot_frequency_cv = waveform_->getLastPilotFrequencyCV();
    result.pilot_temporal_cv = waveform_->getLastPilotTemporalCV();
    result.pilot_temporal_autocov = waveform_->getLastPilotTemporalAutocov();
    result.pilot_symbol_mean_cv = waveform_->getLastPilotSymbolMeanCV();
    result.lts_residual_cfo_hz = waveform_->getLastLTSResidualCFOHz();
    noteDopplerCoherenceSnapshot(result, channel_evidence_ok);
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
float StreamingDecoder::sessionFadingIndex(bool decoded) const {
    if (!waveform_) return 0.0f;
    if (fading_profile_reset_requested_.exchange(false, std::memory_order_acq_rel)) {
        fading_profile_.reset();
        fading_serial_ = 0;
        fading_serial_added_ = false;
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
    }
    const bool evidence =
        decoded || static_cast<double>(waveform_->getLastLTSPairChi()) >= lts_cfo::kEvidenceChi;
    if (evidence && !fading_serial_added_) {
        fading_profile_.add(powers, t_s);
        fading_serial_added_ = true;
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
                  doppler_coherence_.snapshotCount(), result.lts_fading_index,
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
    // un-connected handshake (PING/CONNECT/CONNECT_ACK) frames. The idle_in_band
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

void StreamingDecoder::armProvisionalBurstAirGate(uint64_t anchor_abs,
                                                  bool proven_full_chirp) {
    const uint64_t guard_samples =
        static_cast<uint64_t>(
            protocol::connection_policy::maxWideOFDMPhysicalTurnAfterAnchorTrainingMs()) *
        static_cast<uint64_t>(protocol::connection_policy::kOFDMSampleRate) / 1000u;
    provisional_burst_anchor_abs_.store(anchor_abs, std::memory_order_relaxed);
    provisional_burst_anchor_full_chirp_.store(proven_full_chirp,
                                                std::memory_order_relaxed);
    uint64_t end = anchor_abs + guard_samples;
    // An anchor before the end a decoded member's position stated is a member of that turn (a
    // half-duplex peer starts no group before its own turn ends): the warm cadence lost a faded member
    // and the group-start search re-found the burst. The ceiling stops at the known end
    // (BUG-REACQUIRE-REARMS-AIR-CEILING: it ran ~11 s past it and the turn's ACK waited for it).
    const uint64_t known_end = position_turn_end_abs_.load(std::memory_order_relaxed);
    if (known_end != 0 && anchor_abs < known_end) {
        if (known_end < end) {
            end = known_end;
            LOG_MODEM(INFO,
                      "[%s] [POSITION] anchor inside the turn a member placed - the air gate keeps "
                      "the turn's end (%.0f ms after the anchor)",
                      log_prefix_.c_str(),
                      static_cast<double>(known_end - anchor_abs) * 1000.0 /
                          static_cast<double>(protocol::connection_policy::kOFDMSampleRate));
        }
    } else if (known_end != 0) {
        position_turn_end_abs_.store(0, std::memory_order_relaxed);  // a new turn
    }
    burst_air_end_abs_.store(end, std::memory_order_relaxed);
    burst_air_end_provisional_.store(true, std::memory_order_relaxed);
}

void StreamingDecoder::clearProvisionalBurstAirGate() {
    if (burst_air_end_provisional_.exchange(false, std::memory_order_relaxed)) {
        provisional_burst_anchor_abs_.store(0, std::memory_order_relaxed);
        provisional_burst_anchor_full_chirp_.store(false, std::memory_order_relaxed);
        burst_air_end_abs_.store(0, std::memory_order_relaxed);
        // The same accepted full anchor arms the no-group backstop.  Reaching
        // this helper means a standalone physical transmission was positively
        // completed (classic frame at that anchor, physical tail, or control),
        // so a synthetic crater ACK ~14.6 s later would be false and can collide
        // with the peer's next turn.  Only disarm when the provisional gate was
        // actually live; later light non-FINAL frames intentionally keep both.
        anchored_burst_backstop_armed_ = false;
        anchored_burst_payload_seen_ = false;
    }
}

// The provisional gate's anchor heads a frame no group structure will follow - a teardown receiver
// rejected it (BUG-TEARDOWN-GATE-LIVELOCK): the gate ends where that frame ends. Its ceiling waits for
// the structure decode that replaces it with the turn's end; a receiver that rejects every DATA frame
// never runs that decode, and a peer resending faster than the ceiling (8.3 s against 12 s) re-armed it
// before it ran out, so the close's retry never keyed. Carrier sense still holds a retry while the peer
// keeps transmitting. Only the gate this anchor armed, and only ever shorter.
void StreamingDecoder::boundProvisionalBurstAirGateToFrame(uint64_t anchor_abs,
                                                          uint64_t frame_end_abs) {
    if (!burst_air_end_provisional_.load(std::memory_order_relaxed) ||
        provisional_burst_anchor_abs_.load(std::memory_order_relaxed) != anchor_abs) {
        return;
    }
    if (burst_air_end_abs_.load(std::memory_order_relaxed) > frame_end_abs) {
        burst_air_end_abs_.store(frame_end_abs, std::memory_order_relaxed);
    }
}

// One sync search pass in searchForSync: its plan, its window and what the detectors found, handed
// from stage to stage.
struct StreamingDecoder::SyncSearchAttempt {
    uint32_t gen_at_start = 0;  // reset_generation_ when the search began
    // The search plan (planSyncSearch); a dual-listen chirp hint overrides it.
    bool connected_data_preamble = false;
    bool use_full_ofdm_anchor_search = false;
    bool use_light_search = false;
    bool structure_anchor_search = false;
    size_t min_search = 0;
    size_t data_symbol_samples = 0;
    bool disconnected_mc_dpsk = false;
    // The search window (a deferred replay, a chirp hint, or the controller's window).
    std::vector<float> search_buffer;
    size_t search_start = 0;
    size_t search_start_abs = 0;
    bool used_warm_timed_window = false;
    bool used_warm_narrow_window = false;
    size_t warm_narrow_end_abs = 0;
    size_t warm_narrow_candidate_span_samples = 0;
    bool replaying_deferred_future_sync = false;
    bool replaying_external_anchor = false;
    size_t pre_floor_lead = 0;
    // The detection (runSyncDetectors, deferSyncBeyondLiveAudio).
    SyncResult sync_result;
    bool found = false;
    bool narrow_sync_found = false;
    bool wide_sync_found = false;  // the wideband chirp, found by the idle decoder's dual-listen
    bool used_full_anchor_fallback = false;
    bool used_structure_anchor = false;
    float search_ms = 0.0f;
    signal_policy::TrainingStartDecision training_start;
};

// One search pass for the next frame's sync: plan the search for the receiver's state, take the
// window (a deferred exact-window replay, a dual-listen chirp hint, or the next stretch of the
// ring), run the detectors, then accept a candidate whose training is live (SYNC_FOUND) or note
// the miss.
void StreamingDecoder::searchForSync() {
    if (!waveform_) return;

    // ACK-LISTEN tone-lock guard: while this station's
    // tone-burst ACK monitor is armed (we sent a burst and await the peer's 4-FSK ACK —
    // half-duplex, the peer cannot be sending OFDM), suppress the warm DATA-sync
    // acceptance paths in the SyncController so the ACK tone cannot S&C-false-lock the
    // OFDM searcher and race the tone monitor for the same samples (missed-ACK
    // spirals). The dual-chirp path stays live. Refreshed every search
    // pass; disarms automatically with the monitor.
    sync_controller_.setAckListenSuppressDataSync(
        connected_ &&
        protocol::isOFDMMode(mode_) && toneMonitorArmed());

    SyncSearchAttempt ctx;
    // Save generation counter - if reset() is called during our search,
    // we'll detect it and discard our results
    ctx.gen_at_start = pass_generation_;  // the boundary's: a reset since it is seen

    // Get preamble size from waveform
    size_t preamble = static_cast<size_t>(waveform_->getPreambleSamples());

    fireAnchoredBurstBackstopIfDue();
    planSyncSearch(ctx, preamble);
    if (takeDeferredFutureSyncWindow(ctx)) {
        return;
    }
    takeExternalChirpHintWindow(ctx);
    if (!acquireSyncSearchWindow(ctx)) {
        return;
    }
    runSyncDetectors(ctx);

    // Check if reset() was called during our search - if so, discard results
    if (reset_generation_.load() != ctx.gen_at_start) {
        LOG_MODEM(INFO, "[%s] searchForSync: ABORTED - reset() called during search", log_prefix_.c_str());
        return;
    }

    if (deferSyncBeyondLiveAudio(ctx)) {
        return;
    }
    acceptDetectedSync(ctx);

    // The acceptance callback is allowed to trigger a lifecycle transition, and it
    // runs after the generation check above (once the training position is live),
    // so the generation is checked again.
    if (reset_generation_.load() != ctx.gen_at_start) {
        LOG_MODEM(INFO,
                  "[%s] searchForSync: ABORTED - reset() called by sync acceptance",
                  log_prefix_.c_str());
        return;
    }

    // Log timing: sync_controller_.ring_.total_fed_ tells us how much audio has arrived
    float audio_sec = sync_controller_.ring_.total_fed_ / 48000.0f;
    if (ctx.found || ctx.search_ms > 100) {  // Log if found or if search was slow
        LOG_MODEM(INFO, "[%s] searchForSync: audio=%.2fs, search=%.1fms, found=%d, corr=%.3f",
                  log_prefix_.c_str(), audio_sec, ctx.search_ms, ctx.found ? 1 : 0, ctx.sync_result.correlation);
    }

    if (ctx.found) {
        measureBurstNoiseReference(ctx);
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        commitSyncLocked(ctx);
    } else if (!ctx.search_buffer.empty()) {
        noteSyncSearchMiss(ctx);
    }
}

// ANCHORED-BURST ACK BACKSTOP: fire once when the sample clock passes
// the max group window since an accepted expected anchor with nothing
// framed (descriptor unreadable in a deep fade -> no group -> no ack -> the
// sender RTO-starves at a pinned rung). ~12.5 s covers descriptor + anchor
// + an 8-frame group; the sender's RTO fires ~11 s AFTER its burst ends
// (~anchor+21 s), so the backstop ack beats it comfortably.
void StreamingDecoder::fireAnchoredBurstBackstopIfDue() {
if (peer_turn_completed_elsewhere_.exchange(false, std::memory_order_acquire)) {
    // The turn this anchor began completed on the other decoder (notePeerTurnCompletedElsewhere):
    // a re-confirm ACK for it would be false, as in clearProvisionalBurstAirGate.
    anchored_burst_backstop_armed_ = false;
    anchored_burst_payload_seen_ = false;
}
if (anchored_burst_backstop_armed_) {
    size_t fed_now;
    {
        std::lock_guard<std::mutex> abl(sync_controller_.ring_.buffer_mutex_);
        fed_now = sync_controller_.ring_.total_fed_;
    }
    // DERIVED from the burst policy (GROUP-SIZE co-fix #1): the ceiling
    // clamp maxes at 12,000 ms of group air + 1,410 ms full descriptor +
    // ~1.2 s margin ≈ 14.6 s. A fixed 600k (12.5 s) fired MID-BURST once
    // groups exceed ~10 frames — the adaptivity-bug class. It does NOT beat
    // the sender's RTO for short groups (INFLIGHT-RTO table, 8-16 s): the
    // connection withholds a re-confirm that cannot end before the resend
    // (anchoredBackstopReconfirmFits, BUG-BACKSTOP-RACES-RTO).
    constexpr size_t kBackstopWindowSamples =
        static_cast<size_t>(protocol::connection_policy::kOFDMSampleRate / 1000) *
        protocol::connection_policy::kAnchoredBackstopWindowMs;
    if (fed_now > anchored_burst_backstop_arm_abs_ + kBackstopWindowSamples) {
        const bool payload_seen = anchored_burst_payload_seen_;
        anchored_burst_backstop_armed_ = false;
        anchored_burst_payload_seen_ = false;
        LOG_MODEM(WARN,
                  "[%s] ANCHORED-BURST BACKSTOP: expected anchor framed no "
                  "group within the window — requesting re-confirm ack "
                  "(payload_seen=%d)",
                  log_prefix_.c_str(), payload_seen ? 1 : 0);
        // Provenance for the frontend's listen-before-ACK: the ACK this callback
        // produces was requested by a TIMER, not by a decode (INV-TONE-ACK-005).
        stampAnchoredBackstop();
        if (anchored_burst_no_group_callback_) {
            anchored_burst_no_group_callback_(payload_seen);
        }
    }
}
}

// The search for this pass: the light LTS window (connected: the warm cadence window, the frame
// contiguous with the last one decoded), the frame-structure detector (a connected group start, and
// any connected frame at an unknown position), or the dual-chirp search (full anchor, or
// disconnected), and its window size.
void StreamingDecoder::planSyncSearch(SyncSearchAttempt& ctx, size_t preamble) {
    size_t chirp_min_search = std::min(preamble + 65000, CHIRP_MAX_SEARCH);
    ctx.connected_data_preamble = connected_ && waveform_->supportsDataPreamble();
    // Any connected OFDM waveform anchors its groups on a dual chirp (wideband 300-2700 Hz,
    // narrowband 1250-1750 Hz), so OFDM_NARROW searches for it too (BUG-NARROW-NO-ANCHOR).
    ctx.use_full_ofdm_anchor_search =
        ctx.connected_data_preamble && sync_controller_.expect_full_ofdm_anchor_ &&
        protocol::isOFDMMode(mode_);
    // Each search attempt re-derives the expected-anchor mark; only the
    // connected full-anchor accept below sets it.
    last_sync_expected_full_anchor_ = false;
    ctx.use_light_search = ctx.connected_data_preamble && !ctx.use_full_ofdm_anchor_search;
    // STRUCTURE ACQUISITION (sync/acquisition_mode.hpp). The connected GROUP-START search runs
    // the chi frame-structure detector on a SHORT window
    // (SyncController::structureSearchWindowSamples: every frame is wholly inside the first
    // two windows that see it), so a group start is acquired about one template span after it
    // begins (the one-codeword control frame: wideband ~0.45 s, 500 Hz ~1.3 s) instead of after a
    // 2.5 s chirp-search window. The light-LTS path serves only the warm cadence window
    // (the frame contiguous with the last one decoded: a kept descriptor's group head, the next
    // frame of a turn decoded frame by frame); a light pass with no due cadence window arms this
    // search instead (SyncController::acquireSearchWindow, frame_arrival_policy::cadenceWindowDue).
    // The handshake-confirmation window keeps the chirp search: the half-open MC-DPSK CONNECT
    // fallback needs a real dual-chirp lock (MC-DPSK has no OFDM structure to detect).
    // OFDM_NARROW runs it on the 2048/21 grid. A receiver that joined
    // without a handshake (sync::chirpGroupAcquisition) waits for a dual chirp instead.
    const size_t structure_span =
        (ctx.use_full_ofdm_anchor_search && !sync::chirpGroupAcquisition() &&
         (mode_ == protocol::WaveformMode::OFDM_CHIRP ||
          mode_ == protocol::WaveformMode::OFDM_NARROW))
            ? waveform_->frameStructureSpanSamples()
            : 0;
    // A 500 Hz data group whose descriptor announced a full chirp (a resend, a mode switch) is
    // found on that chirp: the structure detector has few known cells on the 21-carrier grid and
    // misses the first frame behind the chirp (GUI Good 10 dB: the resend group completed past the
    // sender's timeout, three resends in a row).
    const bool announced_narrow_chirp =
        mode_ == protocol::WaveformMode::OFDM_NARROW && sync_controller_.announced_chirp_anchor_;
    ctx.structure_anchor_search =
        structure_span > 0 && !announced_narrow_chirp &&
        !handshake_confirmation_pending_.load(std::memory_order_acquire);
    // Buffer sizing by search type:
    //  - light LTS: the warm cadence plan sizes it (SyncController::acquireSearchWindow);
    //    LIGHT_SEARCH_SIZE is the wide-window reference its thresholds are scaled from.
    //  - full dual-chirp anchor: MUST be the full chirp search size. The reduced
    //    connected window (preamble+65k ≈ 96k) is a light-LTS latency optimization and
    //    is WRONG for dual-chirp detection: when the search position lags live audio
    //    (e.g. after a burst group, BRAVO trails ~2.4s), the up-chirp lands deep in the
    //    window and the down-chirp (≈28.8k samples later) falls outside a 96k buffer →
    //    detectDualChirp reports "down NOT found" and MISSes despite a 0.99 up-chirp.
    //    This stranded the post-burst Winlink-B2F FF/turnaround frame (BUG-TNC-B2F turnaround).
    //  - disconnected chirp: the existing chirp_min_search (no lag at connect time).
    ctx.min_search =
        ctx.use_light_search
            ? LIGHT_SEARCH_SIZE
            : (ctx.structure_anchor_search
                   ? sync::SyncController::structureSearchWindowSamples(structure_span)
                   : (ctx.use_full_ofdm_anchor_search ? CHIRP_MAX_SEARCH : chirp_min_search));
    ctx.data_symbol_samples =
        (ctx.use_light_search && waveform_)
            ? static_cast<size_t>(std::max(1, waveform_->getSamplesPerSymbol()))
            : 0;

    ctx.disconnected_mc_dpsk =
        !connected_ && mode_ == protocol::WaveformMode::MC_DPSK;
}

// A previous detector pass may have proved the chirps while announcing a
// training start just beyond live audio. Do not advance/search elsewhere in
// the meantime. Once that exact absolute position arrives, replay the exact
// immutable detector window; the candidate is re-found without reading any
// unwritten ring memory or relying on a modular cursor reconstruction.
// True when the search waits for that position.
bool StreamingDecoder::takeDeferredFutureSyncWindow(SyncSearchAttempt& ctx) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    if (deferred_future_sync_.valid) {
        if (deferred_future_sync_.generation != ctx.gen_at_start) {
            deferred_future_sync_ = {};
        } else if (sync_controller_.ring_.total_fed_ <
                   deferred_future_sync_.wait_until_abs) {
            return true;
        } else {
            ctx.search_buffer = std::move(deferred_future_sync_.search_buffer);
            ctx.search_start_abs = deferred_future_sync_.search_start_abs;
            ctx.search_start = sync_controller_.ring_.absoluteToRingLocked(ctx.search_start_abs);
            ctx.min_search = ctx.search_buffer.size();
            ctx.used_warm_timed_window =
                deferred_future_sync_.used_warm_timed_window;
            ctx.used_warm_narrow_window =
                deferred_future_sync_.used_warm_narrow_window;
            ctx.warm_narrow_end_abs = deferred_future_sync_.warm_narrow_end_abs;
            ctx.warm_narrow_candidate_span_samples =
                deferred_future_sync_.warm_narrow_candidate_span_samples;
            deferred_future_sync_ = {};
            ctx.replaying_deferred_future_sync = true;
        }
    }
    return false;
}

// DUAL-LISTEN CHIRP HINT (BUG-CONNECTED-OFDM-IGNORES-CHIRP). A connected OFDM receiver's
// group search runs the frame-structure detector only, so a frame that carries a full dual
// chirp - every DISCONNECT, TURN_REQUEST, TURNOVER, RTO resend - is found only when its
// structure statistic clears a false-lock budget of one per hour: on ITU Good 8-10 dB the
// first DISCONNECT went unanswered in 12 % of closes, and once all three (the peer's host never
// learned the session ended) while the MC-DPSK listener locked their chirps at 21 dB. The
// listener's lock is the hint: run this decoder's own chirp+LTS detector, once, on the window
// around it - the chirp-mode search, at a position a chirp detector has already proven. No
// search cursor moves; a hint into audio already decoded is dropped.
void StreamingDecoder::takeExternalChirpHintWindow(SyncSearchAttempt& ctx) {
    if (!ctx.replaying_deferred_future_sync && ctx.connected_data_preamble &&
        mode_ == protocol::WaveformMode::OFDM_CHIRP) {
        // The MC-DPSK detector's training start is the dual chirp's end: up-chirp, gap, down-chirp
        // (2 x 28800 samples at 48 kHz) before it. A lead of one search backtrack (the TX lead-in,
        // CFO peak shift and the two slots' feed skew) and a tail through the OFDM LTS.
        constexpr size_t kHintChirpSpan = 57600;
        constexpr size_t kHintLead = kHintChirpSpan + 9600;
        constexpr size_t kHintTail = 24000;
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        if (external_anchor_valid_) {
            const size_t total = sync_controller_.ring_.total_fed_;
            const size_t cap = sync_controller_.ring_.buffer_capacity_samples_;
            const size_t oldest_abs = total > cap ? total - cap : 0;
            const size_t start_abs =
                external_anchor_abs_ > kHintLead ? external_anchor_abs_ - kHintLead : 0;
            const size_t end_abs = external_anchor_abs_ + kHintTail;
            // Decoded already: behind the search floor, or inside the span of the last group this
            // decoder delivered (its descriptor's anchor included). The burst path moves only the
            // correlation cursor, never the floor, so a structure-acquired group left the floor
            // short of its own anchor and the late hint replayed it: the group delivered twice,
            // two ACKs, the outcome counted twice (BUG-HINT-REPLAYS-DECODED-BURST).
            const bool in_delivered_group =
                delivered_group_hi_abs_ > delivered_group_lo_abs_ &&
                external_anchor_abs_ >= delivered_group_lo_abs_ &&
                external_anchor_abs_ < delivered_group_hi_abs_;
            const bool consumed = in_delivered_group ||
                                  (sync_controller_.ring_.search_floor_abs_valid_ &&
                                   sync_controller_.ring_.search_floor_abs_ > external_anchor_abs_);
            if (consumed || start_abs < oldest_abs) {
                external_anchor_valid_ = false;  // decoded already, or no longer in the ring
            } else if (total >= end_abs) {
                external_anchor_valid_ = false;
                ctx.search_buffer.resize(end_abs - start_abs);
                const size_t ring_start = sync_controller_.ring_.absoluteToRingLocked(start_abs);
                for (size_t i = 0; i < ctx.search_buffer.size(); ++i) {
                    ctx.search_buffer[i] = sync_controller_.ring_.buffer_[
                        sync_controller_.ring_.wrapRingIndexLocked(ring_start + i)];
                }
                ctx.search_start_abs = start_abs;
                ctx.search_start = ring_start;
                ctx.min_search = ctx.search_buffer.size();
                ctx.replaying_external_anchor = true;
                ctx.use_full_ofdm_anchor_search = true;
                ctx.use_light_search = false;
                ctx.structure_anchor_search = false;
                LOG_MODEM(INFO, "[%s] Dual-listen chirp hint: chirp+LTS search at abs=%zu",
                          log_prefix_.c_str(), external_anchor_abs_);
            }
        }
    }
}

// The controller's next search window when no replay or hint supplied one. False when the ring
// does not hold a window yet.
bool StreamingDecoder::acquireSyncSearchWindow(SyncSearchAttempt& ctx) {
    if (!ctx.replaying_deferred_future_sync && !ctx.replaying_external_anchor) {
        auto win = sync_controller_.acquireSearchWindow(
            ctx.use_light_search, ctx.connected_data_preamble, ctx.disconnected_mc_dpsk,
            ctx.min_search, ctx.data_symbol_samples,
            CORRELATION_STEP);
        if (!win.ready) return false;
        ctx.search_buffer = std::move(win.search_buffer);
        ctx.search_start = win.search_start;
        ctx.search_start_abs = win.search_start_abs;
        ctx.min_search = win.min_search;
        ctx.used_warm_timed_window = win.used_warm_timed_window;
        ctx.used_warm_narrow_window = win.used_warm_narrow_window;
        ctx.warm_narrow_end_abs = win.warm_narrow_end_abs;
        ctx.warm_narrow_candidate_span_samples = win.warm_narrow_candidate_span_samples;
        ctx.pre_floor_lead = std::min(win.pre_floor_lead_samples, ctx.search_buffer.size());
    }
    return true;
}

// Runs the planned detector on the window: light LTS sync, the frame-structure detector, or the
// dual chirp (with the full-anchor LTS fallback and, idle, the narrowband dual-listen chirp).
void StreamingDecoder::runSyncDetectors(SyncSearchAttempt& ctx) {
    // Search for sync (no lock held - this is the slow part)
    auto search_start_time = std::chrono::steady_clock::now();

    waveform_->reset();

    // When connected, use light sync (LTS training symbols, no chirp) after the
    // first connected OFDM frame has established an OFDM-specific chirp+LTS anchor.
    // Reject false positives where data autocorrelation produces spurious peaks
    // (observed up to 0.63). Real LTS correlation is always >0.81 even on
    // moderate fading.
    // Coherent modes need higher sync quality — badly-synced frames always fail
    // because stale LTS phases can't be recovered by DD tracking alone.
    const bool is_coherent = (current_modulation_ == Modulation::QPSK ||
                              current_modulation_ == Modulation::BPSK);
    // Narrowband LTS has ~35% of wideband energy (21 vs 59 carriers) → lower correlation peak
    const bool is_narrowband = (mode_ == protocol::WaveformMode::OFDM_NARROW);
    // LTS sync thresholds.
    // True LTS peaks: 0.85-0.99 (clean), but Moderate SNR12 hardware traces
    // show real tail DATA can dip to ~0.52-0.56. Data autocorrelation noise is
    // usually 0.20-0.45; candidates admitted near the low end still pass the
    // downstream LLR/LDPC gates before they can be accepted as frames.
    const size_t light_sync_candidate_window_samples =
        ctx.used_warm_narrow_window ? ctx.warm_narrow_candidate_span_samples : LIGHT_SEARCH_SIZE;
    const auto light_sync_thresholds = signal_policy::lightSyncThresholds(
        is_coherent, is_narrowband, connected_, sync_controller_.syncRejectStreak(),
        ctx.used_warm_narrow_window, LIGHT_SEARCH_SIZE,
        light_sync_candidate_window_samples);

    if (ctx.use_light_search) {
        // The connected-data light-LTS DETECTION + acceptance live on the controller
        // (detectConnectedLightSync); the decoder passes its current waveform + the search window
        // (always a due warm cadence window) and fires the data-sync-accepted callback on success.
        // The window's ABSOLUTE start: the WARM position gate compares it with the absolute
        // next-expected sample; a ring position matches it only until the 50 s ring first wraps
        // (BUG-POSITION-GATE-RING-VS-ABS).
        ctx.found = sync_controller_.detectConnectedLightSync(
            waveform_.get(), ctx.search_buffer.data(), ctx.search_buffer.size(),
            ctx.search_start_abs,
            is_coherent, connected_, light_sync_thresholds, CORR_DETECT_THRESHOLD,
            cfo_tracker_.tracked(), ctx.sync_result);
    } else if (ctx.structure_anchor_search) {
        // One search pass per CORRELATION_STEP of new audio: a per-pass false-lock budget of
        // step / (1 h of audio) bounds false group-start locks to one per hour of continuous
        // connected searching (a probability constant; the detector splits it over its tests).
        const double false_alarm_budget = signal_policy::connectedSearchPassFalseLockBudget(
            CORRELATION_STEP, static_cast<double>(protocol::connection_policy::kOFDMSampleRate));
        auto st = sync_controller_.detectStructureAnchor(
            waveform_.get(), ctx.search_buffer.data(), ctx.search_buffer.size(), connected_,
            cfo_tracker_.tracked(), false_alarm_budget, ctx.sync_result);
        ctx.found = st.found;
        ctx.used_structure_anchor = st.found;
    } else {
        // Use full sync detection with chirp (wideband)
        ctx.found = waveform_->detectSync(
            SampleSpan(ctx.search_buffer.data(), ctx.search_buffer.size()),
            ctx.sync_result, CORR_DETECT_THRESHOLD);

        if (!ctx.found && ctx.use_full_ofdm_anchor_search) {
            // The full-anchor light-LTS fallback (the §16 phase-5 trace +
            // detectDataSync + control-threshold evaluation + streak update + weak-accept) lives on
            // the controller; the decoder passes its waveform + the search window and fires the
            // data-sync-accepted callback on success.
            // The LTS-type fallback keeps the strict post-frame floor: skip the chirp-only lead
            // (false LTS locks in a decoded frame's tail are what the floor exists to stop).
            auto fb = sync_controller_.detectFullAnchorFallback(
                waveform_.get(), ctx.search_buffer.data() + ctx.pre_floor_lead,
                ctx.search_buffer.size() - ctx.pre_floor_lead, ctx.search_start,
                ctx.min_search, is_narrowband, connected_, CORR_DETECT_THRESHOLD,
                cfo_tracker_.tracked(),
                signal_policy::connectedSearchPassFalseLockBudget(
                    CORRELATION_STEP,
                    static_cast<double>(protocol::connection_policy::kOFDMSampleRate)),
                ctx.sync_result);
            if (fb.found) {
                ctx.found = true;
                ctx.used_full_anchor_fallback = fb.used_full_anchor_fallback;
                ctx.sync_result.start_sample += static_cast<int>(ctx.pre_floor_lead);
            }
        }

        // Dual-listen: if the decoder's own waveform found nothing, the other bandwidth's chirp
        tryOtherBandwidthDualListenSync(ctx);
    }

    auto search_end_time = std::chrono::steady_clock::now();
    ctx.search_ms =
        std::chrono::duration<float, std::milli>(search_end_time - search_start_time).count();
}

// Dual-listen while idle, both ways (BUG-STICKY-NARROWBAND-DETECTION): the bandwidth is the CALL's,
// not the station's. An idle decoder listens on the wideband MC-DPSK waveform and searches the 500 Hz
// chirp when that finds nothing; after a narrowband lock its waveform is the 500 Hz profile (the
// CONNECT that follows a narrowband PING rides it), and then the wideband chirp is the other one.
// Without that search the station stayed deaf to every wideband caller after one 500 Hz call.
void StreamingDecoder::tryOtherBandwidthDualListenSync(SyncSearchAttempt& ctx) {
    if (ctx.found || connected_) return;
    if (waveformIsNarrowbandMcDpsk()) {
        tryWidebandDualListenSync(ctx);
    } else {
        tryNarrowbandDualListenSync(ctx);
    }
}

bool StreamingDecoder::isNarrowbandMcDpsk(const IWaveform* wf) {
    const auto* mc = dynamic_cast<const MCDPSKWaveform*>(wf);
    if (mc == nullptr) return false;
    static const MultiCarrierDPSKConfig narrow = mc_dpsk_presets::narrowband();
    const MultiCarrierDPSKConfig& c = mc->getConfig();
    return c.chirp_f_start == narrow.chirp_f_start && c.chirp_f_end == narrow.chirp_f_end;
}

std::unique_ptr<IWaveform> StreamingDecoder::makeWidebandMcDpskWaveform() const {
    // As setMode builds it: the session profile, the session's constellation
    // (BUG-MCDPSK-REBUILD-DROPS-MODULATION), the carrier mask.
    auto mc = WaveformFactory::createMCDPSK(mc_dpsk_config_);
    if (mc && isMcDpskModulation(current_modulation_)) {
        mc->configure(current_modulation_, code_rate_);
    }
    if (mc) mc->setCarrierMask(carrier_mask_);
    return mc;
}

// The wideband MC-DPSK chirp while the idle waveform is the 500 Hz one: the same detector and the
// same acceptance as when the wideband waveform is the decoder's own (no gate is added or dropped
// by which of the two searches first).
void StreamingDecoder::tryWidebandDualListenSync(SyncSearchAttempt& ctx) {
    if (!wide_listen_waveform_) {
        wide_listen_waveform_ = WaveformFactory::createMCDPSK(mc_dpsk_config_);
        LOG_MODEM(INFO, "[%s] Dual-listen: wideband MC-DPSK chirp search initialized",
                  log_prefix_.c_str());
    }
    if (!wide_listen_waveform_) return;
    SyncResult wide_result;
    if (wide_listen_waveform_->detectSync(
            SampleSpan(ctx.search_buffer.data(), ctx.search_buffer.size()), wide_result,
            CORR_DETECT_THRESHOLD)) {
        ctx.found = true;
        ctx.wide_sync_found = true;
        ctx.sync_result = wide_result;
    }
}

// Dual-listen while idle: the narrowband MC-DPSK chirp, when the wideband detectors found nothing.
void StreamingDecoder::tryNarrowbandDualListenSync(SyncSearchAttempt& ctx) {
    if (!ctx.found && !connected_) {
        // Lazy-init narrowband waveform on first use
        if (!narrow_waveform_initialized_) {
            // Create narrowband MC-DPSK waveform for chirp detection
            // Uses 1250-1750 Hz chirp, 4 carriers @ 1300-1700 Hz
            narrow_waveform_ = WaveformFactory::createNarrowbandMCDPSK();
            narrow_waveform_initialized_ = true;
            LOG_MODEM(INFO, "[%s] Dual-listen: narrowband MC-DPSK waveform initialized",
                      log_prefix_.c_str());
        }

        if (narrow_waveform_) {
            SyncResult narrow_result;
            bool narrow_found = narrow_waveform_->detectSync(
                SampleSpan(ctx.search_buffer.data(), ctx.search_buffer.size()),
                narrow_result, CORR_DETECT_THRESHOLD);

            // A narrowband lock switches this idle receiver to narrowband for good, so it must be
            // a real narrowband dual chirp: correlation at the detection threshold and an offset
            // inside the acquisition range. A wideband PONG's sweep crosses 1250-1750 Hz; a
            // fragment of it can match at very low corr with a large gap error (e.g. 58.9 Hz on
            // the narrow chirp's 96 samples/Hz, under ChirpSync's 100 Hz sanity bound) and leave
            // the station deaf to every wideband caller (BUG-FALSE-NARROWBAND-LOCK).
            if (narrow_found &&
                (narrow_result.correlation < CORR_DETECT_THRESHOLD ||
                 std::abs(narrow_result.cfo_hz) > sync::kNarrowbandCfoAcquisitionRangeHz)) {
                LOG_MODEM(INFO,
                          "[%s] Dual-listen: narrowband candidate rejected (corr=%.3f, CFO=%.1f Hz)",
                          log_prefix_.c_str(), narrow_result.correlation, narrow_result.cfo_hz);
                narrow_found = false;
            }
            if (narrow_found) {
                ctx.found = true;
                ctx.narrow_sync_found = true;
                ctx.sync_result = narrow_result;
            }
        }
    }
}

// The detected training start against live audio: an invalid offset rejects the candidate, one
// beyond live audio keeps the detector's exact window for replay once it arrives. True when the
// candidate is deferred.
bool StreamingDecoder::deferSyncBeyondLiveAudio(SyncSearchAttempt& ctx) {
    if (ctx.found) {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        ctx.training_start = signal_policy::classifyDetectedTrainingStart(
            ctx.search_start_abs, ctx.sync_result.start_sample,
            sync_controller_.ring_.total_fed_);
        if (ctx.training_start.disposition ==
            signal_policy::TrainingStartDisposition::INVALID) {
            LOG_MODEM(ERROR,
                      "[%s] searchForSync: detector returned invalid training offset=%d "
                      "for search_start_abs=%zu; rejecting candidate",
                      log_prefix_.c_str(), ctx.sync_result.start_sample, ctx.search_start_abs);
            ctx.found = false;
        } else if (ctx.training_start.disposition ==
                   signal_policy::TrainingStartDisposition::DEFER) {
            // Preserve the detector's immutable input instead of preserving a
            // modular cursor. The latter can wrap or be load-shed while we wait;
            // the former deterministically re-finds the exact chirp candidate.
            deferred_future_sync_ = {};
            deferred_future_sync_.valid = true;
            deferred_future_sync_.generation = ctx.gen_at_start;
            deferred_future_sync_.wait_until_abs = ctx.training_start.detected_abs;
            deferred_future_sync_.search_start_abs = ctx.search_start_abs;
            deferred_future_sync_.search_buffer = std::move(ctx.search_buffer);
            deferred_future_sync_.used_warm_timed_window = ctx.used_warm_timed_window;
            deferred_future_sync_.used_warm_narrow_window = ctx.used_warm_narrow_window;
            deferred_future_sync_.warm_narrow_end_abs = ctx.warm_narrow_end_abs;
            deferred_future_sync_.warm_narrow_candidate_span_samples =
                ctx.warm_narrow_candidate_span_samples;
            LOG_MODEM(INFO,
                      "[%s] searchForSync: detector training starts after live audio "
                      "(abs=%zu total_fed=%zu missing=%zu); deferring exact-window "
                      "replay",
                      log_prefix_.c_str(), ctx.training_start.detected_abs,
                      sync_controller_.ring_.total_fed_.load(),
                      ctx.training_start.samples_missing);
            return true;
        }
    }
    return false;
}

// A live candidate's acceptance: the bandwidth it was found in (switching an idle receiver to
// narrowband), the expected-anchor marks and backstop, and the data-sync-accepted callback.
void StreamingDecoder::acceptDetectedSync(SyncSearchAttempt& ctx) {
    if (ctx.found) {
        sync_controller_.announced_chirp_anchor_ = false;  // consumed by this acquisition
        // The lock's own bandwidth, every lock, both ways (BUG-STICKY-NARROWBAND-DETECTION: a
        // NARROW reading was never undone, so every later PING read narrowband).
        if (ctx.narrow_sync_found) {
            detected_bandwidth_.store(BandwidthMode::NARROW, std::memory_order_release);
            // Switch only after the training position is live. A deferred lock
            // must not mutate the active decoder before it is accepted.
            {
                std::lock_guard<std::mutex> lk(sync_controller_.ring_.buffer_mutex_);
                waveform_ = WaveformFactory::createNarrowbandMCDPSK(mc_dpsk_config_);
            }
            LOG_MODEM(INFO,
                      "[%s] Dual-listen: NARROWBAND chirp detected! corr=%.3f, "
                      "CFO=%.1f Hz, switched to narrowband MC-DPSK",
                      log_prefix_.c_str(), ctx.sync_result.correlation,
                      ctx.sync_result.cfo_hz);
        } else if (ctx.wide_sync_found) {
            detected_bandwidth_.store(BandwidthMode::WIDE, std::memory_order_release);
            {
                std::lock_guard<std::mutex> lk(sync_controller_.ring_.buffer_mutex_);
                waveform_ = makeWidebandMcDpskWaveform();
            }
            LOG_MODEM(INFO,
                      "[%s] Dual-listen: WIDEBAND chirp detected after a 500 Hz call, corr=%.3f, "
                      "CFO=%.1f Hz, switched to wideband MC-DPSK",
                      log_prefix_.c_str(), ctx.sync_result.correlation,
                      ctx.sync_result.cfo_hz);
        } else {
            // Found by the decoder's own waveform: the lock is on that waveform's band.
            const bool narrow = mode_ == protocol::WaveformMode::OFDM_NARROW ||
                                waveformIsNarrowbandMcDpsk();
            detected_bandwidth_.store(narrow ? BandwidthMode::NARROW : BandwidthMode::WIDE,
                                      std::memory_order_release);
        }

        const bool expected_full_anchor_found =
            ctx.use_full_ofdm_anchor_search && !ctx.used_full_anchor_fallback;
        if (expected_full_anchor_found) {
            LOG_MODEM(INFO,
                      "[%s] Full OFDM anchor sync detected while connected (corr=%.2f)",
                      log_prefix_.c_str(), ctx.sync_result.correlation);
            // Only an accepted, live training position may arm group/backstop
            // side effects. The former clamp fired these early for a candidate
            // whose training did not exist in the ring yet.
            last_sync_expected_full_anchor_ = true;
            anchored_burst_backstop_armed_ = true;
            anchored_burst_payload_seen_ = false;
            // Timed from the anchor's training start on the sample clock - where
            // the sender's group begins - not from the moment this search accepted
            // it (0.5-1.5 s of search latency later): the window and the
            // connection's fit test against the sender's RTO both assume it.
            anchored_burst_backstop_arm_abs_ = ctx.training_start.detected_abs;
            noteGroupStartAbs(ctx.training_start.detected_abs);
        }
        if (ctx.connected_data_preamble && data_sync_accepted_callback_) {
            data_sync_accepted_callback_(ctx.sync_result.correlation);
        }
    }
}

// Burst-time noise reference: in-band RMS of the silent inter-chirp gap
// of THIS frame. Correct on constant-noise channels (real radio, OTASim)
// AND on S:N-holding channel sims whose noise level tracks the signal
// (idle floor != burst floor there). Center 60% of the gap only:
// the skipped leading edge doubles as FIR-transient priming and dodges
// chirp ringing + multipath tails; the trailing edge dodges timing error.
void StreamingDecoder::measureBurstNoiseReference(const SyncSearchAttempt& ctx) {
    sync_noise_ref_rms_ = 0.0f;
    sync_noise_ref_samples_ = 0;
    if (ctx.sync_result.interchirp_gap_len > 0 &&
        ctx.sync_result.interchirp_gap_start_sample >= 0) {
        const size_t gs = std::min(
            static_cast<size_t>(ctx.sync_result.interchirp_gap_start_sample),
            ctx.search_buffer.size());
        const size_t glen = std::min(
            static_cast<size_t>(ctx.sync_result.interchirp_gap_len),
            ctx.search_buffer.size() - gs);
        const size_t skip = glen / 5;
        if (glen > 2 * skip + 480) {  // >=10 ms usable
            const in_band::Power gap = in_band::spanPower(
                std::span<const float>(ctx.search_buffer.data() + gs, glen - skip), skip);
            sync_noise_ref_rms_ = static_cast<float>(std::sqrt(gap.mean));
            sync_noise_ref_samples_ = gap.samples;
            noteChirpSpanPowerSample(ctx);
            // Hand THIS frame's burst-time noise reference to
            // the waveform so its training-span decode computes the
            // physical channel SNR (per-frame — no stale latch).
            // The reference is the idle floor (the receiver's in-band noise, INV-NOISE-FLOOR-001)
            // unless this gap reads significantly above it (the noise has risen since the floor
            // learned it): above the floor by z of the gap's own sampling error
            // (in_band::meanPowerRelativeSd), z at the receiver's noise-law false-alarm probability
            // 1e-3 (the PING gap verdict's, ping_gap_spectral kFalseAlarmProbability; one-sided
            // z = 3.09). At z = 2, until 2026-12-11, 2.3 % of frames on constant noise took a gap that
            // chance had put >= 2 sigma high: their channel read low by its excess x (1 + 1/snr), an
            // ITU Poor CONNECT at a true -3.7 dB span -13.8 (SnrTruth, BUG-NOISE-RISE-FALSE-SWITCH). A gap
            // under the floor is chance or S:N-tracking noise, which BREATHES around bursts (a
            // bench measured the gap at 0.021-0.035 against a steady floor of 0.044): the floor
            // bounds it from below. The MAX of the two, until 2026-12-10, read the noise ~0.1 dB
            // high on constant noise (the max of two estimates carries the gap's ~0.37 dB scatter
            // upward; BUG-PHYSICAL-NOISE-REF-MAX-BIAS, SnrTruth).
            // Its sampling error rides the physical readings' standard deviations
            // (snr_scale::preferInFrame): the gap's, an upper bound when the floor is used (the floor
            // averages far longer, and stands only where the gap agrees with it).
            float used_ref = sync_noise_ref_rms_;
            float idle_floor = 0.0f;
            const double gap_sd = in_band::meanPowerRelativeSd(gap.samples);
            if (waveform_) {
                const IdleNoise floor = idleNoise();
                if (floor.valid) {
                    idle_floor = floor.noise_rms;
                    static const double kRiseZ = in_band::normalUpperQuantile(1.0e-3);
                    const bool risen = gap.mean > floor.in_band_power * (1.0 + kRiseZ * gap_sd);
                    used_ref = risen ? sync_noise_ref_rms_ : floor.noise_rms;
                }
                waveform_->setNoiseReferenceRMS(used_ref, gap_sd);
            }
            LOG_MODEM(INFO,
                      "[%s] burst-noise ref: rms=%.4f idle_floor=%.4f used=%.4f "
                      "gap=[%zu+%zu..%zu) of buf=%zu",
                      log_prefix_.c_str(), sync_noise_ref_rms_, idle_floor, used_ref, gs,
                      skip, gs + glen - skip, ctx.search_buffer.size());
        }
    }
}

// The CHIRP span is a channel power sample that survives fade
// nulls — the data-span physical correctly abstains in a trough
// (its anti-noise gate), which would leave the entry cap blind
// exactly where the affine boost is most dangerous (entry off a
// trough with an empty ring). Every dual-chirp anchor
// (PING, PONG, CONNECT, CONNECT_ACK) contributes one
// sample: in-band power of the up-chirp span vs THIS frame's
// gap noise ref, latched only ≥3 dB above it (a false lock on
// noise reads ~0 and is refused). Convention: chirp-referenced
// ≈ dial within ~1 dB (the reference power is chirp-dominated;
// the ring's consumers carry a 2 dB margin).
void StreamingDecoder::noteChirpSpanPowerSample(const SyncSearchAttempt& ctx) {
    if (ctx.sync_result.preamble_start_sample >= 0 &&
        sync_noise_ref_rms_ > 0.0f) {
        const size_t cs = std::min(
            static_cast<size_t>(ctx.sync_result.preamble_start_sample),
            ctx.search_buffer.size());
        const size_t clen = std::min(
            static_cast<size_t>(ctx.sync_result.interchirp_gap_start_sample >
                                    ctx.sync_result.preamble_start_sample
                                ? ctx.sync_result.interchirp_gap_start_sample -
                                      ctx.sync_result.preamble_start_sample
                                : 0),
            ctx.search_buffer.size() - cs);
        if (clen > 4800) {  // >=0.1 s of chirp
            const double p_c =
                in_band::spanPower(std::span<const float>(ctx.search_buffer.data() + cs, clen),
                                   clen / 10)
                    .mean;
            const double p_n =
                static_cast<double>(sync_noise_ref_rms_) *
                static_cast<double>(sync_noise_ref_rms_);
            if (p_n > 0.0 && p_c > 2.0 * p_n) {
                // A sender lifts its chirp to the burst's peak (INV-MCDPSK-CHIRP-PEAK-001):
                // up to +6 dB over the level this sample and every consumer of it (the
                // entry cap, the SNR sanity test, the idle SNR) are calibrated on. The
                // training symbols are not lifted, so the chirp's excess over the
                // training, beyond the unlifted design ratio (a chirp at 0.5 against N
                // carriers at 1/N: N/4, +3.0 dB for the 8-carrier wideband profile), IS
                // the sender's lift; it comes off here, so a lifting and an unlifted
                // sender read alike (on the GUI gate a lifted reading raises the Good-6 dB
                // entry pick to 8-codeword frames and slows 4 of 6 fading pairs).
                // Without a measurable training the largest lift is assumed
                // (conservative: the cap only gets stricter). Measured chirp/training
                // at the receiver: PING 2.97 dB pre-lift, 8.97 lifted (exact); a DBPSK
                // CONNECT 4.99 / 8.74 (its training is trimmed by the control clip) and a
                // 16-FSK CONNECT 5.88 / 5.88 read 2.0-2.9 dB under their pre-lift value:
                // the frame type is unknown here, and the error is left on the
                // conservative side.
                double lift = 4.0;  // 6.02 dB, the most a PING's chirp is lifted
                const auto* mcw =
                    dynamic_cast<const MCDPSKWaveform*>(waveform_.get());
                const size_t carriers =
                    mcw ? static_cast<size_t>(std::max(1, mcw->getConfig().num_carriers))
                        : 8;
                const size_t sps = mcw ? static_cast<size_t>(std::max(
                                             1, mcw->getConfig().samples_per_symbol))
                                       : 1024;
                const size_t training_len =
                    (mcw ? static_cast<size_t>(std::max(
                               1, mcw->getConfig().training_symbols))
                         : 8) *
                    sps;
                if (ctx.sync_result.start_sample >= 0) {
                    const size_t ts = static_cast<size_t>(ctx.sync_result.start_sample);
                    const size_t tskip = training_len / 10;
                    if (ts + training_len <= ctx.search_buffer.size() &&
                        training_len > 2 * tskip) {
                        const double p_t =
                            in_band::spanPower(std::span<const float>(
                                                   ctx.search_buffer.data() + ts, training_len),
                                               tskip)
                                .mean;
                        if (p_t > 1.5 * p_n) {
                            const double design = static_cast<double>(carriers) / 4.0;
                            const double measured = (p_c - p_n) / (p_t - p_n);
                            lift = std::clamp(measured / design, 1.0, 4.0);
                        }
                    }
                }
                const double p_sig = (p_c - p_n) / lift;
                notePhysicalSnrSample(PhysicalSnrSample{static_cast<float>(
                    10.0 * std::log10(p_sig / p_n))});  // a chirp: level Unknown
                // The peer's measured received power: the idle SNR's signal
                // reference (no assumed transmit level, INV-RX-LEVEL-001).
                if (p_sig > 0.0 && std::isfinite(p_sig)) {
                    idle_signal_ref_power_.store(p_sig, std::memory_order_relaxed);
                }
            }
        }
    }
}

// Commits an accepted sync (the ring buffer mutex held): the frame's ring position (unless it
// replays the last decoded one), its training position, the half-open CONNECT fallback and the
// provisional air gate, the sync CFO, and SYNC_FOUND.
void StreamingDecoder::commitSyncLocked(SyncSearchAttempt& ctx) {
    // training_start was classified against total_fed_ before any accept
    // side effect. READY is therefore a proof that this exact absolute
    // sample is live; no clamp or modular-distance guess is involved.
    sync_position_ = sync_controller_.ring_.absoluteToRingLocked(
        ctx.training_start.detected_abs);

    if (rejectReplayedSyncLocked()) {
        return;
    }

    // Provide absolute training position to waveform so initial CFO phase is aligned.
    const size_t abs_training_pos =
        sync_controller_.ring_.ringPosToAbsoluteLocked(sync_position_);
    if (waveform_) {
        waveform_->setAbsoluteTrainingPosition(abs_training_pos);
    }
    // Dual-listen chirp hint, listener side: a connected MC-DPSK chirp lock. Not one found while the
    // search walks audio a decode held (BUG-MCDPSK-REWIND-SHED): it is older than the load-shed's
    // horizon, which keeps every other lock - and the other decoder's own search - within it; the
    // other decoder would jump back to a group seconds stale (replay wb_dip0: a faded group rebuilt
    // 4.4 s late, BUG-HINT-FROM-REWIND).
    if (connected_ && mode_ == protocol::WaveformMode::MC_DPSK && chirp_lock_callback_) {
        const size_t total = sync_controller_.ring_.total_fed_;
        const size_t age = total > abs_training_pos ? total - abs_training_pos : 0;
        const size_t horizon = sync_controller_.search_backlog_cap_samples_;
        if (horizon == 0 || age <= horizon) {
            chirp_lock_callback_(age);
        }
    }

    armHalfOpenConnectFallbackLocked(ctx, abs_training_pos);
    const bool provisional_already_active =
        burst_air_end_provisional_.load(std::memory_order_relaxed);
    if (ctx.use_full_ofdm_anchor_search &&
        (last_sync_expected_full_anchor_ || !provisional_already_active)) {
        // The descriptor and the marked group head can both be lost while later
        // duplicate DATA frames still decode through the classic per-frame path.
        // Publish a conservative physical-air gate as soon as the expected full
        // anchor is accepted; exact group geometry will replace it if framing
        // succeeds. A later full-search LTS fallback must NOT move an already-live
        // gate to that duplicate — its deadline stays anchored to the original
        // physical turn. A genuine new chirp lock (`last_sync_expected...`) may
        // replace it. Thus one early decode cannot key an ACK mid-burst.
        // Only a dual chirp proves a STANDALONE frame at the anchor: a single OFDM
        // frame always goes out behind a full chirp (StreamingEncoder::encodeBurst),
        // while the frame-structure detector locks on any frame's LTS pair - after a
        // fade took a group's head, on a member in mid-burst. Treated as chirp proof,
        // that member's decode would clear this gate and its ACK key into the rest of
        // the burst (GUI ITU Good 5 dB seed 44: anchor on the third of four frames,
        // ACK 2.3 s before the sender's key-down; the fourth frame's sync was 47 ms
        // away). The burst's last frame still ends the turn by its CRC-protected
        // PHYSICAL_BURST_END (INV-ACK-TURN-001).
        armProvisionalBurstAirGate(
            static_cast<uint64_t>(abs_training_pos),
            /*proven_full_chirp=*/last_sync_expected_full_anchor_ && !ctx.used_structure_anchor);
    }

    float new_cfo = syncCfoForAcceptedSync(ctx);

    sync_cfo_ = new_cfo;
    sync_snr_ =
        chirpSyncQualityDb(ctx.sync_result.correlation);
    sync_correlation_ = ctx.sync_result.correlation;
    sync_gap_error_samples_ = ctx.sync_result.gap_error_samples;
    sync_chirp_cfo_hz_ = ctx.sync_result.cfo_hz;
    // INV-CFO-007 (BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND): a dual chirp's reading the tracker did
    // not take - the connected clamp replaced it, or a step waits for its second reading - is the
    // CFO hypothesis an MC-DPSK frame that fails at the held value is demodulated at once more. A
    // structure or warm-LTS sync reports the CFO it searched at, not a reading.
    const bool chirp_reading = !ctx.used_structure_anchor && !ctx.used_warm_timed_window &&
                               !std::isfinite(ctx.sync_result.measured_cfo_hz);
    sync_cfo_step_hypothesis_hz_ =
        (chirp_reading && std::isfinite(ctx.sync_result.cfo_hz) &&
         ctx.sync_result.cfo_hz != new_cfo)
            ? ctx.sync_result.cfo_hz
            : std::numeric_limits<float>::quiet_NaN();
    sync_start_time_ = std::chrono::steady_clock::now();
    sync_wait_fed_ = sync_controller_.ring_.total_fed_;
    sync_fed_at_sync_ = sync_wait_fed_;
    pending_total_cw_ = 0;
    sync_from_warm_timed_window_ = ctx.used_warm_timed_window;
    sync_from_full_anchor_fallback_ = ctx.used_full_anchor_fallback;
    sync_from_structure_anchor_ = ctx.used_structure_anchor;

    state_ = DecoderState::SYNC_FOUND;
    cfo_walk_frame_abs_ = std::numeric_limits<size_t>::max();  // a new frame: its own snapshot
    stampRxSignal();  // sync itself is RX evidence

    if (!cfo_tracker_.established() && ctx.sync_result.correlation < CORR_DETECT_THRESHOLD) {
        cfo_tracker_.storeProvisional(sync_cfo_);  // BUG-WEAK-CHIRP-ESTABLISHES-CFO
    } else {
        cfo_tracker_.store(sync_cfo_);
    }

    LOG_MODEM(INFO, "[%s] SYNC at pos=%zu, CFO=%.1f Hz, SNR=%.1f dB (%s)",
              log_prefix_.c_str(), sync_position_, sync_cfo_, sync_snr_,
              snrSourceToString(SNRSource::SYNC_QUALITY));

    // NOTE: Do NOT advance sync_controller_.ring_.correlation_pos_ past the frame here.
    // The search window already advanced it (SyncController::acquireSearchWindow), and the
    // post-decode skip in decodeCurrentFrame() advances past the decoded frame when we
    // return to SEARCHING.
    //
    // Jumping sync_controller_.ring_.correlation_pos_ past the entire frame here could place it
    // AHEAD of sync_controller_.ring_.write_pos_ in circular buffer space (especially after
    // buffer wraps), so feedAudio()'s overflow check would compute unsearched ≈ buffer_size:
    // spurious buffer overflows and data loss during async decode.
}

// Anti-replay: a sync at the position of the last decoded frame (circular distance) is skipped.
// True when it is.
bool StreamingDecoder::rejectReplayedSyncLocked() {
    if (last_decoded_sync_pos_ != SIZE_MAX) {
        size_t d1 = (sync_position_ >= last_decoded_sync_pos_)
            ? (sync_position_ - last_decoded_sync_pos_)
            : (sync_controller_.ring_.buffer_capacity_samples_ - last_decoded_sync_pos_ + sync_position_);
        size_t dist = std::min(d1, sync_controller_.ring_.buffer_capacity_samples_ - d1);
        if (dist < 200) {
            LOG_MODEM(INFO, "[%s] Anti-replay: duplicate sync at pos=%zu (prev=%zu), skipping",
                      log_prefix_.c_str(), sync_position_, last_decoded_sync_pos_);
            constexpr size_t SEARCH_BACKTRACK = 9600;
            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + SEARCH_BACKTRACK + CORRELATION_STEP);
            return true;
        }
    }
    return false;
}

// BUG-HALFOPEN-CONNECT: during the responder's half-open interval the
// expected first OFDM full anchor may instead be the initiator repeating
// its fixed-profile MC-DPSK CONNECT because CONNECT_ACK was lost.  Both
// PHYs intentionally share the dual chirps and therefore the exact
// training origin.  Retain only a REAL expected dual-chirp lock (never a
// weak LTS/data fallback); processBuffer will make one bounded raw-ring
// MC decode after every fixed CONNECT codeword has arrived.
void StreamingDecoder::armHalfOpenConnectFallbackLocked(const SyncSearchAttempt& ctx,
                                                        size_t abs_training_pos) {
    if (last_sync_expected_full_anchor_ && !ctx.used_structure_anchor &&
        handshake_confirmation_pending_.load(std::memory_order_acquire)) {
        MultiCarrierDPSKConfig fallback_config = mc_dpsk_config_;
        fallback_config.bits_per_symbol = 1;  // fixed handshake profile = DBPSK
        const size_t coded_bits =
            static_cast<size_t>(v2::kConnectFrameCodewords) *
            v2::LDPC_CODEWORD_BITS;
        const size_t bits_per_symbol = static_cast<size_t>(
            std::max(1, fallback_config.num_carriers));
        const size_t data_symbols =
            (coded_bits + bits_per_symbol - 1) / bits_per_symbol;
        const size_t required_samples =
            (static_cast<size_t>(std::max(0, fallback_config.training_symbols)) +
             1 + data_symbols) *
            static_cast<size_t>(
                std::max(1, fallback_config.samples_per_symbol));

        pending_handshake_mcdpsk_connect_.valid = true;
        pending_handshake_mcdpsk_connect_.generation = ctx.gen_at_start;
        pending_handshake_mcdpsk_connect_.training_abs = abs_training_pos;
        pending_handshake_mcdpsk_connect_.required_samples = required_samples;
        pending_handshake_mcdpsk_connect_.cfo_hz = ctx.sync_result.cfo_hz;
        pending_handshake_mcdpsk_connect_.correlation =
            ctx.sync_result.correlation;
        pending_handshake_mcdpsk_connect_.config = fallback_config;
        pending_handshake_mcdpsk_connect_.measurements =
            half_open_measurement_snapshot_;
        LOG_MODEM(INFO,
                  "[%s] Half-open CONNECT fallback armed at training_abs=%zu "
                  "for %zu raw samples (corr=%.3f CFO=%.2f)",
                  log_prefix_.c_str(), abs_training_pos, required_samples,
                  ctx.sync_result.correlation, ctx.sync_result.cfo_hz);
    }
}

// The accepted sync's CFO: the chirp reading (or the burst's own measurement on a cold decoder)
// through the CFO tracker's chirp seeding.
float StreamingDecoder::syncCfoForAcceptedSync(SyncSearchAttempt& ctx) {
    // CFO handling: On fading channels, chirp-based CFO measurement can be corrupted
    // by multipath (peaks shift differently for up vs down chirp).
    // When connected, trust the established CFO and limit drift.
    // The chirp-CFO drift clamp lives on the tracker — it reads its own tracked
    // value as `known` and logs the clamp. On fading a multipath-distorted chirp can read a false
    // CFO, so the per-frame drift is clamped to the established estimate.
    // BUG-ANCHOR-CFO-KILL: the CONNECTED full-anchor re-anchor is a
    // TIMING event — once the tracker is pilot-refined, its warm CFO (<0.1 Hz)
    // beats the fade-jittered chirp gap estimate (sigma 0.3-1.15 Hz), whose
    // sub-clamp phantoms kill ~25% of full-anchor groups at 16QAM (0/N, all
    // frames, confident-but-rotated LLRs) vs 0% on the warm-LTS path. Cold /
    // idle / PING / MC-DPSK / narrow keep full chirp trust (other arm + the
    // pilot_seeded fallback inside).
    // A detector that measured the burst's own CFO (structure acquisition: the LTS1->LTS2
    // rotation; light-LTS sync: the pair's rotation) reports it beside the known value it
    // searched at. With no measured CFO in the tracker (a cold decoder, a receiver that joined
    // without a handshake) that measurement is the Stage-1 estimate, as the chirp is under
    // INV-CFO-005: searching at the default 0 Hz and keeping it demodulated every frame
    // off-frequency, past the LTS stage's phantom bound (BUG-STRUCTURE-ACQ-DROPS-CFO).
    // A burst that then fails revokes it (INV-CFO-006).
    if (!cfo_tracker_.established() && std::isfinite(ctx.sync_result.measured_cfo_hz)) {
        LOG_MODEM(INFO,
                  "[%s] Acquisition CFO: no measured CFO yet - the burst's own %.2f Hz "
                  "(searched at %.2f)",
                  log_prefix_.c_str(), ctx.sync_result.measured_cfo_hz, ctx.sync_result.cfo_hz);
        ctx.sync_result.cfo_hz = ctx.sync_result.measured_cfo_hz;
    }
    // A dual-chirp reading votes in the session's CFO reference (BUG-SESSION-CFO-SINGLE-CHIRP).
    // Structure acquisition and warm LTS windows report the CFO they SEARCHED at (the tracked
    // value) beside their own measurement: neither is a new chirp reading.
    if (!ctx.used_structure_anchor && !ctx.used_warm_timed_window &&
        !std::isfinite(ctx.sync_result.measured_cfo_hz)) {
        cfo_tracker_.noteTrustedChirp(ctx.sync_result.cfo_hz, ctx.sync_result.correlation);
    }
    // A reading beyond the chirp's multipath phantom bound is a false peak or a real change of
    // the link's frequency, never a phantom (INV-CFO-007).
    const float phantom_bound_hz = chirpPhantomBoundHz();
    float new_cfo = ctx.use_full_ofdm_anchor_search
        ? cfo_tracker_.seedFromChirpConnectedAnchor(
              ctx.sync_result.cfo_hz, ctx.sync_result.correlation, log_prefix_.c_str(),
              phantom_bound_hz)
        : cfo_tracker_.seedFromChirp(ctx.sync_result.cfo_hz, ctx.sync_result.correlation,
                                     connected_, log_prefix_.c_str(), phantom_bound_hz);
    // DIAG (ULTRA_DIAG_FORCE_SYNC_CFO=<Hz>, unset = inert): force every sync CFO to a known
    // value — the simulator's true CFO — so a CFO-ESTIMATION error can be separated from a
    // channel limit (the genie arm that root-caused BUG-LTS-CFO-SEED-GATE). Never on a radio.
    if (const char* g = std::getenv("ULTRA_DIAG_FORCE_SYNC_CFO"); g && *g) {
        LOG_MODEM(INFO, "[%s] DIAG force-sync-cfo: measured %.2f Hz (chirp %.2f) -> %.2f Hz",
                  log_prefix_.c_str(), new_cfo, ctx.sync_result.cfo_hz, std::atof(g));
        new_cfo = static_cast<float>(std::atof(g));
    }
    return new_cfo;
}

// A search pass that found nothing: a warm window's miss. (The noise floor learns from all audio in
// the carrier sense, censored there: INV-NOISE-FLOOR-001.)
void StreamingDecoder::noteSyncSearchMiss(const SyncSearchAttempt& ctx) {
    if (ctx.used_warm_timed_window) {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_controller_.ring_.setSearchFloorLocked(ctx.warm_narrow_end_abs);
        noteFrameArrivalSyncMissLocked();
        LOG_MODEM(INFO,
                  "[%s] warm-sync: no LTS in %s expected window, misses=%d confidence=%.2f",
                  log_prefix_.c_str(),
                  ctx.used_warm_narrow_window ? "narrow" : "degraded",
                  sync_controller_.consecutiveSyncMisses(),
                  sync_controller_.frameArrivalConfidence());
    }
}

void StreamingDecoder::checkIfReadyToDecode() {
    if (!waveform_) {
        state_ = DecoderState::SEARCHING;
        return;
    }

    // How many samples do we have from sync position?
    size_t available;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);

        if (sync_controller_.ring_.write_pos_ >= sync_position_) {
            available = sync_controller_.ring_.write_pos_ - sync_position_;
        } else {
            available = sync_controller_.ring_.buffer_capacity_samples_ - sync_position_ + sync_controller_.ring_.write_pos_;
        }
    }

    // Check elapsed time after selecting the sample requirement: the wait follows the
    // frame's own length, which can exceed the base FRAME_TIMEOUT_MS wait.
    // Wall time since the feed last ADVANCED: late audio is not absent audio.
    auto now = std::chrono::steady_clock::now();
    if (const size_t fed = sync_controller_.ring_.total_fed_; fed != sync_wait_fed_) {
        sync_wait_fed_ = fed;
        sync_start_time_ = now;
    }
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - sync_start_time_).count();

    // Calculate how much we need — must match decodeCurrentFrame() buffer sizing.
    bool is_ofdm_here = protocol::isOFDMMode(mode_);
    const bool control_only_receive =
        is_ofdm_here && connected_ &&
        control_only_receive_.load(std::memory_order_acquire);
    // The lifecycle may enter DISCONNECTING after a connected DATA peek has
    // armed a fixed-CW continuation but before the rest of that DATA geometry
    // arrives.  Waiting for the obsolete length here prevents decodeCurrentFrame
    // from reaching its control-only cleanup and can strand the real hardened
    // DISCONNECT ACK behind that wait.  Retire decoder-owned DATA continuation at
    // this readiness boundary; decodeCurrentFrame repeats the guard to cover a
    // phase change between these two processBuffer iterations.
    if (control_only_receive && pending_total_cw_ > 0) {
        LOG_MODEM(INFO,
                  "[%s] Control-only RX readiness: discarding pending %d-CW DATA escalation",
                  log_prefix_.c_str(), pending_total_cw_);
        pending_total_cw_ = 0;
    }
    // Mirrors decodeCurrentFrame: burst_latched = group-start marker detected; the
    // ConnectedOFDMBurst full-frame sizing is keyed on the marker + the burst regime.
    bool burst_latched =
        !control_only_receive && waveform_ && waveform_->groupStartMarkerLatched();
    const bool burst_regime_active = burst_transport_rx_;
    const size_t pending_samples = pending_total_cw_ > 0
        ? static_cast<size_t>(waveform_->getMinSamplesForCWCount(pending_total_cw_))
        : 0;
    const size_t ofdm_control_samples = (is_ofdm_here && connected_)
        ? getOFDMControlFrameSamplesForCurrentMode()
        : 0;
    // Mirrors decodeCurrentFrame's slice sizing: both must resolve the same
    // requirement or the group-start frame is truncated.
    const size_t full_frame_samples = (is_ofdm_here && connected_)
        ? static_cast<size_t>(waveform_->getMinSamplesForCWCount(dataFrameCodewords()))
        : 0;
    const size_t control_frame_samples = mcDpskControlPeekSamples();
    auto requirement = decode_policy::selectDecodeSampleRequirement(
        pending_total_cw_,
        is_ofdm_here,
        connected_,
        burst_regime_active,
        burst_latched,
        pending_samples,
        ofdm_control_samples,
        full_frame_samples,
        control_frame_samples);
    // A 16-FSK lookahead outranks a pending codeword count: a frame that failed at the DPSK rungs
    // may first have been taken for a fixed CONNECT (pending_total_cw_ = 2), and that 2-CW span
    // would cut the 16-FSK frame the lookahead waits for short again, on every resend
    // (BUG-MFSK-LOOKAHEAD-CUT-BY-CONNECT-WAIT, TNC marathon ITU Good 10 dB: 9 resends lost).
    if (mc_mfsk_lookahead_pending_ && !is_ofdm_here && control_frame_samples > requirement.samples) {
        requirement.samples = control_frame_samples;
    }
    // A rung trial's full-frame slice holds both rungs' frames (INV-DESC-RUNG-PRIOR-001).
    if (decode_policy::isFullFrameRequirement(requirement.mode)) {
        requirement.samples = std::max(requirement.samples, rungTrialSpanSamples());
    }
    // Monitor only (setMonitorRungLadder): decodeCurrentFrame's lone-frame slice length.
    if (requirement.mode == decode_policy::DecodeSampleMode::PendingCodewords) {
        requirement.samples = std::max(requirement.samples, monitorLadderSpanSamples());
    }
    // Structure acquisition: a structure lock lands about one template span into a frame (its
    // window is the template span + backtrack + probe; wideband ~0.45 s), long before a 2.5 s
    // chirp-window lock would. When it
    // is NOT a group head (no marker) while a descriptor-declared group is in flight, it is a
    // member found after a missed head; the HEADNULL late-join needs that member's WHOLE frame
    // in the ring, so wait for it here instead of failing the join and dropping every member
    // (measured Moderate@20: one missed head -> 4 HEADNULL drops). Readiness only: the decode
    // slice and the group geometry are unchanged.
    // Only inside the declared group's air span: a lock past it is the next turn (its
    // descriptor), which waited a whole data frame here (BUG-STRUCTURE-LOCK-STALE-GROUP-WAIT).
    if (sync_from_structure_anchor_ && !burst_latched &&
        sync_controller_.have_burst_descriptor_ && full_frame_samples > requirement.samples) {
        uint64_t lock_abs = 0;
        {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            lock_abs = sync_controller_.ring_.ringPosToAbsoluteLocked(sync_position_);
        }
        if (decode_policy::structureLockInDeclaredGroup(
                lock_abs, sync_controller_.declared_group_start_abs_,
                sync_controller_.declared_group_frames_, full_frame_samples)) {
            requirement.samples = full_frame_samples;
        } else if (structure_wait_logged_sync_pos_ != sync_position_ + 1) {
            structure_wait_logged_sync_pos_ = sync_position_ + 1;
            LOG_MODEM(INFO,
                      "[%s] Structure lock past the declared group (%d frames from abs %llu, lock "
                      "abs %llu): no member wait",
                      log_prefix_.c_str(), sync_controller_.declared_group_frames_,
                      static_cast<unsigned long long>(sync_controller_.declared_group_start_abs_),
                      static_cast<unsigned long long>(lock_abs));
        }
    }
    static constexpr int kAudioSampleRateHz = 48000;
    const int required_audio_ms = static_cast<int>(
        (requirement.samples * 1000 + kAudioSampleRateHz - 1) / kAudioSampleRateHz);
    const int frame_timeout_ms = std::max(FRAME_TIMEOUT_MS, required_audio_ms + 2000);
    // The same bound in audio time: the timeout's worth of audio has ARRIVED since the sync and
    // the frame still is not there (it can only be a requirement the ring never holds).
    const size_t fed_since_sync = sync_controller_.ring_.total_fed_ - sync_fed_at_sync_;
    const long long audio_elapsed_ms =
        static_cast<long long>(fed_since_sync) * 1000 / kAudioSampleRateHz;
    if (decode_policy::frameWaitTimedOut(available, requirement.samples,
                                         std::max<long long>(elapsed, audio_elapsed_ms),
                                         frame_timeout_ms)) {
        LOG_MODEM(WARN, "[%s] Frame timeout after %lld ms (need=%zu samples, timeout=%d ms)",
                  log_prefix_.c_str(), (long long)elapsed, requirement.samples, frame_timeout_ms);
        pending_total_cw_ = 0;
        state_ = DecoderState::SEARCHING;
        return;
    }

    if (available >= requirement.samples) {
        state_ = DecoderState::DECODING;
    }
}

// Observability counters for robust decode paths (check via debugger or periodic log)

} // namespace gui
} // namespace ultra
