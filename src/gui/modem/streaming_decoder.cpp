// StreamingDecoder - Continuous correlation receiver
//
// Architecture:
// - feedAudio(): Audio thread writes to ring buffer (fast, no processing)
// - processBuffer(): Decode thread runs state machine
//
// State machine:
//   SEARCHING → SYNC_FOUND → DECODING → SEARCHING
//
// Continuous correlation:
// - Search with small steps (100ms) to catch chirps quickly
// - Use RMS check to skip empty sections faster
// - FFT-based correlation for speed when signal present

#include "streaming_decoder.hpp"
#include <thread>
#include "streaming_buffer_policy.hpp"
#include "streaming_decode_policy.hpp"
#include "sync/signal_policy.hpp"
#include "waveform/ofdm_chirp_waveform.hpp"
#include "waveform/mc_dpsk_waveform.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "fec/codec_factory.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;
namespace buffer_policy = streaming_buffer_policy;
namespace decode_policy = streaming_decode_policy;

namespace {

size_t mcDpskBitsPerSymbol(const MultiCarrierDPSKConfig& config) {
    return static_cast<size_t>(config.bitsPerSymbolTime());
}

// Return a conservative 1-CW control-frame sample requirement for connected OFDM.
// Coherent data profiles use coherent QPSK R1/4 control; differential data
// profiles keep DQPSK R1/4 control. Either control profile can require more
// symbols than the current data profile.
size_t getOFDMControlFrameSamples(IWaveform* waveform,
                                  Modulation data_mod,
                                  CodeRate data_rate) {
    if (!waveform) {
        return 0;
    }

    size_t default_samples = static_cast<size_t>(waveform->getMinSamplesForControlFrame());

    // Avoid waveform reconfigure here (it recreates internal DSP state and can
    // clear constellation history). Estimate robust control size analytically.
    // OFDM control is always coherent QPSK R1/4; when the data profile already
    // matches that, estimateRobustOFDMControlSamples returns the default.
    const int carriers = waveform->getCarrierCount();
    const int samples_per_symbol = waveform->getSamplesPerSymbol();
    if (carriers <= 0 || samples_per_symbol <= 0) {
        return default_samples;
    }

    return decode_policy::estimateRobustOFDMControlSamples(
        default_samples, data_mod, data_rate, carriers, samples_per_symbol);
}

}  // namespace

namespace {

// The production chirp's multipath CFO phantom bound (signal_policy::chirpMultipathPhantomBoundHz:
// 300 -> 2700 Hz in 500 ms, 4.8 Hz).
float toneAckChirpPhantomBoundHz() {
    const sync::ChirpConfig chirp{};
    return sync::signal_policy::chirpMultipathPhantomBoundHz(chirp.f_start, chirp.f_end,
                                                             chirp.duration_ms);
}

using ultra::waveform::tone_burst_ack::kToneAckCfoAcquisitionHalfWidthHz;

}  // namespace

StreamingDecoder::StreamingDecoder(size_t buffer_capacity_samples)
    : sync_controller_(buffer_capacity_samples),  // owns sync_controller_.ring_; its ctor validates + sizes the buffer
      own_noise_floor_(std::make_unique<audio::SpectralCarrierSense>()) {
    waveform_ = WaveformFactory::createMCDPSK(mc_dpsk_config_);
    frame_decoder_.codec_ = withControlUnwhitening(
        fec::CodecFactory::create(fec::CodecType::LDPC, CodeRate::R1_4));

    LOG_MODEM(INFO, "StreamingDecoder: Initialized (buffer=%zu samples)", sync_controller_.ring_.buffer_capacity_samples_);

    // Event-driven tone-burst ACK monitor (§15). Detection runs ONLY when the
    // protocol layer arms the monitor (via armToneBurstMonitor() — invoked from
    // Connection right after queueing a data burst). Outside the armed window
    // the monitor is idle: zero audio-thread CPU, no waterfall jitter.
    //
    // Tuning:
    //   - armed_only=true: production mode (unit tests with always-on
    //     polling use the default config).
    //   - detect_interval_samples_armed = 4800 (~100 ms @ 48 kHz). At a
    //     100 ms cadence, average detection latency = burst airtime (850
    //     ms baseline) + cadence wait (~50 ms avg) + processing (~30 ms).
    //   - detect_interval_samples = 0 (background polling disabled).
    //     If the protocol forgets to arm, the monitor stays idle and the
    //     ack_timeout retransmit path handles recovery.
    //   - Coarse sweep step 32 (vs test default 8): 4× less work per
    //     detection pass with negligible accuracy loss.
    //   - Buffer capacity derived from the slowest scanned rung (below).
    {
        ultra::waveform::tone_burst_ack::ToneBurstAckMonitor::Config tba_cfg;
        tba_cfg.armed_only = true;
        tba_cfg.detect_interval_samples = 0;          // polling off
        tba_cfg.detect_interval_samples_armed = 4800; // 100 ms when armed
        // Scan the §15.5 staircase durations the sender may emit — the ACK
        // symbol duration is SNR-adaptive (12 ms at high SNR ... 200 ms at the
        // weakest). The detector tries each in order and stops at the first
        // CRC-passing decode, so the common short-symbol case resolves quickly.
        // The scan set IS the staircase rung set (single source of truth: a rung the sender
        // can emit but this monitor does not scan is a guaranteed miss).
        tba_cfg.symbol_durations_ms.assign(
            ultra::waveform::tone_burst_ack::kStaircaseSymbolMs.begin(),
            ultra::waveform::tone_burst_ack::kStaircaseSymbolMs.end());
        tba_cfg.sweep_step_samples = 32;
        // TAIL-WINDOW sweep: production monitors run on constrained hosts (Pi5
        // ARM) at a 100 ms armed cadence — per-pass cost must not scale with the
        // buffer. See the Config comment; the always-on polling tests keep the
        // whole-buffer default.
        tba_cfg.tail_window_sweep = true;
        // GAPLESS armed sweep (BUG-POSTTX-ACK-MISS): closes the tail-window
        // coverage hole where one large feedAudio append (post-TX capture-resume
        // backlog) exceeds a bin's tail window and a tone inside it is never
        // scanned (the first-ACK-after-own-keydown misses, ~19 s RTO each). See
        // the monitor Config comment for the induction.
        tba_cfg.gapless_armed_sweep = true;
        // Buffer DERIVED from the scan set: it must hold one full burst at the
        // SLOWEST scanned rung + the armed detection cadence (4800) + sweep
        // margin, or runDetectionPass silently skips that rung forever
        // (`buffer_.size() < needed -> continue`) and the staircase's "a
        // conservative choice is always decodable" contract breaks (e.g. the
        // 200 ms rung needs 34×200×48=326,400 samples).
        {
            uint32_t max_ms = 0;
            for (uint32_t ms : tba_cfg.symbol_durations_ms) max_ms = std::max(max_ms, ms);
            const size_t slowest_burst =
                static_cast<size_t>(ultra::waveform::tone_burst_ack::kTotalSymbols) *
                ((48000u * max_ms) / 1000u);
            tba_cfg.buffer_capacity_samples = slowest_burst + 4800 + 4800;  // 336,000
        }
        tone_burst_monitor_ =
            ultra::waveform::tone_burst_ack::ToneBurstAckMonitor(tba_cfg);
        // Default log-only callback; the front end replaces it (setToneBurstAckCallback).
        tone_burst_monitor_.setCallback(
            [this](const ultra::waveform::tone_burst_ack::ToneBurstAckDetection& d) {
                LOG_MODEM(INFO,
                          "[%s] ToneBurstAck monitor: detected group_seq=%u type=%s "
                          "frame_mask=0x%04X rate_hint=%u drive_advisory=%u peak=%.1f "
                          "normalized_peak=%.3f min_conf=%.3f symbol_ms=%u "
                          "hamming_corrected=%d stream_offset=%llu",
                          log_prefix_.c_str(),
                          static_cast<unsigned>(d.payload.group_seq),
                          d.payload.type ==
                                  ultra::waveform::tone_burst_ack::AckType::Nack
                              ? "NACK"
                              : "ACK",
                          static_cast<unsigned>(d.payload.frame_mask),
                          static_cast<unsigned>(d.payload.rate_hint),
                          static_cast<unsigned>(d.payload.drive_advisory),
                          d.correlation_peak,
                          d.correlation_peak /
                              ultra::waveform::tone_burst_ack::ToneBurstAckMonitor::
                                  idealCostasPeak(d.symbol_ms_used, tone_burst_monitor_.diversity()),
                          d.min_symbol_confidence,
                          static_cast<unsigned>(d.symbol_ms_used),
                          d.hamming_corrected_blocks,
                          static_cast<unsigned long long>(d.detected_stream_offset));
            });
    }
}

void StreamingDecoder::setToneBurstAckCallback(ToneBurstAckCallback cb) {
    // BUG-POSTTX-ACK-MISS diagnostics: chain a monitor-level INFO log
    // in FRONT of the production callback (which replaces the construction-time
    // log-only default). Without this, production logs show only the SR-ARQ
    // consumption line — a detection dropped upstream (dedup/epoch/guards) is
    // indistinguishable from a never-detected tone. One line per detection.
    ultra::waveform::tone_burst_ack::ToneBurstAckCallback wrapped =
        [this, cb = std::move(cb)](
            const ultra::waveform::tone_burst_ack::ToneBurstAckDetection& d) {
            LOG_MODEM(INFO,
                      "[%s] ToneBurstAck monitor: detected group_seq=%u type=%s "
                      "mask=0x%04X epoch=%u peak=%.1f normalized_peak=%.3f "
                      "min_conf=%.3f hamming_corrected=%d symbol_ms=%u "
                      "stream_offset=%llu cfo=%.2f cfo_prior=%.2f",
                      log_prefix_.c_str(),
                      static_cast<unsigned>(d.payload.group_seq),
                      d.payload.type ==
                              ultra::waveform::tone_burst_ack::AckType::Nack
                          ? "NACK"
                          : "ACK",
                      static_cast<unsigned>(d.payload.frame_mask),
                      static_cast<unsigned>(d.payload.move_epoch),
                      d.correlation_peak,
                      d.correlation_peak /
                          ultra::waveform::tone_burst_ack::ToneBurstAckMonitor::
                              idealCostasPeak(d.symbol_ms_used, tone_burst_monitor_.diversity()),
                      d.min_symbol_confidence,
                      d.hamming_corrected_blocks,
                      static_cast<unsigned>(d.symbol_ms_used),
                      static_cast<unsigned long long>(d.detected_stream_offset),
                      d.frequency_offset_hz, d.frequency_prior_hz);
            // INV-CFO-007 (sender side): a CRC-proven ACK beyond the tracked value's phantom
            // bound is the reverse link's offset now, to within half a hypothesis step.
            if (cfo_tracker_.established() &&
                std::abs(d.frequency_offset_hz - cfo_tracker_.tracked()) >
                    toneAckChirpPhantomBoundHz()) {
                const float step_hz =
                    ultra::waveform::tone_burst_ack::ToneBurstDetector::frequencyHypothesisStepHz(
                        d.symbol_ms_used);
                const bool moved = !std::isfinite(tone_ack_offset_hz_) ||
                                   std::abs(d.frequency_offset_hz - tone_ack_offset_hz_) >
                                       tone_ack_offset_halfwidth_hz_;
                tone_ack_offset_hz_ = d.frequency_offset_hz;
                tone_ack_offset_halfwidth_hz_ = step_hz;
                if (moved) LOG_MODEM(INFO,
                          "[%s] Tone ACK at %.1f Hz, beyond the %.1f Hz phantom bound of the "
                          "tracked %.1f Hz: the next ACKs are searched there (+-%.1f Hz) until "
                          "the tracker catches up",
                          log_prefix_.c_str(), d.frequency_offset_hz,
                          toneAckChirpPhantomBoundHz(), cfo_tracker_.tracked(),
                          tone_ack_offset_halfwidth_hz_);
            }
            if (cb) cb(d);
        };
    std::lock_guard<std::mutex> lock(tone_arm_mutex_);
    tone_cb_next_ = std::move(wrapped);
    tone_cb_pending_ = true;
}

StreamingDecoder::~StreamingDecoder() {
    stop();
}

void StreamingDecoder::clearActiveBurstDescriptorGeometry() {
    sync_controller_.have_burst_descriptor_ = false;
    descriptor_group_size_locked_ = false;
}

void StreamingDecoder::deferActiveBurstDescriptorGeometryResetLocked() {
    // Do not touch the frame decoder here: lifecycle and audio-ingest callers can
    // race a decode-thread call even though they hold ring_.buffer_mutex_.
    // Clearing the latch makes public/logical geometry immediately honest; the
    // decode thread completes the reset before its next decode work starts.
    sync_controller_.have_burst_descriptor_ = false;
    descriptor_group_size_locked_ = false;
    pending_active_burst_geometry_reset_.store(true, std::memory_order_release);
}

bool StreamingDecoder::abandonBurstGroupForMonitor(const char* why) {
    // Monitor only (BUG-MONITOR-FOREIGN-DESCRIPTOR). The same reset feedAudio's overflow path
    // applies to a group whose audio it dropped: the group context is stale, the receiver goes back
    // to searching from the current audio.
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    if (!sync_controller_.have_burst_descriptor_ && burst_soft_buffer_.empty() &&
        burst_predecoded_.empty() && pending_total_cw_ == 0) {
        return false;
    }
    LOG_MODEM(INFO, "[%s] Monitor: burst group dropped (%s; %zu members held, descriptor %s)",
              log_prefix_.c_str(), why, burst_soft_buffer_.size(),
              sync_controller_.have_burst_descriptor_ ? "held" : "none");
    state_ = DecoderState::SEARCHING;
    pending_total_cw_ = 0;
    deferActiveBurstDescriptorGeometryResetLocked();
    burst_soft_buffer_.clear();
    burst_predecoded_.clear();
    descriptor_group_size_locked_ = false;
    burst_metric_templates_.clear();
    headnull_resync_drop_count_ = 0;
    return true;
}

void StreamingDecoder::applyPendingActiveBurstDescriptorGeometryReset() {
    if (!pending_active_burst_geometry_reset_.exchange(
            false, std::memory_order_acq_rel)) {
        return;
    }
    clearActiveBurstDescriptorGeometry();
}

// Any thread (ModemEngine::setDataMode runs on whichever thread changes the session): the size is
// posted under M and applied by the decode thread at its boundary, where the descriptor lock below is
// its own state (BUG-BURST-GROUP-SIZE-CROSS-THREAD).
void StreamingDecoder::setBurstGroupSize(int size) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    req_burst_group_size_ = ofdm_link_adaptation::sanitizeBurstGroupSize(size);
    pending_burst_group_size_ = true;
    if (ownerContextLocked()) applyPendingBurstGroupSizeLocked();
}

// On the owner, under M.
void StreamingDecoder::applyPendingBurstGroupSizeLocked() {
    if (!pending_burst_group_size_) return;
    pending_burst_group_size_ = false;
    // While a group is mid-collection the size in force came from THAT group's
    // own BURST_HEADER descriptor — the receiver self-describes from the wire and
    // must NOT be overwritten by a config/policy write racing in between
    // descriptor consume and group end (a smaller declared size overwritten by a
    // larger default makes the demod read post-burst noise as a phantom frame
    // whose noise-vs-noise "SNR" poisons the ACK staircase; a mismatched size
    // also scrambles deinterleaving). Drop the config value while locked; the
    // next group's descriptor overrides it anyway.
    const int sanitized = req_burst_group_size_;
    if (descriptor_group_size_locked_) {
        // Dropped, not stashed: every multi-frame group's own descriptor re-declares
        // the size (the config value is only the descriptor-missed fallback), so a
        // deferred config write would be overridden before it could ever matter.
        // The lock spans BURST_HEADER consume -> group finalize/abort — a
        // buffer-emptiness key would miss the descriptor-switch adopt, which fires
        // ~2 ms after the header, before any frame collects.
        LOG_MODEM(INFO,
                  "StreamingDecoder: burst group size cfg %d IGNORED — descriptor-"
                  "declared group (%d) in flight (%zu frames held); the wire "
                  "descriptor is authoritative for the in-flight group",
                  sanitized, burst_group_size_, burst_soft_buffer_.size());
        return;
    }
    burst_group_size_ = sanitized;
}

// Descriptor-consume path (streaming_ofdm_decode.cpp BURST_HEADER): the wire value
// ALWAYS wins immediately — including over a stale partial collection (a retransmit
// group's header must re-describe the new group unconditionally) — and LOCKS the
// size until the group finalizes/aborts (every burst_soft_buffer_ clear site).
void StreamingDecoder::setBurstGroupSizeFromDescriptor(int size) {
    burst_group_size_ = ofdm_link_adaptation::sanitizeBurstGroupSize(size);
    descriptor_group_size_locked_ = true;
}

StreamingDecoder::IdleNoise StreamingDecoder::idleNoise() const {
    IdleNoise out;
    const audio::SpectralCarrierSense* floor =
        noise_floor_source_ ? noise_floor_source_ : own_noise_floor_.get();
    if (!floor) return out;
    const auto shape = floor->noiseFloorShape();
    if (!shape || !(shape->in_band_power > 0.0) || !std::isfinite(shape->in_band_power)) return out;
    out.valid = true;
    out.in_band_power = shape->in_band_power;
    out.noise_rms = static_cast<float>(std::sqrt(shape->in_band_power));
    const double signal = idle_signal_ref_power_.load(std::memory_order_relaxed);
    if (signal > 0.0) {
        out.snr_valid = true;
        out.snr_db = static_cast<float>(10.0 * std::log10(signal / shape->in_band_power));
    }
    return out;
}

// The warm-sync transition logic lives in SyncController. These StreamingDecoder methods
// are thin forwarders (the *Locked convention: caller holds
// sync_controller_.ring_.buffer_mutex_). The connected_/OFDM eligibility guard stays
// here (it reads decoder state the controller does not own).
void StreamingDecoder::resetFrameArrivalTrackingLocked() {
    sync_controller_.resetFrameArrivalTracking();
}

void StreamingDecoder::noteFrameArrivalSuccess(size_t frame_start_abs,
                                               size_t frame_end_abs) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    noteFrameArrivalSuccessLocked(frame_start_abs, frame_end_abs);
}

void StreamingDecoder::noteFrameArrivalSuccessLocked(size_t frame_start_abs,
                                                     size_t frame_end_abs) {
    if (!connected_ || !protocol::isOFDMMode(mode_)) {
        return;
    }
    sync_controller_.noteFrameArrivalSuccess(frame_start_abs, frame_end_abs);
}

void StreamingDecoder::noteFrameArrivalSyncMissLocked() {
    sync_controller_.noteFrameArrivalSyncMiss();
}

size_t StreamingDecoder::getOFDMControlFrameSamplesForCurrentMode() const {
    return getOFDMControlFrameSamples(waveform_.get(), current_modulation_, code_rate_);
}

// ============================================================================
// AUDIO THREAD - Just buffer samples, nothing else
// ============================================================================

void StreamingDecoder::postToneMonitorArm(uint32_t window_ms, bool rearm) {
    const uint64_t window_samples =
        static_cast<uint64_t>(ultra::waveform::tone_burst_ack::kSampleRate) * window_ms / 1000u;
    const uint64_t deadline = tone_monitor_fed_.load(std::memory_order_acquire) + window_samples;
    std::lock_guard<std::mutex> lock(tone_arm_mutex_);
    if (rearm) {
        tone_rearm_pending_ = true;
        tone_arm_deadline_ = deadline;
    } else if (!tone_arm_pending_ || deadline > tone_arm_deadline_) {
        tone_arm_deadline_ = deadline;
    }
    tone_arm_pending_ = true;
    tone_monitor_armed_.store(true, std::memory_order_release);
}

// Feeding thread, before the monitor's append: the hooks installed since the last feed, then an
// arm (its window counts from the call, not from here). Nothing is called under the mutex.
void StreamingDecoder::applyPendingToneMonitorArm() {
    bool pending = false, rearm = false;
    uint64_t deadline = 0;
    bool cb_set = false, pred_set = false, span_set = false;
    ultra::waveform::tone_burst_ack::ToneBurstAckCallback cb;
    ultra::waveform::tone_burst_ack::ToneBurstAckAcceptancePredicate pred;
    std::function<size_t()> span;
    {
        std::lock_guard<std::mutex> lock(tone_arm_mutex_);
        pending = tone_arm_pending_;
        rearm = tone_rearm_pending_;
        deadline = tone_arm_deadline_;
        tone_arm_pending_ = false;
        tone_rearm_pending_ = false;
        if ((cb_set = tone_cb_pending_)) cb = std::move(tone_cb_next_);
        if ((pred_set = tone_pred_pending_)) pred = std::move(tone_pred_next_);
        if ((span_set = tone_span_pending_)) span = std::move(tone_span_next_);
        tone_cb_pending_ = tone_pred_pending_ = tone_span_pending_ = false;
    }
    if (cb_set) tone_burst_monitor_.setCallback(std::move(cb));
    if (pred_set) tone_burst_monitor_.setAcceptancePredicate(std::move(pred));
    if (span_set) tone_burst_monitor_.setInFlightSpanProvider(std::move(span));
    if (!pending) return;
    const uint64_t fed = tone_monitor_fed_.load(std::memory_order_acquire);
    const size_t window = static_cast<size_t>(deadline > fed ? deadline - fed : 0);
    if (rearm) {
        tone_burst_monitor_.rearm(window);
    } else {
        tone_burst_monitor_.arm(window);
    }
}

void StreamingDecoder::publishToneMonitorState() {
    tone_monitor_detections_.store(tone_burst_monitor_.detectionsEmitted(), std::memory_order_release);
    std::lock_guard<std::mutex> lock(tone_arm_mutex_);
    tone_monitor_armed_.store(tone_burst_monitor_.isArmed() || tone_arm_pending_,
                              std::memory_order_release);
}

void StreamingDecoder::feedAudio(const float* samples, size_t count) {
    if (!samples || count == 0) return;
    if (!station_clock_) own_clock_.advance(count);
    if (!noise_floor_source_ && own_noise_floor_) {
        own_noise_floor_->observe(samples, count,
                                  station_clock_ ? station_clock_->samples() : own_clock_.samples());
    }

    // Feed the tone-burst ACK monitor (it buffers always, detects only while armed). Runs
    // BEFORE the OFDM sync_controller_.ring_.buffer_mutex_ lock so the monitor never blocks OFDM decode
    // (and the monitor has its own internal storage; no mutex needed since
    // feedAudio is called from a single audio thread). The monitor's
    // callback fires synchronously here on the audio thread — keep it cheap.
    // Carrier-offset prior for the tone-ACK detector: the ACK arrives on the
    // reverse link, whose dial offset the tracker holds from the peer's last chirp/frame. A
    // pilot-CERTIFIED value is searched alone; an uncertified dual-chirp value carries at most
    // the multipath phantom (dominant-path switch between the chirps: tau / (2 kappa), bounded
    // by the 2 ms ITU-R F.1487 Poor design delay = tau_max x chirp rate / 2 = 4.8 Hz); with no
    // estimate the detector searches the +-100 Hz acquisition range the chirp sync guarantees.
    {
        float prior_hz = 0.0f;
        float halfwidth_hz = kToneAckCfoAcquisitionHalfWidthHz;
        if (cfo_tracker_.established()) {
            prior_hz = cfo_tracker_.tracked();
            halfwidth_hz = cfo_tracker_.pilotSeeded() ? 0.0f : toneAckChirpPhantomBoundHz();
        } else if (const float pong_hz =
                       tone_ack_handshake_prior_hz_.load(std::memory_order_acquire);
                   std::isfinite(pong_hz)) {
            // The call's reverse-link reading (setToneAckHandshakePrior, INV-HANDSHAKE-TONE-ACK-001),
            // searched while the tracker holds no value of its own.
            prior_hz = pong_hz;
            halfwidth_hz = tone_ack_handshake_halfwidth_hz_.load(std::memory_order_relaxed);
        }
        // INV-CFO-007 (sender side): an ACK proved the reverse link moved beyond the tracked
        // value's bound; search around it until the tracker catches up (a chirp from the peer).
        if (tone_ack_offset_reset_requested_.exchange(false, std::memory_order_acq_rel)) {
            tone_ack_offset_hz_ = std::numeric_limits<float>::quiet_NaN();
        }
        if (std::isfinite(tone_ack_offset_hz_)) {
            const bool caught_up =
                cfo_tracker_.established() &&
                std::abs(cfo_tracker_.tracked() - tone_ack_offset_hz_) <=
                    tone_ack_offset_halfwidth_hz_ + toneAckChirpPhantomBoundHz();
            if (caught_up) {
                tone_ack_offset_hz_ = std::numeric_limits<float>::quiet_NaN();
            } else {
                prior_hz = tone_ack_offset_hz_;
                halfwidth_hz = tone_ack_offset_halfwidth_hz_;
            }
        }
        // A window armed for an ACK expired undetected: the offset the search was centred on may
        // be stale (the link's frequency moved), so the next window spans the whole acquisition
        // range (and the prior, if it lies outside it). One window at the wider search costs a
        // little sensitivity (more hypotheses, higher noise maxima: tone_ack_false_alarm.hpp).
        if (tone_burst_monitor_.consecutiveExpiredWindows() > 0 &&
            halfwidth_hz < kToneAckCfoAcquisitionHalfWidthHz) {
            halfwidth_hz = std::max(kToneAckCfoAcquisitionHalfWidthHz,
                                    std::abs(prior_hz) + halfwidth_hz);
            prior_hz = 0.0f;
        }
        tone_burst_monitor_.setFrequencyPrior(prior_hz, halfwidth_hz);
        // The band plan of the ACKs to expect, set by the owner from the negotiated waveform
        // (setToneAckBand); applied here, on the thread that feeds the monitor.
        tone_burst_monitor_.setBand(tone_ack_band_.load(std::memory_order_relaxed));
        tone_burst_monitor_.setCrcDomain(tone_ack_crc_domain_.load(std::memory_order_relaxed));
        applyPendingToneMonitorArm();
    }
    tone_burst_monitor_.feedAudio(samples, count);
    tone_monitor_fed_.fetch_add(count, std::memory_order_acq_rel);
    publishToneMonitorState();

    // Audio-activity instrumentation: detect "transmission arrived" events
    // independent of the chirp-search path. We measure RMS over each incoming
    // chunk and log low->high and high->low transitions. Each transmission
    // (chirp + data) should produce one low->high then one high->low. Compare
    // these to successful sync events to know if frames are arriving at the
    // soundcard but the chirp-search isn't catching them.
    float sum_sq = 0.0f;
    for (size_t i = 0; i < count; ++i) sum_sq += samples[i] * samples[i];
    const float chunk_rms = std::sqrt(sum_sq / static_cast<float>(count));
    {
        constexpr float ACTIVITY_GATE_HIGH = 0.030f;  // signal threshold
        constexpr float ACTIVITY_GATE_LOW  = 0.010f;  // silence threshold
        bool was_active = audio_activity_.load(std::memory_order_relaxed);
        if (!was_active && chunk_rms >= ACTIVITY_GATE_HIGH) {
            audio_activity_.store(true, std::memory_order_relaxed);
            uint64_t evt = audio_activity_events_.fetch_add(1, std::memory_order_relaxed) + 1;
            LOG_MODEM(INFO, "[%s] AudioActivity #%llu: ARRIVED rms=%.3f total_fed=%.2fs",
                      log_prefix_.c_str(),
                      static_cast<unsigned long long>(evt),
                      chunk_rms,
                      sync_controller_.ring_.total_fed_ / 48000.0f);
        } else if (was_active && chunk_rms < ACTIVITY_GATE_LOW) {
            audio_activity_.store(false, std::memory_order_relaxed);
            // No log on departure to keep noise down — "arrived" events are enough.
        }
    }

    // The receiver's noise floor as this chunk arrives: learned from the audio before it.
    std::shared_ptr<const audio::NoiseFloorShape> floor_now =
        noise_floor_source_ ? noise_floor_source_->noiseFloorShape() : nullptr;

    // The ring gets the samples exactly as the sound card delivered them: no receive gate reads the
    // absolute level (INV-RX-LEVEL-001), so there is nothing for a level normalizer to do.
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);

    size_t prev_total = sync_controller_.ring_.total_fed_;

    auto overflow = buffer_policy::planOverflowRecovery(
        sync_controller_.ring_.write_pos_, sync_controller_.ring_.correlation_pos_, sync_controller_.ring_.total_fed_, count, sync_controller_.ring_.buffer_capacity_samples_,
        CORR_INVARIANT_GUARD, OVERFLOW_RECOVERY_KEEP);

    if (overflow.pointer_drift_detected) {
        sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.write_pos_;
        sync_controller_.ring_.setSearchFloorLocked(sync_controller_.ring_.total_fed_);
        LOG_MODEM(WARN, "[%s] Correlation pointer drift detected, resetting search cursor",
                  log_prefix_.c_str());
    }

    // If adding these samples would overflow, drop backlog aggressively enough
    // to recover in one step. Small drops (~1k) cause repeated overflow storms.
    if (overflow.overflow) {
        sync_controller_.ring_.correlation_pos_ = overflow.new_correlation_pos;
        sync_controller_.ring_.setSearchFloorLocked(sync_controller_.ring_.ringPosToAbsoluteLocked(sync_controller_.ring_.correlation_pos_));
        // The saved detector window belongs to audio the overflow policy has explicitly discarded,
        // and any in-flight frame context is stale: the decode thread drops both and resyncs from
        // current audio at its next boundary (it owns that state; this is the feeding thread).
        // The pass in flight abandons on the generation.
        reset_generation_.fetch_add(1);
        pending_overflow_decode_reset_ = true;
        if (pending_cursor_) {
            pending_cursor_abs_ = std::max(pending_cursor_abs_, sync_controller_.ring_.ringPosToAbsoluteLocked(
                                                                    overflow.new_correlation_pos));
            pending_floor_valid_ = true;
        }
        const bool reset_decode_state = true;

        overflow_events_++;
        {
            std::lock_guard<std::mutex> slock(stats_mutex_);
            stats_.buffer_overflows = overflow_events_;
            stats_.overflow_samples_dropped += overflow.samples_to_drop;
            if (reset_decode_state) {
                stats_.overflow_state_resets++;
            }
        }
        if (overflow_events_ <= 3 || (overflow_events_ % 25) == 0) {
            LOG_MODEM(WARN, "[%s] Buffer overflow, dropped %zu unsearched samples (corr_pos=%zu, keep=%zu, state_reset=%d, total=%llu)",
                      log_prefix_.c_str(), overflow.samples_to_drop, sync_controller_.ring_.correlation_pos_,
                      overflow.target_after_write,
                      reset_decode_state ? 1 : 0,
                      static_cast<unsigned long long>(overflow_events_));
        }
    }

    sync_controller_.ring_.writeSamplesToRingLocked(samples, count);

    sync_controller_.ring_.total_fed_ += count;
    lifetime_fed_ += count;  // never reset: the handshake copies' clock (INV-HANDSHAKE-COMBINE-001)

    if (floor_now && (noise_floor_history_.empty() || noise_floor_history_.back().second != floor_now)) {
        noise_floor_history_.emplace_back(prev_total, std::move(floor_now));
    }
    {
        // Keep the snapshots the ring's audio can still ask for: from the newest one at or before
        // the oldest sample held.
        const size_t fed = sync_controller_.ring_.total_fed_;
        const size_t cap = sync_controller_.ring_.buffer_capacity_samples_;
        const size_t oldest = fed > cap ? fed - cap : 0;
        while (noise_floor_history_.size() >= 2 && noise_floor_history_[1].first <= oldest) {
            noise_floor_history_.pop_front();
        }
    }

    // Update backlog telemetry for UI/CLI diagnostics.
    const auto backlog = buffer_policy::computeBacklog(
        sync_controller_.ring_.write_pos_, sync_controller_.ring_.correlation_pos_, sync_controller_.ring_.total_fed_, sync_controller_.ring_.buffer_capacity_samples_, 48000.0f);
    {
        std::lock_guard<std::mutex> slock(stats_mutex_);
        stats_.current_unsearched_samples = backlog.unsearched_samples;
        stats_.peak_unsearched_samples = std::max<uint64_t>(stats_.peak_unsearched_samples,
                                                            static_cast<uint64_t>(backlog.unsearched_samples));
        stats_.backlog_ms = backlog.backlog_ms;
        stats_.peak_backlog_ms = std::max(stats_.peak_backlog_ms, backlog.backlog_ms);
        stats_.buffer_fill_percent = backlog.fill_percent;
    }

    // Log at key thresholds to track audio arrival
    float audio_sec = sync_controller_.ring_.total_fed_ / 48000.0f;
    auto crossedSecond = [prev_total, this](float sec) {
        size_t threshold = static_cast<size_t>(sec * 48000);
        return prev_total < threshold && sync_controller_.ring_.total_fed_ >= threshold;
    };

    // Log every 0.5 seconds of audio
    if (crossedSecond(0.5f) || crossedSecond(1.0f) || crossedSecond(1.5f) ||
        crossedSecond(2.0f) || crossedSecond(2.5f) || crossedSecond(3.0f)) {
        float rms = 0.0f;
        for (size_t i = 0; i < count; i++) rms += samples[i] * samples[i];
        rms = std::sqrt(rms / count);
        LOG_MODEM(INFO, "[%s] feed: audio=%.2fs, RMS=%.4f",
                  log_prefix_.c_str(), audio_sec, rms);
    }

    // Wake up decode thread
    new_data_available_ = true;
    sync_controller_.ring_.data_cv_.notify_one();
}

// ============================================================================
// DECODE THREAD - State machine for continuous correlation
// ============================================================================

void StreamingDecoder::processBuffer() {
    // Wait for new data or timeout
    bool woke_with_data = false;
    {
        std::unique_lock<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        woke_with_data = sync_controller_.ring_.data_cv_.wait_for(lock, std::chrono::milliseconds(50), [this] {
            return shutdown_.load() || new_data_available_;
        });
        if (shutdown_.load()) return;
        if (!woke_with_data) return;  // Timeout with no new audio; avoid stale re-search churn
        new_data_available_ = false;  // Clear flag after waking
        decode_thread_id_.store(std::this_thread::get_id(), std::memory_order_release);
        // The session's requests since the last boundary (setMode / setOFDMConfig / endCallBandwidth /
        // waveform options), before any rebuild below - they may configure the waveform it installs.
        applyPendingModeLocked();
        if (pending_decode_reset_) {
            resetDecodeOwnedLocked(pending_decode_reset_doppler_);
            pending_decode_reset_ = false;
            pending_decode_reset_doppler_ = false;
        }
        if (pending_overflow_decode_reset_) {
            pending_overflow_decode_reset_ = false;
            deferred_future_sync_ = {};
            if (state_ != DecoderState::SEARCHING || sync_controller_.have_burst_descriptor_) {
                state_ = DecoderState::SEARCHING;
                pending_total_cw_ = 0;
                deferActiveBurstDescriptorGeometryResetLocked();
                burst_soft_buffer_.clear();
                burst_predecoded_.clear();
                descriptor_group_size_locked_ = false;
                burst_metric_templates_.clear();
            }
        }
        applyPendingCursorLocked();
        pass_generation_ = reset_generation_.load(std::memory_order_acquire);
        // A reset requested off this thread (BUG-DECODER-RESET-MID-DECODE): apply it here, before
        // any pending rebuild below replaces the waveform and before any decode work.
        if (waveform_reset_pending_) {
            waveform_reset_pending_ = false;
            if (waveform_) waveform_->reset();
        }
        // §14.36: apply pending waveform changes BEFORE any decode work in
        // this processBuffer iteration. The actual configure() / waveform_
        // reconstruction (replaces modulator_/demodulator_/chirp_sync_
        // unique_ptrs) runs here at a clean boundary — never mid-decode.
        // Retire descriptor-owned Z before any queued waveform rebuild. This
        // covers lifecycle/overflow resets requested off the decode thread.
        applyPendingActiveBurstDescriptorGeometryReset();
        applyPendingBurstGroupSizeLocked();
        // Connected-OFDM-mode rebuild MUST run before descriptor-driven rate
        // change (it constructs the waveform_ that the rate change then
        // reconfigures). Both routes through deferred pending so RX never
        // crashes in HilbertTransform::process when ALPHA adapts its rate.
        applyPendingConnectedOFDMMode();
        applyPendingMCDPSKConfig();
        applyPendingDescriptorDataMode();
        // INV-DESC-RUNG-PRIOR-001: a rung trial lives only while its frame waits or decodes; one
        // left behind (a reset, a session change, a mode switch off this thread) ends here.
        if (rung_trial_.active &&
            ((state_ != DecoderState::SYNC_FOUND && state_ != DecoderState::DECODING) ||
             !connected_ || !protocol::isOFDMMode(mode_))) {
            endRungTrialLocked();
        }
        syncStructurePriorGridLocked();
        // The boundary's applies, visible to other threads' getters (BUG-DECODER-MOD-GETTER-UNLOCKED).
        publishDataModeLocked();

        // BUG-DISCONNECT-WAVEFORM-SWAP-SIGSEGV: release waveforms retired by a
        // setMode() swap on the protocol/GUI thread. THIS is the only safe point —
        // we are on the decode thread, at the top of the iteration, so no
        // waveform->... call can be in flight. Normally empty; at most one entry
        // per mode change.
        retired_waveforms_.clear();
    }
    // From here to the return this decoder's pass is in flight: a setter called on this thread from
    // a callback posts instead of applying (ownerContextLocked).
    in_pass_ = true;
    // At the pass's end, on every return: the decode profile it leaves is published (a monitor rung
    // trial and its restore inside the pass never were, BUG-DECODER-MOD-GETTER-UNLOCKED). The
    // profile is this thread's; reading it here needs no lock.
    struct PassEnd {
        StreamingDecoder& self;
        ~PassEnd() {
            self.publishDataModeLocked();
            self.in_pass_ = false;
        }
    } pass_end{*this};

    // BUG-HALFOPEN-CONNECT: a responder switches its primary decoder to OFDM
    // immediately after sending CONNECT_ACK.  If that ACK was lost, the peer's
    // repeated fixed-profile MC-DPSK CONNECT shares the same full dual-chirp
    // anchor and is initially indistinguishable from the expected first OFDM
    // frame.  The complete MC body arrives several seconds later, so retry it
    // asynchronously from the retained raw ring instead of blocking acquisition.
    // A recovered CONNECT can synchronously queue an ACK; end this decode tick so
    // no stale false-OFDM state is processed after the callback.
    if (tryDecodePendingHandshakeMCDPSKConnect()) {
        return;
    }
    // BUG-MCDPSK-TAIL-LOST-NO-ACK: a burst that lost its end-of-turn frame is answered once its
    // latest air end has passed (finishMCDPSKCompactBurst).
    maybeReleaseMcDpskTailReport();

    switch (state_) {
        case DecoderState::SEARCHING: {
            // SEARCH CATCH-UP DRAIN. processBuffer runs once per audio-chunk wake-up
            // (single new_data_available_ flag) and a plain searchForSync() advances
            // correlation_pos_ by one correlation_step (~100 ms). Since audio also
            // arrives at ~real time, the search position advances at the SAME rate as
            // incoming audio: once it falls behind it never catches up. After a burst
            // it trails live audio by ~2.4 s, so a post-burst full-anchor frame's
            // up-chirp lands at the search window's trailing edge BEFORE its down-chirp
            // has been received → detectDualChirp reports "down NOT found" and MISSes
            // (stranded the Winlink-B2F FF/turnaround frame). Drain the unsearched
            // backlog by stepping repeatedly this wake-up until the search is tracking
            // live audio again (searchForSync self-limits at min_search unsearched
            // samples, so backlog stops shrinking at the structural floor) or sync is
            // found. Warm-sync (normal in-burst group boundaries) keeps the backlog
            // small, so this loop is a no-op there and does not change burst behavior.
            constexpr int kMaxSearchCatchupSteps = 64;
            size_t prev_backlog = SIZE_MAX;
            for (int step = 0; step < kMaxSearchCatchupSteps; ++step) {
                searchForSync();
                if (state_ != DecoderState::SEARCHING) break;  // sync acquired
                size_t backlog;
                {
                    std::lock_guard<std::mutex> lk(sync_controller_.ring_.buffer_mutex_);
                    const size_t corr_abs = sync_controller_.ring_.ringPosToAbsoluteLocked(
                        sync_controller_.ring_.correlation_pos_);
                    backlog = sync_controller_.ring_.total_fed_ > corr_abs
                                  ? sync_controller_.ring_.total_fed_ - corr_abs
                                  : 0;
                }
                // No further progress (reached the structural floor or waiting for
                // more samples) → done draining for this wake-up.
                if (backlog >= prev_backlog) break;
                prev_backlog = backlog;
            }
            break;
        }

        case DecoderState::SYNC_FOUND:
            checkIfReadyToDecode();
            break;

        case DecoderState::DECODING:
            decodeCurrentFrame();
            break;

        case DecoderState::BURST_ACCUMULATING:
            accumulateBurstFrames();
            break;

        case DecoderState::MCDPSK_BURST_CONTINUING:
            continueMCDPSKCompactBurst();
            break;
    }
}

bool StreamingDecoder::tryDecodePendingHandshakeMCDPSKConnect() {
    if (!handshake_confirmation_pending_.load(std::memory_order_acquire)) {
        return false;
    }
    PendingHandshakeMCDPSKConnect candidate;
    std::vector<float> raw_frame;
    size_t frame_end_abs = 0;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        if (!connected_ || mode_ != protocol::WaveformMode::OFDM_CHIRP ||
            !pending_handshake_mcdpsk_connect_.valid) {
            return false;
        }

        if (pending_handshake_mcdpsk_connect_.generation !=
            reset_generation_.load(std::memory_order_acquire)) {
            LOG_MODEM(INFO,
                      "[%s] Half-open CONNECT fallback dropped: receive epoch changed",
                      log_prefix_.c_str());
            pending_handshake_mcdpsk_connect_ = {};
            return false;
        }

        candidate = pending_handshake_mcdpsk_connect_;
        const size_t total_fed = sync_controller_.ring_.total_fed_;
        const size_t capacity = sync_controller_.ring_.buffer_capacity_samples_;
        const size_t oldest_abs = total_fed > capacity ? total_fed - capacity : 0;

        if (candidate.required_samples == 0 ||
            candidate.required_samples > capacity ||
            candidate.training_abs < oldest_abs) {
            LOG_MODEM(WARN,
                      "[%s] Half-open CONNECT fallback dropped: raw span no longer "
                      "resident (training_abs=%zu oldest_abs=%zu required=%zu cap=%zu)",
                      log_prefix_.c_str(), candidate.training_abs, oldest_abs,
                      candidate.required_samples, capacity);
            pending_handshake_mcdpsk_connect_ = {};
            return false;
        }

        // The detector can lock as soon as training begins.  Do not consume the
        // candidate until every fixed CONNECT codeword (kConnectFrameCodewords) is in the
        // ring; processBuffer remains non-blocking while those samples arrive.
        if (total_fed < candidate.training_abs ||
            total_fed - candidate.training_abs < candidate.required_samples) {
            return false;
        }

        frame_end_abs = candidate.training_abs + candidate.required_samples;
        raw_frame.resize(candidate.required_samples);
        size_t pos = sync_controller_.ring_.absoluteToRingLocked(
            candidate.training_abs);
        for (size_t i = 0; i < candidate.required_samples; ++i) {
            raw_frame[i] = sync_controller_.ring_.buffer_[pos];
            pos = sync_controller_.ring_.wrapRingIndexLocked(pos + 1);
        }

        // Exactly one bounded attempt per accepted full anchor.  A failed body
        // decode is not retried against the same samples; the peer's next CONNECT
        // retry will carry a new dual-chirp anchor and arm a fresh candidate.
        pending_handshake_mcdpsk_connect_ = {};
    }

    if (!handshake_confirmation_pending_.load(std::memory_order_acquire)) {
        return false;
    }

    HypothesisAttempt attempt(hypotheses_, Hypothesis::HalfOpenConnect);
    auto mc_waveform = std::make_unique<MCDPSKWaveform>(candidate.config);
    mc_waveform->configure(Modulation::DBPSK, CodeRate::R1_4);
    mc_waveform->setFrequencyOffset(candidate.cfo_hz);
    if (!mc_waveform->process(
            SampleSpan(raw_frame.data(), raw_frame.size()))) {
        LOG_MODEM(INFO,
                  "[%s] Half-open CONNECT fallback demod failed "
                  "(corr=%.3f samples=%zu)",
                  log_prefix_.c_str(), candidate.correlation, raw_frame.size());
        return false;
    }

    // Both handshake framings over the one span, as the MC-DPSK decoders read it: the fixed DBPSK
    // CONNECT, then the 16-FSK handshake frame (handshake_mfsk.hpp) - what every wideband CONNECT
    // RETRY is, so the only frame a half-open responder hears again
    // (BUG-HALF-OPEN-FALLBACK-STALE-MFSK). The span's place on the lifetime clock keys the 16-FSK
    // copies held for combining (INV-HANDSHAKE-COMBINE-001).
    current_frame_stream_pos_ = streamPosOfAbs(candidate.training_abs);
    auto soft_bits = mc_waveform->getSoftBits();
    DecodeResult result = decodeMCDPSKFrame(
        soft_bits, CodeRate::R1_4, v2::getBytesPerCodeword(CodeRate::R1_4),
        /*snr=*/0.0f, candidate.cfo_hz, mc_waveform.get());
    const auto hdr = result.success ? v2::parseHeader(result.frame_data)
                                    : v2::HeaderInfo{};
    // The initiator's frames on the handshake waveform while it has not confirmed the session: a
    // CONNECT retry (the cached ACK is replayed), or the DISCONNECT of a call it cancelled
    // (INV-CALL-CANCEL-001) - keyed from idle, so DBPSK on this span; dropped here, it left the
    // responder half-open until its 240 s release. Connection checks the addresses and the sender.
    const bool initiator_frame =
        hdr.valid && (hdr.type == v2::FrameType::CONNECT || hdr.type == v2::FrameType::DISCONNECT);
    attempt.decodedIf(result.success && initiator_frame);
    if (!result.success || !initiator_frame) {
        LOG_MODEM(INFO,
                  "[%s] Half-open CONNECT fallback body rejected "
                  "(success=%d type=%s cw=%d/%d)",
                  log_prefix_.c_str(), result.success ? 1 : 0,
                  v2::frameTypeToString(result.frame_type), result.codewords_ok,
                  result.codewords_ok + result.codewords_failed);
        return false;
    }
    if (reset_generation_.load(std::memory_order_acquire) !=
        candidate.generation) {
        LOG_MODEM(INFO,
                  "[%s] Half-open CONNECT fallback result dropped: "
                  "receive epoch changed during MC decode",
                  log_prefix_.c_str());
        return false;
    }
    if (!handshake_confirmation_pending_.load(std::memory_order_acquire)) {
        return false;
    }

    // This path exists only to recover the unconfirmed initiator's duplicate CONNECT or its
    // cancel's DISCONNECT.  Its MC demod metrics are not an OFDM link-adaptation observation; keep
    // the routed SNR explicitly empty.  The complete fixed frame is also exact proof that the peer
    // has finished this physical turn, so Connection may answer it (the cached ACK, the close ACK)
    // without colliding with its body.
    result.snr_db = 0.0f;
    result.snr_source = SNRSource::NONE;
    result.sync_quality_db = 0.0f;
    result.physical_turn_complete = true;

    if (!resetFalseOFDMStateAfterRecoveredConnect(candidate, frame_end_abs)) {
        return false;
    }
    // reset(false) is allowed (ModemEngine::clearRxBuffer) while the responder stays
    // half-open.  It increments the epoch before waiting for the ring lock; if
    // it landed immediately after teardown, do not re-inject a pre-reset frame.
    if (reset_generation_.load(std::memory_order_acquire) !=
            candidate.generation ||
        !handshake_confirmation_pending_.load(std::memory_order_acquire)) {
        return false;
    }
    stampRxSignal();
    stampRxSubstantive();
    {
        std::lock_guard<std::mutex> slock(stats_mutex_);
        stats_.frames_decoded++;
    }
    {
        std::lock_guard<std::mutex> qlock(queue_mutex_);
        frame_queue_.push(result);
    }

    LOG_MODEM(WARN,
              "[%s] Half-open %s recovered through MC-DPSK fallback; delivering it%s",
              log_prefix_.c_str(), v2::frameTypeToString(hdr.type),
              hdr.type == v2::FrameType::CONNECT ? " for collision-safe cached ACK replay"
                                                 : " (the initiator cancelled its call)");
    if (frame_callback_) {
        frame_callback_(result);
    }
    return true;
}

bool StreamingDecoder::resetFalseOFDMStateAfterRecoveredConnect(
    const PendingHandshakeMCDPSKConnect& candidate, size_t frame_end_abs) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    if (reset_generation_.load(std::memory_order_acquire) !=
            candidate.generation ||
        !handshake_confirmation_pending_.load(std::memory_order_acquire) ||
        !connected_ || mode_ != protocol::WaveformMode::OFDM_CHIRP) {
        LOG_MODEM(INFO,
                  "[%s] Half-open CONNECT fallback teardown dropped: "
                  "receive epoch or mode changed",
                  log_prefix_.c_str());
        return false;
    }

    // The accepted chirp may already have armed an OFDM descriptor/group and
    // consumed several MC symbols as nonsense OFDM.  Tear that state down
    // silently: in particular, do NOT finalize the group and do NOT emit a 0/N
    // outcome or tone ACK for it.
    state_ = DecoderState::SEARCHING;
    pending_total_cw_ = 0;
    deferred_future_sync_ = {};
    sync_from_warm_timed_window_ = false;
    sync_from_full_anchor_fallback_ = false;
    sync_from_structure_anchor_ = false;
    last_sync_expected_full_anchor_ = false;
    truncation_hold_sync_pos_ = 0;
    truncation_hold_frame_len_ = 0;

    clearActiveBurstDescriptorGeometry();
    if (waveform_) {
        waveform_->reset();
    }
    discardBurstGroupAccumulators();
    burst_arm_provenance_ = BurstArmProvenance::NONE;
    burst_substantive_members_ = 0;
    burst_unproven_start_abs_ = 0;
    burst_next_pos_ = 0;
    burst_min_block_ = 0;
    burst_logical_index_ = -1;
    last_decoded_sync_pos_ = SIZE_MAX;

    burst_air_end_provisional_.store(false, std::memory_order_relaxed);
    provisional_burst_anchor_abs_.store(0, std::memory_order_relaxed);
    provisional_burst_anchor_full_chirp_.store(false,
                                               std::memory_order_relaxed);
    burst_air_end_abs_.store(0, std::memory_order_relaxed);
    position_turn_end_abs_.store(0, std::memory_order_relaxed);
    burst_data_start_abs_ = 0;
    anchored_burst_backstop_armed_ = false;
    anchored_burst_backstop_arm_abs_ = 0;
    anchored_burst_payload_seen_ = false;

    // Any pilot updates extracted from the MC body were false OFDM evidence.
    // Revoke them and retain only the common dual-chirp CFO as a cold seed; the
    // next genuine OFDM full anchor remains authoritative.
    cfo_tracker_.reset();
    cfo_tracker_.store(candidate.cfo_hz);
    sync_cfo_ = candidate.cfo_hz;

    // `populateDecodeMetrics()` admits physical OFDM readings even for failed
    // LDPC members.  Those members were the MC CONNECT body viewed through the
    // wrong demodulator, so restore the exact channel state captured after the
    // legitimate shared chirp and before any false OFDM body processing.
    if (candidate.measurements.valid) {
        {
            std::lock_guard<std::mutex> physical_lock(physical_ring_mutex_);
            physical_ring_ = candidate.measurements.physical_ring;
            physical_ring_count_ = candidate.measurements.physical_ring_count;
        }
        last_ofdm_broadband_snr_db_valid_.store(
            candidate.measurements.ofdm_snr_valid, std::memory_order_relaxed);
        last_ofdm_broadband_snr_db_.store(candidate.measurements.ofdm_snr_db,
                                          std::memory_order_relaxed);
        last_evm_snr_db_valid_.store(candidate.measurements.evm_snr_valid,
                                     std::memory_order_relaxed);
        last_evm_snr_db_.store(candidate.measurements.evm_snr_db,
                               std::memory_order_relaxed);
        last_fading_index_.store(candidate.measurements.fading_index,
                                 std::memory_order_relaxed);
        last_fading_index_valid_.store(candidate.measurements.fading_index_valid,
                                       std::memory_order_relaxed);
    }

    pending_handshake_mcdpsk_connect_ = {};
    sync_controller_.expect_full_ofdm_anchor_ = true;
    sync_controller_.clearRejectStreak();
    resetFrameArrivalTrackingLocked();
    sync_controller_.ring_.correlation_pos_ =
        sync_controller_.ring_.absoluteToRingLocked(frame_end_abs);
    sync_controller_.ring_.setSearchFloorLocked(frame_end_abs);
    burst_next_pos_ = sync_controller_.ring_.correlation_pos_;
    return true;
}

bool StreamingDecoder::hasFrame() const {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return !frame_queue_.empty();
}

DecodeResult StreamingDecoder::getFrame() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (frame_queue_.empty()) return DecodeResult{};
    DecodeResult r = std::move(frame_queue_.front());
    frame_queue_.pop();
    return r;
}

// ============================================================================
// MODE CONTROL
// ============================================================================

void StreamingDecoder::setMode(protocol::WaveformMode mode, bool connected) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);

    // Requested state (docs/DECODER_OWNERSHIP_DESIGN_2026_12_08.md): the caller's view, written here
    // under M; the decode thread applies it (mode_, connected_, waveform_, its decode state) at its
    // next boundary - at once when this call is the owner's outside a pass.
    if (req_mode_ == mode && req_connected_ == connected) return;

    const bool waveform_mode_changed = req_mode_ != mode;
    const bool ending_connected_session = req_connected_ && !connected;
    if (req_connected_ != connected) {
        pending_mode_connected_changed_ = true;
    }
    req_mode_ = mode;
    req_connected_ = connected;
    if (ending_connected_session) {
        handshake_mfsk_clear_requested_.store(true, std::memory_order_release);
        mc_data_combiner_clear_requested_.store(true, std::memory_order_release);
        ofdm_data_combiner_clear_requested_.store(true, std::memory_order_release);
        pending_mode_ending_session_ = true;
    }
    if (!connected) {
        handshake_confirmation_pending_.store(false, std::memory_order_release);
        pending_mode_disconnected_ = true;
    }
    if (waveform_mode_changed && !protocol::isOFDMMode(mode)) {
        pending_connected_ofdm_change_ = false;
    }

    deferActiveBurstDescriptorGeometryResetLocked();

    if (waveform_mode_changed) {
        std::unique_ptr<IWaveform> next;
        if (mode == protocol::WaveformMode::MC_DPSK) {
            auto mc = WaveformFactory::createMCDPSK(mc_dpsk_config_);
            if (mc && isMcDpskModulation(current_modulation_)) {
                mc->configure(current_modulation_, code_rate_);
            }
            next = std::move(mc);
        } else {
            next = WaveformFactory::create(mode);
        }
        if (next) {
            next->setCarrierMask(carrier_mask_);
        }
        installRequestedWaveformLocked(std::move(next));
    }

    if (ending_connected_session) {
        endCallBandwidthLocked();  // after the waveform above: it may be the 500 Hz MC-DPSK one
    }

    // The ring is shared with the feed and stays under M: the search restarts at live audio now.
    // The reject streak is the decode thread's: the clear is posted.
    sync_controller_.requestRejectStreakClear();
    sync_controller_.expect_full_ofdm_anchor_ = false;
    sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.write_pos_;
    sync_controller_.ring_.setSearchFloorLocked(sync_controller_.ring_.total_fed_);
    pending_cursor_ = true;
    pending_cursor_abs_ = sync_controller_.ring_.total_fed_;
    pending_floor_valid_ = true;
    burst_air_end_provisional_.store(false, std::memory_order_relaxed);
    provisional_burst_anchor_abs_.store(0, std::memory_order_relaxed);
    provisional_burst_anchor_full_chirp_.store(false, std::memory_order_relaxed);
    burst_air_end_abs_.store(0, std::memory_order_relaxed);
    position_turn_end_abs_.store(0, std::memory_order_relaxed);

    pending_mode_apply_ = true;
    if (ownerContextLocked()) applyPendingModeLocked();

    LOG_MODEM(INFO, "StreamingDecoder: Mode=%s (%s), reset corr_pos=%zu",
              protocol::waveformModeToString(mode), connected ? "connected" : "disconnected", sync_controller_.ring_.correlation_pos_);
}

bool StreamingDecoder::ownerContextLocked() const {
    const std::thread::id owner = decode_thread_id_.load(std::memory_order_acquire);
    if (owner == std::thread::id{}) return true;  // no pass has run: nothing in flight
    return owner == std::this_thread::get_id() && !in_pass_;
}

void StreamingDecoder::installRequestedWaveformLocked(std::unique_ptr<IWaveform> wf) {
    // Latest wins: a pending waveform the owner never applied is retired with the rest (freed by the
    // owner at its boundary, under M).
    if (pending_waveform_) retired_waveforms_.push_back(std::move(pending_waveform_));
    pending_waveform_ = std::move(wf);
}

// On the owner, under M: what setMode / setOFDMConfig / endCallBandwidth / the waveform options
// asked for since the last boundary.
void StreamingDecoder::setSoftCombineBuffer(fec::SoftCombineBuffer* buffer) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    req_harq_buffer_ = buffer;
    if (ownerContextLocked()) applyPendingModeLocked();
}

void StreamingDecoder::setBurstTransportRxEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    req_burst_transport_rx_ = enabled;
    if (ownerContextLocked()) applyPendingModeLocked();
}

void StreamingDecoder::applyPendingModeLocked() {
    // The engine's stored settings (BUG-LISTENER-SETTINGS-CROSS-THREAD): read by the decode pass.
    harq_buffer_ = req_harq_buffer_;
    burst_transport_rx_ = req_burst_transport_rx_;
    use_carrier_ldpc_interleaver_ = req_use_carrier_ldpc_interleaver_;
    if (pending_waveform_) {
        if (waveform_) retired_waveforms_.push_back(std::move(waveform_));
        waveform_ = std::move(pending_waveform_);
    }
    if (pending_waveform_options_) {
        pending_waveform_options_ = false;
        if (waveform_) {
            waveform_->setCarrierMask(carrier_mask_);
            waveform_->setCarrierInterleaverEnabled(use_carrier_ldpc_interleaver_);
        }
    }
    if (!pending_mode_apply_) return;
    pending_mode_apply_ = false;
    clearEpochPositionsLocked(/*clear_last_anchor=*/false);
    mode_ = req_mode_;
    connected_ = req_connected_;
    if (pending_mode_connected_changed_) {
        rung_prior_.reset();
        rung_adopted_pending_ = false;
    }
    if (pending_mode_ending_session_) sco_tracker_.reset();
    if (pending_mode_disconnected_) half_open_measurement_snapshot_ = {};
    pending_mode_connected_changed_ = false;
    pending_mode_ending_session_ = false;
    pending_mode_disconnected_ = false;
    deferred_future_sync_ = {};
    pending_handshake_mcdpsk_connect_ = {};
    state_ = DecoderState::SEARCHING;
    pending_total_cw_ = 0;
    sync_from_warm_timed_window_ = false;
    resetFrameArrivalTrackingLocked();
    constellation_cache_.clear();
    constellation_cache_time_ = std::chrono::steady_clock::time_point{};
    constellation_mod_cache_valid_ = false;

    // Clear burst interleave state on mode change
    burst_soft_buffer_.clear();
    burst_predecoded_.clear();
    descriptor_group_size_locked_ = false;  // group ended/aborted — cfg writes may apply again
    burst_metric_templates_.clear();
    last_group_evm_snr_frames_.clear();
    last_group_frame_carriers_.clear();
    last_group_temporal_cv_frames_.clear();
    last_group_channel_snr_frames_.clear();
    last_group_fading_evidence_frames_.clear();
    last_group_evm_carrier_counts_.clear();
    burst_arm_provenance_ = BurstArmProvenance::NONE;
    burst_substantive_members_ = 0;
    burst_unproven_start_abs_ = 0;
    // Mode/session transitions invalidate the absolute sample identity that armed
    // the no-group backstop. Leaving either field behind can make the new mode fire
    // a synthetic crater ACK against an anchor from the previous receive epoch.
    anchored_burst_backstop_armed_ = false;
    anchored_burst_backstop_arm_abs_ = 0;
    anchored_burst_payload_seen_ = false;
    burst_data_start_abs_ = 0;

}

void StreamingDecoder::setCarrierMask(uint64_t active_mask) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    carrier_mask_ = active_mask;
    if (pending_waveform_) pending_waveform_->setCarrierMask(active_mask);
    pending_waveform_options_ = true;
    if (ownerContextLocked()) applyPendingModeLocked();
}

void StreamingDecoder::setCarrierLdpcInterleaver(bool enable) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    req_use_carrier_ldpc_interleaver_ = enable;
    // The decode thread's own call (the burst descriptor's flag) takes effect at once, as it
    // always did; any other thread's is applied at the owner's boundary
    // (BUG-LISTENER-SETTINGS-CROSS-THREAD: the engine re-applies it to a running listener).
    const std::thread::id owner = decode_thread_id_.load(std::memory_order_acquire);
    if (owner == std::thread::id{} || owner == std::this_thread::get_id()) {
        use_carrier_ldpc_interleaver_ = enable;
    }
    if (pending_waveform_) pending_waveform_->setCarrierInterleaverEnabled(enable);
    pending_waveform_options_ = true;
    if (ownerContextLocked()) applyPendingModeLocked();
}

void StreamingDecoder::announceChirpAnchorOnce() {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    sync_controller_.announced_chirp_anchor_ = true;
}

void StreamingDecoder::expectFullOFDMAnchorOnce() {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    if (!req_connected_ || !protocol::isOFDMMode(req_mode_)) {
        sync_controller_.expect_full_ofdm_anchor_ = false;
        return;
    }

    sync_controller_.expect_full_ofdm_anchor_ = true;
    sync_controller_.requestRejectStreakClear();  // the decode thread's: posted
    LOG_MODEM(INFO, "StreamingDecoder: expecting full OFDM chirp+LTS timing anchor");
}

void StreamingDecoder::clearFullOFDMAnchorExpectation() {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    if (sync_controller_.expect_full_ofdm_anchor_) {
        LOG_MODEM(INFO, "StreamingDecoder: clearing pending full OFDM DATA anchor");
    }
    sync_controller_.expect_full_ofdm_anchor_ = false;
}

bool StreamingDecoder::expectsFullOFDMAnchorForTesting() const {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    return sync_controller_.expect_full_ofdm_anchor_;
}

void StreamingDecoder::setHandshakeConfirmationPending(bool pending) {
    // The candidate contains absolute positions into the current receive epoch.
    // Clear it on either edge: TRUE starts a fresh half-open interval, while FALSE
    // is authoritative proof that cross-mode CONNECT recovery is no longer valid.
    // Publish FALSE before waiting for the ring lock so an in-flight fallback
    // cannot deliver after confirmation. Publish TRUE only after the old candidate
    // is gone, so acquisition cannot arm a fresh candidate and have this setter
    // erase it on the way into the half-open state.
    if (!pending) {
        handshake_confirmation_pending_.store(false, std::memory_order_release);
    }
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    pending_handshake_mcdpsk_connect_ = {};
    if (pending) {
        half_open_measurement_snapshot_ = {};
        {
            std::lock_guard<std::mutex> physical_lock(physical_ring_mutex_);
            half_open_measurement_snapshot_.physical_ring = physical_ring_;
            half_open_measurement_snapshot_.physical_ring_count =
                physical_ring_count_;
        }
        half_open_measurement_snapshot_.ofdm_snr_valid =
            last_ofdm_broadband_snr_db_valid_.load(std::memory_order_relaxed);
        half_open_measurement_snapshot_.ofdm_snr_db =
            last_ofdm_broadband_snr_db_.load(std::memory_order_relaxed);
        half_open_measurement_snapshot_.evm_snr_valid =
            last_evm_snr_db_valid_.load(std::memory_order_relaxed);
        half_open_measurement_snapshot_.evm_snr_db =
            last_evm_snr_db_.load(std::memory_order_relaxed);
        half_open_measurement_snapshot_.fading_index =
            last_fading_index_.load(std::memory_order_relaxed);
        half_open_measurement_snapshot_.fading_index_valid =
            last_fading_index_valid_.load(std::memory_order_relaxed);
        half_open_measurement_snapshot_.valid = true;
        handshake_confirmation_pending_.store(true, std::memory_order_release);
    } else {
        // Authoritative peer traffic keeps every genuine OFDM observation made
        // during the half-open interval; only a proven duplicate CONNECT rolls
        // those speculative observations back.
        half_open_measurement_snapshot_ = {};
    }
}

void StreamingDecoder::armAnchoredBurstBackstopForTesting(size_t arm_abs) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    anchored_burst_backstop_armed_ = true;
    anchored_burst_backstop_arm_abs_ = arm_abs;
    anchored_burst_payload_seen_ = false;
}

bool StreamingDecoder::anchoredBurstBackstopArmedForTesting() const {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    return anchored_burst_backstop_armed_;
}

size_t StreamingDecoder::anchoredBurstBackstopArmAbsForTesting() const {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    return anchored_burst_backstop_arm_abs_;
}

void StreamingDecoder::applyPendingConfigForTesting() {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    applyPendingActiveBurstDescriptorGeometryReset();
    applyPendingConnectedOFDMMode();
    applyPendingMCDPSKConfig();
    applyPendingDescriptorDataMode();
    publishDataModeLocked();
}

void StreamingDecoder::setMCDPSKConfig(const MultiCarrierDPSKConfig& config) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    pending_mc_dpsk_config_ = config;
    pending_mc_dpsk_config_set_ = true;
}

void StreamingDecoder::applyPendingMCDPSKConfig() {
    // Caller holds the buffer mutex on the decode thread (top of processBuffer).
    if (!pending_mc_dpsk_config_set_) return;
    pending_mc_dpsk_config_set_ = false;
    const MultiCarrierDPSKConfig config = pending_mc_dpsk_config_;
    const bool changed =
        mc_dpsk_config_.num_carriers != config.num_carriers ||
        mc_dpsk_config_.samples_per_symbol != config.samples_per_symbol ||
        mc_dpsk_config_.bits_per_symbol != config.bits_per_symbol ||
        mc_dpsk_config_.freq_low != config.freq_low ||
        mc_dpsk_config_.freq_high != config.freq_high ||
        mc_dpsk_config_.chirp_f_start != config.chirp_f_start ||
        mc_dpsk_config_.chirp_f_end != config.chirp_f_end ||
        mc_dpsk_config_.chirp_duration_ms != config.chirp_duration_ms ||
        mc_dpsk_config_.track_clock_offset != config.track_clock_offset;
    if (!changed) return;

    mc_dpsk_config_ = config;
    mc_dpsk_carriers_ = config.num_carriers;
    wide_listen_waveform_.reset();  // rebuilt on the new profile at its next use (decode thread)
    if (mode_ == protocol::WaveformMode::MC_DPSK) {
        waveform_ = WaveformFactory::createMCDPSK(mc_dpsk_config_);
        // The rebuilt waveform keeps the session's constellation, not the config's bits per
        // symbol (BUG-MCDPSK-REBUILD-DROPS-MODULATION).
        if (waveform_ && isMcDpskModulation(current_modulation_)) {
            applyDataModeUnlocked(current_modulation_, code_rate_);
        }
    }

    LOG_MODEM(INFO, "StreamingDecoder: MC-DPSK config carriers=%d sps=%d bits/sym=%d raw=%.1f bps",
              mc_dpsk_config_.num_carriers, mc_dpsk_config_.samples_per_symbol,
              mc_dpsk_config_.bits_per_symbol, mc_dpsk_config_.getRawBitRate());
}

void StreamingDecoder::setOFDMConfig(const ModemConfig& config) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);

    // Store carrier counts regardless of current mode (used when switching to OFDM later)
    ofdm_carriers_ = config.num_carriers;
    ofdm_data_carriers_ = ofdm_link_adaptation::dataCarrierCount(
        static_cast<int>(config.num_carriers),
        config.use_pilots,
        static_cast<int>(config.pilot_spacing));

    // Only recreate waveform if currently in an OFDM mode.
    // When in MC-DPSK mode (e.g., disconnected waiting for a CONNECT), do NOT replace
    // the MC-DPSK waveform — that would break chirp-based sync detection.
    if (req_mode_ == protocol::WaveformMode::MC_DPSK) {
        LOG_MODEM(INFO, "StreamingDecoder: OFDM config stored (mode=MC-DPSK, not replacing waveform)");
        return;
    }

    // This runs on the protocol / GUI thread while the decode thread may be searching inside the
    // current waveform through a raw pointer, without this mutex (it guards the ring, not the
    // pointer). The new waveform is configured before it is published, and the replaced one is
    // parked for the decode thread to free at the top of its next iteration - setMode's deferred
    // reclamation (BUG-DISCONNECT-WAVEFORM-SWAP-SIGSEGV); assigned inline, it was destroyed under
    // the search (the residual of BUG-CHIRP-SEARCH-SEGV).
    std::unique_ptr<IWaveform> next;
    if (req_mode_ == protocol::WaveformMode::OFDM_CHIRP) {
        next = std::make_unique<OFDMChirpWaveform>(config);
        LOG_MODEM(INFO, "StreamingDecoder: OFDM_CHIRP config set (FFT=%d, carriers=%d)",
                  config.fft_size, config.num_carriers);
    } else if (req_mode_ == protocol::WaveformMode::OFDM_NARROW) {
        next = std::make_unique<OFDMChirpWaveform>(config, protocol::WaveformMode::OFDM_NARROW);
        LOG_MODEM(INFO, "StreamingDecoder: OFDM_NARROW config set (FFT=%d, carriers=%d)",
                  config.fft_size, config.num_carriers);
    } else {
        LOG_MODEM(WARN, "StreamingDecoder: unexpected OFDM mode %d; defaulting to OFDM-CHIRP",
                  static_cast<int>(req_mode_));
        next = std::make_unique<OFDMChirpWaveform>(config);
    }
    if (next) {
        next->setCarrierMask(carrier_mask_);
    }
    installRequestedWaveformLocked(std::move(next));
    if (ownerContextLocked()) applyPendingModeLocked();
}

void StreamingDecoder::setConnectedOFDMMode(protocol::WaveformMode mode,
                                            const ModemConfig& config,
                                            Modulation mod,
                                            CodeRate rate) {
    // Defer the waveform_ reconstruction to the safe top-of-processBuffer
    // boundary. Inline construction races the RX thread (which releases
    // sync_controller_.ring_.buffer_mutex_ before searchForSync) and SIGSEGVs in
    // HilbertTransform::process — same root cause as setDataMode.
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    req_mode_ = mode;  // the session's intent now; the owner applies mode_/connected_ with the rebuild
    req_connected_ = true;
    pending_connected_ofdm_mode_ = mode;
    pending_connected_ofdm_config_ = config;
    pending_connected_ofdm_mod_ = mod;
    pending_connected_ofdm_rate_ = rate;
    pending_connected_ofdm_change_ = true;
    // The owner applies the connected mode before the descriptor channel, so a session data mode
    // requested BEFORE this one (the engine's idle DBPSK/DQPSK R1/4 from its constructor or
    // setConnected(false), never consumed when no pass ran in between) would overtake the
    // connect pick (BUG-CONNECTED-DATAMODE-OVERTAKEN). This request is the newer: it supersedes it.
    // A descriptor read off the air stays - it names the group being received.
    if (pending_descriptor_rate_change_ && !pending_descriptor_from_air_) {
        pending_descriptor_rate_change_ = false;
    }
}

void StreamingDecoder::applyPendingConnectedOFDMMode() {
    // Caller already holds sync_controller_.ring_.buffer_mutex_ and we are at the safe boundary
    // (top of processBuffer, before any decode work in this iteration).
    if (!pending_connected_ofdm_change_) return;
    pending_connected_ofdm_change_ = false;
    const protocol::WaveformMode mode = pending_connected_ofdm_mode_;
    const ModemConfig& config = pending_connected_ofdm_config_;
    const Modulation mod = pending_connected_ofdm_mod_;
    const CodeRate rate = pending_connected_ofdm_rate_;

    // INV-DESC-RUNG-PRIOR-001: the session's follow-through of a rung this decoder already adopted
    // from a decoded frame (adoptCommandedRung -> DESC-SWITCH adopt -> setDataMode). Same waveform,
    // same grid, same rung: nothing to rebuild - and a rebuild would move the search cursor to the
    // live audio and reset the warm cadence that finds the rest of the burst.
    const bool adopted_follow_through =
        rung_adopted_pending_ && connected_ && mode == mode_ && waveform_ &&
        mod == rung_adopted_.mod && rate == rung_adopted_.rate &&
        mod == current_modulation_ && rate == code_rate_ &&
        ofdm_carriers_ == static_cast<int>(config.num_carriers) &&
        waveform_->getPilotSpacing() == static_cast<int>(config.pilot_spacing);
    rung_adopted_pending_ = false;
    if (adopted_follow_through) {
        LOG_MODEM(INFO,
                  "[%s] StreamingDecoder: session follows the rung adopted from a decoded frame "
                  "(%s %s) - decoder state kept",
                  log_prefix_.c_str(), modulationToString(mod), codeRateToString(rate));
        return;
    }
    // The same follow-through of a descriptor's mode hop, landing while the group it announced is
    // being collected (the protocol reacts to the descriptor on the receiver's dispatcher,
    // INV-RX-THREAD-001, so its request can reach this boundary after the descriptor channel has
    // applied the hop): the decoder already runs exactly this, and a rebuild here would drop the
    // group's warm timing and its members in flight.
    const bool descriptor_follow_through =
        descriptor_group_size_locked_ && connected_ && mode == mode_ && waveform_ &&
        mod == current_modulation_ && rate == code_rate_ &&
        ofdm_carriers_ == static_cast<int>(config.num_carriers) &&
        waveform_->getPilotSpacing() == static_cast<int>(config.pilot_spacing);
    if (descriptor_follow_through) {
        LOG_MODEM(INFO,
                  "[%s] StreamingDecoder: session follows the descriptor's %s %s while its group is "
                  "collected - decoder state kept",
                  log_prefix_.c_str(), modulationToString(mod), codeRateToString(rate));
        return;
    }
    dropRungTrialLocked();

    // FIXED-GRID: a connected same-grid OFDM reconfig (mode-hop that
    // keeps FFT/carriers/pilot spacing) must NOT force the full-anchor expectation —
    // the sender sends no anchor for it. Preserve whatever expectation already
    // stood; non-same-grid (initial connect, real grid change) arms it.
    const bool same_grid_reconfig =
        connected_ && mode == mode_ &&
        ofdm_carriers_ == static_cast<int>(config.num_carriers) &&
        waveform_ && waveform_->getPilotSpacing() ==
                         static_cast<int>(config.pilot_spacing);
    const bool preserve_full_anchor = same_grid_reconfig
        ? sync_controller_.expect_full_ofdm_anchor_.load()
        : (sync_controller_.expect_full_ofdm_anchor_.load() ||
           mode == protocol::WaveformMode::OFDM_CHIRP);

    mode_ = mode;
    connected_ = true;
    code_rate_ = rate;
    current_modulation_ = mod;
    ofdm_carriers_ = config.num_carriers;
    ofdm_data_carriers_ = ofdm_link_adaptation::dataCarrierCount(
        static_cast<int>(config.num_carriers),
        config.use_pilots,
        static_cast<int>(config.pilot_spacing));

    if (mode_ == protocol::WaveformMode::OFDM_CHIRP) {
        waveform_ = std::make_unique<OFDMChirpWaveform>(config);
    } else if (mode_ == protocol::WaveformMode::OFDM_NARROW) {
        waveform_ = std::make_unique<OFDMChirpWaveform>(config, protocol::WaveformMode::OFDM_NARROW);
    } else {
        waveform_ = std::make_unique<OFDMChirpWaveform>(config);
    }

    if (waveform_) {
        waveform_->configure(mod, rate);
        waveform_->setCarrierMask(carrier_mask_);
    }

    // Query waveform for effective pilot layout after configure().
    int pilot_spacing = waveform_ ? waveform_->getPilotSpacing() : 0;
    ofdm_data_carriers_ = ofdm_link_adaptation::dataCarrierCount(
        ofdm_carriers_, pilot_spacing > 0, pilot_spacing);
    const size_t bps = static_cast<size_t>(ofdm_link_adaptation::bitsPerOFDMSymbol(
        ofdm_carriers_, pilot_spacing > 0, pilot_spacing, mod));

    state_ = DecoderState::SEARCHING;
    pending_total_cw_ = 0;
    sync_controller_.clearRejectStreak();
    sync_controller_.expect_full_ofdm_anchor_ = preserve_full_anchor;
    sync_from_warm_timed_window_ = false;
    resetFrameArrivalTrackingLocked();
    constellation_cache_.clear();
    constellation_cache_time_ = std::chrono::steady_clock::time_point{};
    constellation_mod_cache_valid_ = false;
    // MODE-HOP CURSOR: when this
    // reconfig is the DESCRIPTOR-ADOPT's redundant second reset (a wire-declared
    // group is IN FLIGHT — descriptor_group_size_locked_), the BURST_HEADER
    // consume already parked correlation_pos_/search-floor EXACTLY at the group
    // anchor's up-chirp start. Overwriting the cursor with write_pos_/total_fed_
    // here beheads that anchor by the decode lag (~9.7 k samples measured), after
    // which the 120 k chirp-FFT quota STARVES in equilibrium against the light
    // search's 4800-per-run shared-cursor advance, and first-group arming
    // degenerates to the stochastic decayed-threshold fallback (a no-ACK RTO).
    // Preserve cursor + in-flight group state; KEEP the waveform
    // rebuild, COLD demotion and expect_full_ofdm_anchor_ semantics. Other
    // reconfigs (half-duplex turnaround, receiver idle, no group in flight) keep
    // the full reset — there the cursor jump is harmless by construction.
    if (!descriptor_group_size_locked_) {
        burst_soft_buffer_.clear();
        burst_predecoded_.clear();
        burst_metric_templates_.clear();
        sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.write_pos_;
        sync_controller_.ring_.setSearchFloorLocked(sync_controller_.ring_.total_fed_);
    } else {
        LOG_MODEM(INFO,
                  "StreamingDecoder: connected-OFDM reconfig with descriptor group in "
                  "flight — search cursor/floor and group state PRESERVED (mode-hop)");
    }

    LOG_MODEM(INFO, "StreamingDecoder: connected OFDM mode=%s, mod=%s, rate=%s, carriers=%d data=%d bps=%zu",
              protocol::waveformModeToString(mode_),
              modulationToString(mod), codeRateToString(rate),
              ofdm_carriers_, ofdm_data_carriers_, bps);
    if (sync_controller_.expect_full_ofdm_anchor_) {
        LOG_MODEM(INFO, "StreamingDecoder: connected OFDM config armed full chirp+LTS timing anchor");
    }
}

void StreamingDecoder::setDataMode(Modulation mod, CodeRate rate) {
    // processBuffer RELEASES sync_controller_.ring_.buffer_mutex_ before calling
    // searchForSync. If we applied configure() here (which replaces
    // modulator_/demodulator_/chirp_sync_ unique_ptrs), the RX thread
    // mid-searchForSync would run with stale pointers -> SIGSEGV in
    // HilbertTransform::process.
    //
    // Route ALL configure() calls through the defer-pending channel — the
    // actual configure() runs at the TOP of processBuffer (post-wait, before
    // any decode work). Same channel the BURST_HEADER intercept uses; setting
    // the same fields from setDataMode is correct (last write wins, the
    // controller's latest decision is what we want for the next iteration).
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    pending_descriptor_mod_ = mod;
    pending_descriptor_rate_ = rate;
    pending_descriptor_rate_change_ = true;
    pending_descriptor_from_air_ = false;
}

void StreamingDecoder::applyPendingDescriptorDataMode() {
    // Caller already holds sync_controller_.ring_.buffer_mutex_. Apply the deferred descriptor-driven
    // rate switch, if any (set by the BURST_HEADER intercept). This runs at the
    // top of processBuffer — between iterations — so the configure() can swap
    // modulator_/demodulator_/chirp_sync_ unique_ptrs without any concurrent
    // decode work using them. Idempotent + no-op when nothing's pending.
    if (!pending_descriptor_rate_change_) return;
    pending_descriptor_rate_change_ = false;
    const Modulation mod = pending_descriptor_mod_;
    const CodeRate rate = pending_descriptor_rate_;
    dropRungTrialLocked();  // the announced rung replaces a trial's profile
    if (mod == current_modulation_ && rate == code_rate_) {
        return;  // already matches, nothing to do
    }
    LOG_MODEM(INFO,
              "StreamingDecoder: applying deferred descriptor rate change %s %s -> %s %s",
              modulationToString(current_modulation_), codeRateToString(code_rate_),
              modulationToString(mod), codeRateToString(rate));
    applyDataModeUnlocked(mod, rate);
}

void StreamingDecoder::applyDataModeUnlocked(Modulation mod, CodeRate rate) {
    // §14.36: callable from contexts that already hold sync_controller_.ring_.buffer_mutex_ (e.g. the
    // BURST_HEADER intercept inside processBuffer), so the receiver can switch
    // rate from the descriptor's declaration mid-transfer.
    code_rate_ = rate;
    current_modulation_ = mod;
    if (waveform_) waveform_->configure(mod, rate);

    // After configure(), the waveform has updated pilot config
    // Query waveform for actual pilot_spacing (coherent modes use denser pilots)
    if (mode_ != protocol::WaveformMode::MC_DPSK && waveform_) {
        int pilot_spacing = waveform_->getPilotSpacing();
        ofdm_data_carriers_ = ofdm_link_adaptation::dataCarrierCount(
            ofdm_carriers_, pilot_spacing > 0, pilot_spacing);
    }
}


// ============================================================================
// STATUS
// ============================================================================

DecoderStats StreamingDecoder::getStats() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return stats_;
}

void StreamingDecoder::seedExpectedFrameArrivalAfterSamples(size_t delay_samples,
                                                            float confidence) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    if (!req_connected_ || !protocol::isOFDMMode(req_mode_)) {
        return;
    }
    sync_controller_.seedArrivalAfterDelay(sync_controller_.ring_.total_fed_, delay_samples, confidence);
}


StreamingDecoder::DecoderConfig StreamingDecoder::getConfig() const {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);

    DecoderConfig cfg;
    cfg.mode = mode_;
    cfg.modulation = current_modulation_;
    cfg.code_rate = code_rate_;
    if (mode_ == protocol::WaveformMode::MC_DPSK) {
        cfg.num_carriers = mc_dpsk_config_.num_carriers;
        cfg.data_carriers = mc_dpsk_config_.num_carriers;
        cfg.bits_per_symbol = static_cast<int>(mcDpskBitsPerSymbol(mc_dpsk_config_));
    } else {
        cfg.num_carriers = ofdm_carriers_;
        cfg.data_carriers = ofdm_data_carriers_;
        cfg.bits_per_symbol = ofdm_data_carriers_ * static_cast<int>(getBitsPerSymbol(current_modulation_));
    }

    // Get pilot config from waveform (coherent modes use denser pilots)
    cfg.use_pilots = true;
    cfg.pilot_spacing = waveform_ ? waveform_->getPilotSpacing() : 10;

    return cfg;
}

size_t StreamingDecoder::samplesInBuffer() const {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    return std::min(sync_controller_.ring_.total_fed_.load(), sync_controller_.ring_.buffer_capacity_samples_);
}

int64_t StreamingDecoder::audioClockSamples() {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    return static_cast<int64_t>(lifetime_fed_);
}

uint64_t StreamingDecoder::streamPosOfAbs(uint64_t frame_abs) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    const uint64_t fed = sync_controller_.ring_.total_fed_;
    const uint64_t behind = fed >= frame_abs ? fed - frame_abs : 0;
    return lifetime_fed_ >= behind ? lifetime_fed_ - behind : 0;
}

bool StreamingDecoder::isSynced() const {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    return state_ == DecoderState::SYNC_FOUND || state_ == DecoderState::DECODING
        || state_ == DecoderState::BURST_ACCUMULATING
        || state_ == DecoderState::MCDPSK_BURST_CONTINUING;
}

void StreamingDecoder::captureConstellationSnapshot() {
    // Decode thread only: the waveform is quiescent between its own calls here.
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    if (!waveform_) {
        return;
    }

    auto symbols = waveform_->getConstellationSymbols();
    if (!symbols.empty()) {
        constellation_cache_ = std::move(symbols);
        constellation_cache_time_ = std::chrono::steady_clock::now();
        constellation_mod_cache_ = waveform_->getConstellationModulation();
        constellation_mod_cache_valid_ = true;
    }
}

std::vector<std::complex<float>> StreamingDecoder::getConstellationSymbols() const {
    // Render thread: the decode thread's snapshot only (see constellation_cache_). It holds the
    // last decoded constellation until the next decode or a reset clears it.
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    return constellation_cache_;
}

Modulation StreamingDecoder::getConstellationModulation() const {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    return constellation_mod_cache_valid_ ? constellation_mod_cache_ : publishedDataMode().mod;
}

// The receiver's floor learned before absolute sample `abs` (the newest snapshot taken at or before
// it); null when none reaches back that far (the floor was still learning then).
std::shared_ptr<const audio::NoiseFloorShape> StreamingDecoder::noiseFloorBeforeLocked(size_t abs) const {
    for (auto it = noise_floor_history_.rbegin(); it != noise_floor_history_.rend(); ++it) {
        if (it->first <= abs) return it->second;
    }
    return nullptr;
}

// ============================================================================
// LIFECYCLE
// ============================================================================

void StreamingDecoder::reset(bool reset_doppler_coherence) {
    // Increment generation BEFORE acquiring lock - any ongoing search will see new value
    reset_generation_.fetch_add(1);
    explicit_resets_.fetch_add(1, std::memory_order_acq_rel);

    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);

    // ANCHOR-WAIT PRESERVE: this reset also runs inside a session (ModemEngine::clearRxBuffer; before
    // 2026-12-10 at every transmission, BUG-GUI-RADIO-TX-CAPTURE-GAP) — wiping expect_full_ofdm_anchor_ here silently DISARMS an armed
    // mode-hop full-anchor wait every time this station transmits a tone-ACK,
    // so the peer's next burst-head chirp gets only the light search and the anchor is
    // lost (repeatedly: the re-arm needs 4 light rejects, and the next ACK TX would
    // disarm it again — a long blackout on a calm channel). The ring wipe itself is correct (the capture gap holds no
    // audio); the ARMING must survive the turnaround.
    // From the REQUESTED session (docs/DECODER_OWNERSHIP_DESIGN_2026_12_08.md), at call time. Several
    // resets before one boundary compose as the AND: a reset that does not preserve clears the wait
    // (just below), and a later preserving one reads the cleared flag.
    const bool preserve_anchor_wait =
        req_connected_ && protocol::isOFDMMode(req_mode_) &&
        sync_controller_.expect_full_ofdm_anchor_;

    sync_controller_.ring_.write_pos_ = 0;
    sync_controller_.ring_.correlation_pos_ = 0;
    sync_controller_.ring_.total_fed_ = 0;
    noise_floor_history_.clear();  // keyed by the old epoch's positions
    // Absolute positions restart with total_fed_: a load-shed protection from the previous epoch
    // would hold the shed until the new count reached its old position (BUG-LOADSHED-SKIPS-
    // DESCRIPTOR-GROUP's hold must never outlive its ring epoch).
    sync_controller_.shed_protect_valid_ = false;
    sync_controller_.shed_protect_until_abs_ = 0;
    overflow_events_ = 0;
    sync_controller_.requestRejectStreakClear();  // the decode thread's: posted
    sync_controller_.expect_full_ofdm_anchor_ = preserve_anchor_wait;
    if (preserve_anchor_wait) {
        LOG_MODEM(INFO,
                  "[%s] ANCHOR-WAIT preserved across reset (connected-OFDM turnaround)",
                  log_prefix_.c_str());
    }
    // The frame-arrival (warm-sync) state is the decode thread's, read outside M: the owner's half
    // (resetDecodeOwnedLocked -> clearEpochPositionsLocked) resets it at its boundary.
    // The per-frame truncation-hold episode key is a ring position and must be
    // cleared with the ring (sync_position_ = 0 above would otherwise collide with
    // a stale key of 1).
    // The other ring-position episode keys too (the same collision).
    deferActiveBurstDescriptorGeometryResetLocked();
    burst_air_end_provisional_.store(false, std::memory_order_relaxed);
    provisional_burst_anchor_abs_.store(0, std::memory_order_relaxed);
    provisional_burst_anchor_full_chirp_.store(false, std::memory_order_relaxed);
    burst_air_end_abs_.store(0, std::memory_order_relaxed);
    position_turn_end_abs_.store(0, std::memory_order_relaxed);
    // total_fed_ was rewound above, so every absolute-sample backstop identity
    // must rewind with it. An inert stale timestamp is also cleared: a lifecycle
    // reset establishes one self-contained receive epoch, not just an unarmed bit.
    external_anchor_valid_ = false;  // its absolute position belongs to the rewound clock
    new_data_available_ = false;
    sync_controller_.ring_.search_floor_abs_ = 0;
    sync_controller_.ring_.search_floor_abs_valid_ = false;
    pending_cursor_ = true;
    pending_cursor_abs_ = 0;  // the new epoch's start
    pending_floor_valid_ = false;

    std::fill(sync_controller_.ring_.buffer_.begin(), sync_controller_.ring_.buffer_.end(), 0.0f);
    // BUG-DECODER-RESET-MID-DECODE: the decode thread runs waveform_ calls WITHOUT this mutex
    // (it guards the ring, not the waveform), so resetting the waveform in place from another
    // thread clears its buffers under a running process(): ultra_tnc SIGBUS in
    // MultiCarrierDPSKDemodulator::processGotChirp (memmove) when a disconnect's reset met an
    // in-flight MC-DPSK first-frame retry. Off the decode thread, the decode thread
    // applies it at the top of its next iteration (processBuffer), where no waveform call is in
    // flight; on it, at once.
    if (waveform_) {
        if (ownerContextLocked()) {
            waveform_->reset();
        } else {
            waveform_reset_pending_ = true;
        }
    }
    last_anchor_abs_.store(0, std::memory_order_relaxed);
    // §5: the physical-SNR distribution is per-session — a new QSO (or channel
    // change) must not average against the previous channel's samples. Gated
    // on reset_doppler_coherence (the session-vs-echo discriminator, see
    // below): ModemEngine::clearRxBuffer calls reset(false) inside a session
    // (before 2026-12-10 at every turnaround), and wiping the ring there would
    // reduce the "session" distribution to one round's samples.
    if (reset_doppler_coherence) {
        last_physical_snr_valid_.store(false);
        last_physical_snr_db_.store(0.0f);
        {
            std::lock_guard<std::mutex> lk(physical_ring_mutex_);
            physical_ring_count_ = 0;
        }
        // A connection reset ends the call (BUG-STICKY-NARROWBAND-DETECTION). Not
        // ModemEngine::clearRxBuffer's reset(false), which runs inside a call.
        endCallBandwidthLocked();
    }

    {
        std::lock_guard<std::mutex> qlock(queue_mutex_);
        while (!frame_queue_.empty()) frame_queue_.pop();
    }

    {
        std::lock_guard<std::mutex> slock(stats_mutex_);
        stats_ = DecoderStats{};
    }

    last_ofdm_broadband_snr_db_valid_.store(false);
    last_ofdm_broadband_snr_db_.store(0.0f);
    last_evm_snr_db_valid_.store(false);
    last_evm_snr_db_.store(0.0f);
    // BUG-ANCHOR-CFO-KILL: reset() (same stored value as store(0.0f)) also clears
    // the pilot-refined mark, so the first anchor after a decoder reset keeps cold
    // chirp trust.
    cfo_tracker_.reset();
    tone_ack_offset_reset_requested_.store(true, std::memory_order_release);  // feeder applies
    last_fading_index_.store(0.0f);
    last_fading_index_valid_.store(false);
    last_fading_components_valid_.store(false);
    // Doppler-coherence disc: SLOW per-connection channel-state estimator (needs ~31 per-frame
    // |H|^2 snapshots to validate). It MUST survive ModemEngine::clearRxBuffer's reset (before
    // 2026-12-10 it ran before every half-duplex turnaround) — otherwise its snapshot pool
    // is wiped every ~5-frame group and it NEVER reaches the 8-snapshot/24-reading minimum (the
    // bug that left the discriminator dead on every half-duplex transfer, task #55). Only a true
    // connection/mode reset clears it; clearRxBuffer passes reset_doppler_coherence=false.
    if (reset_doppler_coherence) {
        // The link's static response belongs to this connection (INV-OFDM-FADING-INDEX-001);
        // the decode thread clears the profile at its next use.
        fading_profile_reset_requested_.store(true, std::memory_order_release);
        last_doppler_coherence_score_.store(0.0f);
        last_doppler_hz_.store(0.0f);
        last_doppler_coherence_valid_.store(false);
    }

    // The decode-owned half: posted, applied by the owner at its boundary (at once in owner context).
    pending_decode_reset_ = true;
    pending_decode_reset_doppler_ = pending_decode_reset_doppler_ || reset_doppler_coherence;
    if (ownerContextLocked()) {
        resetDecodeOwnedLocked(pending_decode_reset_doppler_);
        pending_decode_reset_ = false;
        pending_decode_reset_doppler_ = false;
    }
}

void StreamingDecoder::applyPendingCursorLocked() {
    if (!pending_cursor_) return;
    pending_cursor_ = false;
    auto& ring = sync_controller_.ring_;
    ring.correlation_pos_ = ring.absoluteToRingLocked(pending_cursor_abs_);
    if (pending_floor_valid_) {
        ring.setSearchFloorLocked(pending_cursor_abs_);
    } else {
        ring.search_floor_abs_ = 0;
        ring.search_floor_abs_valid_ = false;
    }
}

void StreamingDecoder::clearEpochPositionsLocked(bool clear_last_anchor) {
    burst_air_end_provisional_.store(false, std::memory_order_relaxed);
    provisional_burst_anchor_abs_.store(0, std::memory_order_relaxed);
    provisional_burst_anchor_full_chirp_.store(false, std::memory_order_relaxed);
    burst_air_end_abs_.store(0, std::memory_order_relaxed);
    position_turn_end_abs_.store(0, std::memory_order_relaxed);
    if (clear_last_anchor) last_anchor_abs_.store(0, std::memory_order_relaxed);
    resetFrameArrivalTrackingLocked();
}

// On the owner, under M: reset()'s decode-owned state (docs/DECODER_OWNERSHIP_DESIGN_2026_12_08.md).
void StreamingDecoder::resetDecodeOwnedLocked(bool reset_doppler_coherence) {
    clearEpochPositionsLocked(/*clear_last_anchor=*/true);
    sync_position_ = 0;
    deferred_future_sync_ = {};
    pending_handshake_mcdpsk_connect_ = {};
    sync_correlation_ = 0.0f;
    sync_chirp_cfo_hz_ = 0.0f;
    sync_cfo_step_hypothesis_hz_ = std::numeric_limits<float>::quiet_NaN();
    mc_burst_step_cfo_hz_ = std::numeric_limits<float>::quiet_NaN();
    mc_step_tried_sync_abs_ = SIZE_MAX;
    mc_step_tried_rungs_ = 0;
    sync_from_warm_timed_window_ = false;
    state_ = DecoderState::SEARCHING;
    pending_total_cw_ = 0;
    mc_handshake_fast_stage_ = false;
    mc_handshake_fast_frame_.clear();
    burst_logical_index_ = -1;
    truncation_hold_sync_pos_ = 0;
    mc_stage_sync_pos_ = 0;
    truncation_hold_frame_len_ = 0;
    burst_soft_buffer_.clear();
    burst_predecoded_.clear();
    descriptor_group_size_locked_ = false;  // group ended/aborted — cfg writes may apply again
    burst_metric_templates_.clear();
    last_group_evm_snr_frames_.clear();
    last_group_frame_carriers_.clear();
    last_group_temporal_cv_frames_.clear();
    last_group_channel_snr_frames_.clear();
    last_group_fading_evidence_frames_.clear();
    last_group_evm_carrier_counts_.clear();
    burst_arm_provenance_ = BurstArmProvenance::NONE;
    burst_substantive_members_ = 0;
    burst_unproven_start_abs_ = 0;
    anchored_burst_backstop_armed_ = false;
    anchored_burst_backstop_arm_abs_ = 0;
    anchored_burst_payload_seen_ = false;
    burst_data_start_abs_ = 0;
    mc_mfsk_lookahead_pending_ = false;
    delivered_group_lo_abs_ = 0;
    delivered_group_hi_abs_ = 0;
    constellation_cache_.clear();
    constellation_cache_time_ = std::chrono::steady_clock::time_point{};
    constellation_mod_cache_valid_ = false;
    last_decoded_sync_pos_ = SIZE_MAX;
    cfo_walk_frame_abs_ = std::numeric_limits<size_t>::max();
    if (reset_doppler_coherence) {
        doppler_coherence_.reset();
    }
}

void StreamingDecoder::endCallBandwidth() {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    endCallBandwidthLocked();
}

void StreamingDecoder::endCallBandwidthLocked() {
    detected_bandwidth_.store(BandwidthMode::WIDE, std::memory_order_release);
    if (req_mode_ != protocol::WaveformMode::MC_DPSK || req_connected_ ||
        !isNarrowbandMcDpsk(requestedWaveformLocked())) {
        return;
    }
    // The idle waveform back to wideband: requested, applied by the owner (its search may be
    // running inside the current one).
    installRequestedWaveformLocked(makeWidebandMcDpskWaveform());
    if (ownerContextLocked()) applyPendingModeLocked();
    LOG_MODEM(INFO, "[%s] Call ended: idle receiver back on the wideband MC-DPSK waveform",
              log_prefix_.c_str());
}

void StreamingDecoder::noteExternalChirpAnchor(size_t samples_ago) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    const size_t total = sync_controller_.ring_.total_fed_;
    if (samples_ago > total) return;
    external_anchor_abs_ = total - samples_ago;
    external_anchor_valid_ = true;
}

void StreamingDecoder::stop() {
    shutdown_.store(true);
    sync_controller_.ring_.data_cv_.notify_all();
}

} // namespace gui
} // namespace ultra
