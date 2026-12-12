// StreamingDecoder module

#include "phy/core/snr_scale.hpp"
#include "streaming_decoder.hpp"
#include "sync/acquisition_mode.hpp"
#include "streaming_decode_internal.hpp"  // FrameSampleRequirement
#include "streaming_decode_policy.hpp"
#include "sync/chirp_phantom.hpp"          // chirp phantom bound
#include "sync/light_sync_policy.hpp"      // light-LTS thresholds
#include "sync/lts_pair_noise_law.hpp"     // the connected search's false-lock budget
#include "sync/training_start_policy.hpp"  // classifyDetectedTrainingStart
#include "waveform/mc_dpsk_waveform.hpp"
#include "waveform/ofdm_chirp_waveform.hpp"
#include "ultra/in_band.hpp"
#include "ultra/logging.hpp"
#include "protocol/connection_policy.hpp"  // kCoherence{Good,Moderate}Threshold (single source of truth)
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

// Search buffer sizes (planSyncSearch):
// - the full dual-chirp anchor search (connected): 120000 samples, the largest window a dual chirp
//   is searched in (the other chirp searches take preamble + 65000, at most this);
// - light LTS (connected): LIGHT_SEARCH_SIZE unless the warm cadence plan sizes the window; it is
//   also the wide reference of signal_policy::lightSyncThresholds (the warm floor applies to a
//   window narrower than it; the ratio is logged).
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

size_t StreamingDecoder::chirpCfoPeakLeadSamples() const {
    constexpr double kFs = 48000.0;
    if (const auto* ofdm = dynamic_cast<const OFDMChirpWaveform*>(waveform_.get())) {
        const auto& c = ofdm->getConfig();
        return sync::chirpCfoPeakLeadSamples(c.chirp_f_start, c.chirp_f_end, c.chirp_duration_ms,
                                             c.sample_rate > 0 ? double(c.sample_rate) : kFs);
    }
    if (const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get())) {
        const auto& c = mc->getConfig();
        return sync::chirpCfoPeakLeadSamples(c.chirp_f_start, c.chirp_f_end, c.chirp_duration_ms,
                                             c.sample_rate > 0 ? double(c.sample_rate) : kFs);
    }
    return sync::SyncController::kWidebandChirpCfoPeakLeadSamples;
}

float StreamingDecoder::chirpPhantomBoundHz() const {
    if (const auto* ofdm = dynamic_cast<const OFDMChirpWaveform*>(waveform_.get())) {
        return static_cast<float>(
            sync::chirpPhantomBoundHz(OFDMChirpWaveform::chirpConfigFor(ofdm->getConfig())));
    }
    if (const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get())) {
        return static_cast<float>(sync::chirpPhantomBoundHz(mc->getConfig().getChirpConfig()));
    }
    return sync::widebandChirpPhantomBoundHz();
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
        {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            commitSyncLocked(ctx);
        }
        // The dual-listen chirp hint goes to the other decoder after this decoder's ring lock is
        // released (INV-RX-LOCK-ORDER-001): the other takes its own ring lock, and with this one
        // held the two decoders - running the same code - took the two locks in opposite orders, a
        // latent deadlock that would freeze the audio feed (feedAudio waits on this ring); and this
        // decoder's feed waited on the other's ring for every hint. The hint's age was read with
        // the lock held; the other decoder's window absorbs the feed skew (kHintLead).
        if (pending_chirp_hint_samples_ago_.has_value()) {
            const size_t samples_ago = *pending_chirp_hint_samples_ago_;
            pending_chirp_hint_samples_ago_.reset();
            if (chirp_lock_callback_) chirp_lock_callback_(samples_ago);
        }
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
    //  - light LTS: LIGHT_SEARCH_SIZE, unless the warm cadence plan sizes it
    //    (SyncController::acquireSearchWindow).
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
        constexpr size_t kHintLead =
            kHintChirpSpan + sync::SyncController::kSearchBacktrackSamples;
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
            CORRELATION_STEP, chirpCfoPeakLeadSamples());
        if (!win.ready) return false;
        ctx.search_buffer = std::move(win.search_buffer);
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

// The light-LTS acceptance rule for this decoder's window: the grid and the window, never the
// session's rung - the light LTS is the same pair for every rung (its designed cells, never clipped:
// INV-OFDM-LTS-CREST-001), so its score's noise
// law and its value on a real frame do not depend on the constellation (signal_policy::
// lightSyncThresholds; until 2026-12-11 a QPSK/BPSK test here sent 8PSK-64QAM to the deleted
// differential rung's rule, BUG-LIGHT-SYNC-THRESHOLD-BY-MODULATION).
signal_policy::LightSyncThresholds StreamingDecoder::connectedLightSyncThresholds(
    bool warm_window, size_t candidate_span_samples) {
    const bool is_narrowband = (mode_ == protocol::WaveformMode::OFDM_NARROW);
    const size_t light_sync_candidate_window_samples =
        warm_window ? candidate_span_samples : LIGHT_SEARCH_SIZE;
    return signal_policy::lightSyncThresholds(
        is_narrowband, connected_, sync_controller_.syncRejectStreak(),
        warm_window, LIGHT_SEARCH_SIZE, light_sync_candidate_window_samples);
}

// Runs the planned detector on the window: light LTS sync, the frame-structure detector, or the
// dual chirp (with the full-anchor LTS fallback and, idle, the narrowband dual-listen chirp).
void StreamingDecoder::runSyncDetectors(SyncSearchAttempt& ctx) {
    // Search for sync (no lock held - this is the slow part)
    auto search_start_time = std::chrono::steady_clock::now();

    waveform_->reset();

    // When connected, use light sync (LTS training symbols, no chirp) on the warm cadence window.
    const bool is_narrowband = (mode_ == protocol::WaveformMode::OFDM_NARROW);
    const auto light_sync_thresholds = connectedLightSyncThresholds(
        ctx.used_warm_narrow_window, ctx.warm_narrow_candidate_span_samples);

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
            connected_, light_sync_thresholds, CORR_DETECT_THRESHOLD,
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
            // The full-anchor light-LTS fallback (detectDataSync + the cold-window rule + streak
            // update + weak-accept) lives on the controller; the decoder passes its waveform + the
            // search window and fires the data-sync-accepted callback on success.
            // The LTS-type fallback keeps the strict post-frame floor: skip the chirp-only lead
            // (false LTS locks in a decoded frame's tail are what the floor exists to stop).
            auto fb = sync_controller_.detectFullAnchorFallback(
                waveform_.get(), ctx.search_buffer.data() + ctx.pre_floor_lead,
                ctx.search_buffer.size() - ctx.pre_floor_lead, is_narrowband, connected_,
                CORR_DETECT_THRESHOLD, cfo_tracker_.tracked(),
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
// rest of that call rides it), and then the wideband chirp is the other one.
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
            // Uses 1250-1750 Hz chirp, 4 carriers 1289-1711 Hz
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
            // inside the acquisition range. A wideband chirp's sweep crosses 1250-1750 Hz; a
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
        // NARROW reading was never undone, so every later call read narrowband).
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
            // 1e-3 (the gap verdict's, ping_gap_spectral::kFalseAlarmProbability; one-sided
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
// trough with an empty ring). Every dual-chirp lock (the
// CONNECT and every other chirp-anchored frame) contributes one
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
                // at the receiver: a PING (removed 2026-12-10) 2.97 dB pre-lift, 8.97 lifted
                // (exact); a DBPSK
                // CONNECT 4.99 / 8.74 (its training is trimmed by the control clip) and a
                // 16-FSK CONNECT 5.88 / 5.88 read 2.0-2.9 dB under their pre-lift value:
                // the frame type is unknown here, and the error is left on the
                // conservative side.
                double lift = 4.0;  // 6.02 dB, the most a chirp is lifted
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
            pending_chirp_hint_samples_ago_ = age;  // sent after the lock (searchForSync)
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
            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(
                sync_position_ + sync::SyncController::kSearchBacktrackSamples + CORRELATION_STEP);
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
    // idle / MC-DPSK / narrow keep full chirp trust (other arm + the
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
        available = samplesFromSyncLocked();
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

    // What we need: the length the decode slices (frameSampleRequirement, computed once for both),
    // lengthened only by the readiness-only member wait below.
    const FrameSampleRequirement need =
        frameSampleRequirement(protocol::isOFDMMode(mode_), /*at_readiness=*/true);
    auto requirement = need.requirement;
    const size_t full_frame_samples = need.full_frame_samples;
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
    if (sync_from_structure_anchor_ && !need.burst_latched &&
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

} // namespace gui
} // namespace ultra
