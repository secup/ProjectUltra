#pragma once

// SyncController — the OFDM sync STATE and the policy decisions over it: the audio ring and its
// search cursor / floor, the warm-sync timing prediction (confidence, misses, the derived
// WarmSyncPhase), the anchor expectations, the light-sync acceptance rule (acceptLightSyncCandidate),
// the search-window plan (acquireSearchWindow, incl. the real-time load-shed) and the group-start
// detector calls (detectStructureAnchor / detectFullAnchorFallback / detectConnectedLightSync).
// It does NOT own the DSP detectors (IWaveform::detectSync / detectDataSync / detectFrameStructure,
// chirp_sync - it calls them) nor the demod + LDPC decode: StreamingDecoder::searchForSync drives it
// and reports frame arrivals back (noteFrameArrival*, seedArrivalAfterDelay, noteGroupDelivered).
// Design history: docs/SYNC_ACQUISITION_FIX_PLAN_2026_05_31.md §7, docs/SYNC_SUBSYSTEM_AUDIT_2026_05_29.md
// §9 (the single-entry detect()/reportFrameOutcome() dispatch planned there was never wired and was
// deleted 2026-12-04).

#include "waveform/waveform_interface.hpp"   // IWaveform, SyncResult, SampleSpan
#include "protocol/frame_v2.hpp"             // protocol::WaveformMode
#include "sync/frame_arrival_policy.hpp"     // WarmSyncPhase + warm-sync timing helpers
#include "sync/signal_policy.hpp"            // LightSyncThresholds + light-sync acceptance
#include "sync/sync_ring_buffer.hpp"         // SyncRingBuffer — the owned audio ring

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ultra {
namespace sync {

// The connected-data ("light LTS") acceptance verdict for one detect tick.
// Returned by acceptLightSyncCandidate(): folds signal_policy::evaluateLightSyncCandidate,
// the ULTRA_S16_WARM_HANDOFF warm-override, and the WARM position-gating into one decision.
// When position_gated, the decoder maps position_gate_abs → sync_result.start_sample
// (= position_gate_abs - search_start), applies position_gate_cfo, and zeroes correlation.
struct LightSyncAcceptance {
    bool   found = false;             // accept this candidate as a frame start
    bool   position_gated = false;    // WARM position-gating fired (light-LTS corr at noise)
    size_t position_gate_abs = 0;     // absolute sample to process at (when position_gated)
    float  position_gate_cfo = 0.0f;  // known CFO to apply at the gated position
};

// The extracted search window for one searchForSync tick. Produced by
// acquireSearchWindow() from the controller-owned ring: the slice of audio the decoder then runs
// detectors over, plus the warm-window geometry. ready=false ⇒ no search this tick (the caller
// returns); the ring-state side effects (correlation_pos_ advance, noise_floor_/search_floor_
// updates) already happened inside the call.
struct SearchWindowResult {
    bool   ready = false;
    std::vector<float> search_buffer;
    size_t search_start = 0;
    // Absolute identity of search_buffer[0], captured under the same ring lock as
    // the copy.  Consumers must not reconstruct this later from the modular index:
    // the audio writer may wrap the ring between the copy and detector completion.
    size_t search_start_abs = 0;
    size_t min_search = 0;
    bool   used_warm_timed_window = false;
    bool   used_warm_narrow_window = false;
    size_t warm_narrow_end_abs = 0;
    size_t warm_narrow_candidate_span_samples = 0;
    // Samples at the START of search_buffer that lie before the post-frame search floor
    // (the kChirpCfoPeakLeadSamples lead of a chirp search). LTS-type detectors must skip them.
    size_t pre_floor_lead_samples = 0;
};

// The full-anchor fallback verdict. When a connected full-chirp re-anchor search
// misses the descriptor chirp, the controller tries a light-LTS DATA fallback; this reports whether
// that accepted (found) and whether it was the fallback path (used_full_anchor_fallback, which the
// decoder surfaces as sync_from_full_anchor_fallback_). On found, sync_result is overwritten with the
// fallback result; the decoder fires its data_sync_accepted_callback_.
struct FullAnchorFallbackResult {
    bool found = false;
    bool used_full_anchor_fallback = false;
};

class SyncController {
public:
    // The controller OWNS the shared audio ring. Sized at construction from the decoder's
    // buffer capacity (StreamingDecoder forwards its ctor arg as sync_controller_(capacity)); the
    // default keeps standalone/test construction (`SyncController sc;`) at the production 50 s buffer.
    explicit SyncController(size_t ring_capacity = SyncRingBuffer::kDefaultBufferSamples)
        : ring_(ring_capacity) {}

    // Reset the sync state to COLD (tests; StreamingDecoder resets the fields it owns itself).
    void reset();

    // A burst group was DELIVERED as a unit (descriptor acquired + all frames demodulated — i.e.
    // warm sync WORKED — even if LDPC then failed the DATA and ARQ resends). Refreshes warm-sync to
    // HEALTHY (force WARM: misses=0 + active, confidence >=0.5). A clean group may honor its decoded
    // descriptor's NEXT_LIGHT announcement; a group requiring retransmission must instead arm a full
    // descriptor search because reactive resends are always full and the old announcement is stale.
    // The single writer of these four warm-sync-prediction fields.
    void noteGroupDelivered(uint32_t group_seq, bool retransmission_required);

    // --- arrival-tracking transition logic ---
    // These own the warm-sync phase machine + cadence prediction + confidence.
    // Callers hold StreamingDecoder::buffer_mutex_ (the *Locked convention); these do not lock.
    //   resetFrameArrivalTracking : connection/mode reset → COLD, clears prediction + memory.
    //   noteFrameArrivalSuccess   : a frame decoded at (start,end) → advance prediction, WARM.
    //   noteFrameArrivalSyncMiss  : a predicted frame missed → decay confidence, escalate phase.
    void resetFrameArrivalTracking();
    // The group a just-decoded descriptor declared starts at the cursor: never load-shed the search
    // past until_abs (its anchor span). Caller holds ring_.buffer_mutex_.
    void protectFromLoadShedUntilLocked(size_t until_abs) {
        shed_protect_valid_ = true;
        shed_protect_until_abs_ = until_abs;
    }
    void noteFrameArrivalSuccess(size_t frame_start_abs, size_t frame_end_abs);
    void noteFrameArrivalSyncMiss();

    // Seed the WARM cadence from a known local-TX turnaround (the predicted next frame
    // arrives `delay_samples` after `total_fed_abs`) — used when this station's own TX
    // tells us when the peer's reply group will land. Sibling to the noteFrameArrival*
    // trio; the connected_/OFDM_CHIRP guard + lock stay in the decoder forwarder
    // (StreamingDecoder::seedExpectedFrameArrivalAfterSamples).
    void seedArrivalAfterDelay(size_t total_fed_abs, size_t delay_samples, float confidence);

    // The connected-data light-LTS acceptance decision (called from
    // StreamingDecoder::searchForSync). Folds signal_policy::evaluateLightSyncCandidate, the
    // coherent warm-override, and the WARM position-gating into one verdict, and
    // updates the owned sync_reject_streak_. The decoder still runs the detector and builds the
    // search buffer; it hands the candidate (detector_found, correlation) + window geometry
    // (search_start, search_window_len) here, then applies the returned position gate to
    // sync_result. `connected`/`is_coherent` mirror the decoder's connected_ / coherent-data flag.
    LightSyncAcceptance acceptLightSyncCandidate(
        bool detector_found, float correlation, bool is_coherent, bool connected,
        float known_cfo, size_t search_start_abs, size_t search_window_len,
        const signal_policy::LightSyncThresholds& thresholds);

    // The warm-window PLANNING decision (for StreamingDecoder::searchForSync). Computes the expected search anchor from the owned
    // warm-sync state and calls frame_arrival_policy::planWarmSearchWindow — returning the
    // window plan the decoder acts on (wait / activate / build buffer). The decoder still
    // owns the ring buffer: it derives oldest_abs / correlation_abs and does the actual
    // extraction. Caller holds StreamingDecoder::buffer_mutex_ (reads the same warm-sync
    // fields the noteFrameArrival* trio writes under that lock); this does not lock.
    frame_arrival_policy::WarmSearchWindowPlan planWarmSearch(
        bool use_light_search, size_t total_fed, size_t oldest_abs,
        bool search_floor_valid, size_t search_floor_abs, size_t correlation_abs,
        size_t symbol_samples, size_t correlation_step);

    // The lock-held search-window PRODUCTION (for StreamingDecoder::searchForSync). Locks the owned ring, runs planWarmSearch + the RMS gate +
    // the post-frame search-floor logic, advances correlation_pos_, and extracts the next slice the
    // decoder runs detectors over. Returns SearchWindowResult{ready=false} for the wait/skip ticks
    // (the ring side effects already applied). The decoder passes the inputs it derives from the
    // waveform/connection: use_light_search / connected_data_preamble / disconnected_mc_dpsk, the
    // initial min_search, data_symbol_samples, and the step/threshold constants. This LOCKS
    // ring_.buffer_mutex_ internally (unlike the *Locked helpers).
    SearchWindowResult acquireSearchWindow(
        bool use_light_search, bool connected_data_preamble, bool disconnected_mc_dpsk,
        size_t min_search, size_t data_symbol_samples,
        size_t correlation_step, float corr_noise_threshold);

    // The connected-data light-LTS DETECTION + acceptance + light-reject re-anchor escalation
    // (the `if (use_light_search)` branch of searchForSync). Runs the
    // passed waveform's detectDataSync, applies acceptLightSyncCandidate's verdict + the WARM
    // position-gate to sync_result, and — on a sustained reject streak — arms the full-chirp
    // re-anchor (owns expect_full_ofdm_anchor_ / sync_reject_streak_). The waveform is PASSED (the
    // decoder's current one — the controller's own member could be stale across dual-listen swaps).
    // Returns found; the decoder fires its data_sync_accepted_callback_ when found.
    // search_start_abs: the window's first sample on the ABSOLUTE sample clock (the position gate
    // compares it with next_expected_frame_sample_, which is absolute).
    bool detectConnectedLightSync(
        IWaveform* waveform, const float* search_data, size_t search_len, size_t search_start_abs,
        bool is_coherent, bool connected, protocol::WaveformMode mode,
        const signal_policy::LightSyncThresholds& thresholds, float corr_detect_threshold,
        float known_cfo, SyncResult& sync_result);

    // The connected full-anchor light-LTS fallback (the `if (!found && use_full_ofdm_anchor_search)`
    // block of searchForSync's else branch). Runs after
    // a full-chirp re-anchor detectSync miss: tries detectDataSync, evaluates it with the control
    // (non-coherent) threshold, updates the owned sync_reject_streak_, and accepts a weak DATA sync
    // so real control frames in fading aren't rejected before the robust decoder sees them. The
    // waveform is PASSED; sync_result carries the failed-chirp correlation in (for the sync-failure
    // trace) and the accepted fallback out. The decoder fires its callback when found.
    // Search-window geometry (acquireSearchWindow): once the RMS presence probe at the cursor
    // passes, the extracted window starts kSearchBacktrackSamples BEFORE the cursor.
    static constexpr size_t kSearchBacktrackSamples = 9600;
    static constexpr size_t kRmsProbeSamples = 1000;
    // How far BEFORE the search floor a connected chirp/structure search may start: the dual
    // chirp's up-peak precedes the chirp start by kappa * CFO samples (kappa = fs / chirp_rate
    // = 48000 / 4800 = 10 samples per Hz) and ChirpSync accepts |CFO| <= 100 Hz -> 1000 samples.
    static constexpr size_t kChirpCfoPeakLeadSamples = 10 * 100;

    // Window for the connected group-start STRUCTURE search (ULTRA_BURST_ACQ=structure). The
    // first pass whose RMS probe sees a frame has the cursor in (x - probe, x - probe + step]
    // for a frame starting at x, so the frame can begin up to backtrack + probe samples into
    // the extracted window; the window must still hold the detector's whole template span
    // after that. (The next pass, one step later, then also holds it: two chances per frame.)
    static size_t structureSearchWindowSamples(size_t structure_span_samples) {
        return structure_span_samples + kSearchBacktrackSamples + kRmsProbeSamples;
    }

    // Connected group-start acquisition by frame STRUCTURE (no chirp): see
    // IWaveform::detectFrameStructure. Honours the half-duplex ACK-listen suppression.
    FullAnchorFallbackResult detectStructureAnchor(
        IWaveform* waveform, const float* search_data, size_t search_len, bool connected,
        float known_cfo, double false_alarm_budget, SyncResult& sync_result);

    FullAnchorFallbackResult detectFullAnchorFallback(
        IWaveform* waveform, const float* search_data, size_t search_len, size_t search_start,
        size_t min_search, bool is_narrowband, bool connected, float corr_detect_threshold,
        float known_cfo, SyncResult& sync_result);

    void setLogPrefix(const std::string& prefix) { log_prefix_ = prefix; }

    // The 4-state WarmSyncPhase is a PURE FUNCTION of (warm_sync_active_, consecutive_sync_misses_):
    // active is cleared exactly when misses hits kWarmSyncMissesBeforeRecovery, so no stored phase
    // can drift from the miss counter (test_sync_controller_phase): WARM ⟺ active &&
    // misses<kWarmSyncMissesBeforeDegraded; DEGRADED wide-window ⟺ misses>=that; RECOVERY ⟺ !active &&
    // misses>=kWarmSyncMissesBeforeRecovery.
    frame_arrival_policy::WarmSyncPhase derivePhase() const {
        if (!warm_sync_active_) {
            return consecutive_sync_misses_ >= frame_arrival_policy::kWarmSyncMissesBeforeRecovery
                       ? frame_arrival_policy::WarmSyncPhase::RECOVERY
                       : frame_arrival_policy::WarmSyncPhase::COLD;
        }
        if (consecutive_sync_misses_ >= frame_arrival_policy::kWarmSyncMissesBeforeRecovery)
            return frame_arrival_policy::WarmSyncPhase::RECOVERY;
        if (consecutive_sync_misses_ >= frame_arrival_policy::kWarmSyncMissesBeforeDegraded)
            return frame_arrival_policy::WarmSyncPhase::DEGRADED;
        return frame_arrival_policy::WarmSyncPhase::WARM;
    }

    // --- accessors for the decoder-side orchestration ---------------------------

    // Last-frame arrival memory (read-only; written only by noteFrameArrival* / seedArrivalAfterDelay
    // / resetFrameArrivalTracking). Accessors let the decoder build its FrameArrivalSnapshot and log
    // without touching the private fields.
    bool    lastFrameArrivalValid() const { return last_frame_arrival_valid_; }
    size_t  lastFrameStartSample() const { return last_frame_start_sample_; }
    size_t  lastFrameEndSample() const { return last_frame_end_sample_; }
    bool    lastFrameArrivalErrorValid() const { return last_frame_arrival_error_valid_; }
    int64_t lastFrameArrivalErrorSamples() const { return last_frame_arrival_error_samples_; }

    // Warm-sync prediction state (PRIVATE — the decoder reads
    // them via these getters for diagnostics/snapshot, and mutates them only through the controller's
    // methods: noteGroupDelivered (force-WARM refresh), noteFrameArrival* (the cadence machine), and
    // clearRejectStreak (clear the COLD/RE_ACQUIRE light-sync reject counter on a fresh lock/reset)).
    uint64_t syncRejectStreak() const { return sync_reject_streak_; }
    int      consecutiveSyncMisses() const { return consecutive_sync_misses_; }
    float    frameArrivalConfidence() const { return frame_arrival_confidence_; }
    bool     warmSyncActive() const { return warm_sync_active_; }
    void     clearRejectStreak() { sync_reject_streak_ = 0; }

    // ACK-LISTEN tone-lock guard.
    // While the sender's tone-burst ACK monitor is armed, the ONLY signal the peer can
    // emit is the 4-FSK tone ACK (half-duplex: it is the peer's ACK turn). The tone's
    // periodic segments (carrier lead-in + repeated FSK symbols) score ~0.9+ on the
    // Schmidl-Cox metric while the LTS matched filter stays ~0.1 (sc-high/mf-low), so
    // the warm DATA-sync detectors false-lock on the peer's ACK, decode garbage, and
    // the ensuing re-search races the tone monitor for the same samples — the measured
    // cause of missed ACKs / RTO spirals (not self-echo: OTASim excludes self-audio and
    // rig capture is stopped during TX).
    // While set, BOTH warm data-sync acceptance paths (detectConnectedLightSync,
    // detectFullAnchorFallback) return not-found unconditionally — a threshold cannot
    // gate this (the tone scores 0.94, above every decayed threshold). The full
    // dual-chirp path (detectSync) stays live: a tone cannot fake an up+down chirp
    // pair at the exact 28800-sample gap, so a real full-anchor control frame (e.g. a
    // MODE_CHANGE_ACK) is still acquired during the window. Not-found leaves
    // reject streaks / light-reject escalation untouched (a suppressed window is not
    // acquisition failure evidence). Set per search pass by the decoder from
    // (knob && connected && monitor.isArmed()); auto-clears when the ACK decodes
    // (monitor disarm) or the window expires — it can never wedge the search.
    void setAckListenSuppressDataSync(bool v) {
        if (v != ack_listen_suppress_data_sync_) ack_listen_suppress_logged_ = false;
        ack_listen_suppress_data_sync_ = v;
    }
    bool ackListenSuppressDataSync() const { return ack_listen_suppress_data_sync_; }

    // --- PUBLIC state the decoder-side orchestration reads/writes as `sync_controller_.<name>` ---
    // Candidates for privatization once detect()/reportFrameOutcome() own the search loop.
    //
    // The shared 48 kHz audio ring (producer = StreamingDecoder::feedAudio, consumers =
    // searchForSync + the decode path); the decoder reaches buffer/cursors/floor/helpers as
    // sync_controller_.ring_.X. Constructed first (the ctor sizes it from capacity).
    SyncRingBuffer ring_;

    size_t   next_expected_frame_sample_ = 0;        // predicted next-frame absolute sample
    bool     next_expected_frame_sample_valid_ = false;
    bool     expect_full_ofdm_anchor_ = false;       // force a full chirp on the next anchor
    // The last descriptor ANNOUNCED a full chirp+LTS for its data group (BURST_FLAG_CURRENT_GROUP_
    // FULL_ANCHOR: a resend or a mode switch): the chirp is known to be on the air, so a 500 Hz
    // receiver searches for it rather than run the structure detector (StreamingDecoder::
    // searchForSync). Cleared on the next accepted sync.
    bool     announced_chirp_anchor_ = false;
    // BUG-DECODE-BACKLOG load-shed applies ONLY to real-time audio (GUI/rig/
    // OTASim). Batch decode (tests, file tools) legitimately feeds faster than
    // real time and must never shed. Default OFF; the production engine opts in.
    bool     real_time_audio_ = false;
    // A decoded descriptor fixes where its group starts: the search resumes there, and the LOAD-SHED
    // below must not skip the group's anchor span even when the descriptor was decoded late and the
    // cursor sits far behind live (BUG-LOADSHED-SKIPS-DESCRIPTOR-GROUP). Set under the ring lock by
    // protectFromLoadShedUntilLocked; cleared once the cursor passes it, and by StreamingDecoder::reset
    // (which restarts the absolute count) and SyncController::reset.
    bool     shed_protect_valid_ = false;
    size_t   shed_protect_until_abs_ = 0;
                                                     // (expect_full_ofdm_anchor_ is toggled by the burst decode path)
    // Anchor-skip: the LAST decoded BURST_HEADER's BURST_FLAG_NEXT_LIGHT_ANCHOR — the sender's
    // announcement that the NEXT group's descriptor is light (chirp-less). Set by the decoder at
    // BURST_HEADER parse (setNextGroupLightAnchor); read in noteGroupDelivered to arm the right
    // search type for the next group (full-search chirp groups, light-search skip groups — no
    // grinding). Default false → expect full chirp (safe; also the K=1 / dropped-descriptor case).
    bool     next_group_light_anchor_ = false;
    void     setNextGroupLightAnchor(bool light) { next_group_light_anchor_ = light; }

    // The warm-sync phase is DERIVED on demand (derivePhase()), never stored. The CFO acquisition
    // state lives in the decoder's sync::CFOTracker: the detect* methods take the known CFO as a
    // param; the chirp seed + pilot feedback store route through CFOTracker.

    // Burst z-state: the transfer's declared LDPC-lifting descriptor. Latch
    // PERSISTS across the transfer (a fade-lost descriptor still decodes at the
    // declared z); reset() → COLD clears it.
    bool have_burst_descriptor_ = false;
    protocol::v2::ControlFrame::BurstHeaderInfo last_burst_descriptor_{};

private:
    // Warm-sync prediction state (the decoder reads them via syncRejectStreak()/consecutiveSyncMisses()/frameArrivalConfidence()/warmSyncActive(),
    // and mutates them only through noteGroupDelivered / the noteFrameArrival* cadence machine /
    // clearRejectStreak). The controller's own methods + derivePhase() use them directly.
    uint64_t sync_reject_streak_ = 0;        // consecutive COLD/RE_ACQUIRE light-sync rejects
    float    frame_arrival_confidence_ = 0.0f;
    int      consecutive_sync_misses_ = 0;
    bool     warm_sync_active_ = false;      // in the warm (locked+predicting) regime

    // ACK-LISTEN tone-lock guard state (see setAckListenSuppressDataSync above).
    bool ack_listen_suppress_data_sync_ = false;
    bool ack_listen_suppress_logged_ = false;    // once-per-window log throttle

    // Last-frame arrival memory (written only by noteFrameArrival* / seedArrivalAfterDelay /
    // resetFrameArrivalTracking; read by the decoder via the lastFrame* accessors).
    bool     last_frame_arrival_valid_ = false;
    size_t   last_frame_start_sample_ = 0;
    size_t   last_frame_end_sample_ = 0;
    bool     last_frame_arrival_error_valid_ = false;
    int64_t  last_frame_arrival_error_samples_ = 0;

    // Log prefix mirrored from StreamingDecoder (e.g. "[BRAVO]") so warm-sync log lines keep
    // their station tag now that the transition logic emits them from here.
    std::string log_prefix_ = "StreamingDecoder";
};

}  // namespace sync
}  // namespace ultra
