#pragma once

#include <atomic>

// SyncController — the OFDM sync STATE and the policy decisions over it: the audio ring and its
// search cursor / floor, the warm-sync timing prediction (confidence, misses, the derived
// WarmSyncPhase), the anchor expectations, the light-sync acceptance rule (acceptLightSyncCandidate),
// the search-window plan (acquireSearchWindow, incl. the real-time load-shed) and the group-start
// detector calls (detectStructureAnchor / detectFullAnchorFallback / detectConnectedLightSync).
// It does NOT own the DSP detectors (IWaveform::detectSync / detectDataSync / detectFrameStructure,
// chirp_sync - it calls them) nor the demod + LDPC decode: StreamingDecoder::searchForSync drives it
// and reports frame arrivals back (noteFrameArrival*, seedArrivalAfterDelay, noteGroupDelivered).
// Design: docs/SYNC_ACQUISITION_FIX_PLAN_2026_05_31.md §7, docs/SYNC_SUBSYSTEM_AUDIT_2026_05_29.md §9.

#include "ultra/log_prefix.hpp"
#include "waveform/waveform_interface.hpp"   // IWaveform, SyncResult, SampleSpan
#include "protocol/frame_v2.hpp"             // protocol::v2::ControlFrame::BurstHeaderInfo
#include "sync/frame_arrival_policy.hpp"     // WarmSyncPhase + warm-sync timing helpers
#include "sync/light_sync_policy.hpp"        // LightSyncThresholds + light-sync acceptance
#include "sync/sync_ring_buffer.hpp"         // SyncRingBuffer — the owned audio ring

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ultra {
namespace sync {

// The connected-data ("light LTS") acceptance verdict for one detect tick.
// Returned by acceptLightSyncCandidate(): folds signal_policy::evaluateLightSyncCandidate and the
// WARM position-gating into one decision.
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
// returns); the ring-state side effects (correlation_pos_ advance, search_floor_
// updates) already happened inside the call.
struct SearchWindowResult {
    bool   ready = false;
    std::vector<float> search_buffer;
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
    // (the chirp CFO peak lead of a chirp search, INV-CHIRP-003). LTS-type detectors must skip them.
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
    // HEALTHY (force WARM: misses=0 + active, confidence >=0.5) and re-arms the descriptor-anchor
    // search for the next group (retransmission_required is logged only).
    // The single writer of these four warm-sync-prediction fields.
    void noteGroupDelivered(uint32_t group_seq, bool retransmission_required);

    // --- arrival-tracking transition logic ---
    // These own the warm-sync phase machine + cadence prediction + confidence.
    // Callers hold ring_.buffer_mutex_ (the *Locked convention); these do not lock.
    //   resetFrameArrivalTracking : connection/mode reset → COLD, clears prediction + memory.
    //   noteFrameArrivalSuccess   : a frame decoded at (start,end) → advance prediction, WARM.
    //   noteFrameArrivalSyncMiss  : a predicted frame missed → decay confidence, escalate phase.
    void resetFrameArrivalTracking();
    // Audio the search must walk, not shed, up to until_abs: the anchor span of the group a
    // just-decoded descriptor declared at the cursor, or the span a failed decode held before the
    // search was handed back inside it (a rewind is not a backlog, BUG-MCDPSK-REWIND-SHED). Extends a
    // protection already set, never shortens it. Caller holds ring_.buffer_mutex_.
    void protectFromLoadShedUntilLocked(size_t until_abs) {
        if (!shed_protect_valid_ || until_abs > shed_protect_until_abs_) {
            shed_protect_until_abs_ = until_abs;
        }
        shed_protect_valid_ = true;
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
    // StreamingDecoder::searchForSync). Folds signal_policy::evaluateLightSyncCandidate and the
    // WARM position-gating into one verdict, and
    // updates the owned sync_reject_streak_. The decoder still runs the detector and builds the
    // search buffer; it hands the candidate (detector_found, correlation) + window geometry
    // (search_start, search_window_len) here, then applies the returned position gate to
    // sync_result. `connected` mirrors the decoder's connected_. No input names the session's
    // rung: the light LTS is the same for every rung (signal_policy::lightSyncThresholds).
    LightSyncAcceptance acceptLightSyncCandidate(
        bool detector_found, float correlation, bool connected,
        float known_cfo, size_t search_start_abs, size_t search_window_len,
        const signal_policy::LightSyncThresholds& thresholds);

    // The warm-window PLANNING decision (called by acquireSearchWindow). Computes the expected
    // search anchor from the owned warm-sync state and calls
    // frame_arrival_policy::planWarmSearchWindow — returning the window plan the caller acts on
    // (wait / activate / build buffer); the caller derives oldest_abs / correlation_abs and does
    // the actual extraction. Caller holds ring_.buffer_mutex_ (reads the same warm-sync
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
    // initial min_search, data_symbol_samples, and the search step. This LOCKS
    // ring_.buffer_mutex_ internally (unlike the *Locked helpers).
    // A light-search pass whose warm cadence window is not due (frame_arrival_policy::
    // cadenceWindowDue) arms the group-start search instead (expect_full_ofdm_anchor_) and returns
    // not ready: the light-LTS detector never scans audio at an unknown position.
    SearchWindowResult acquireSearchWindow(
        bool use_light_search, bool connected_data_preamble, bool disconnected_mc_dpsk,
        size_t min_search, size_t data_symbol_samples,
        size_t correlation_step, size_t chirp_cfo_peak_lead_samples);

    // The connected-data light-LTS DETECTION + acceptance (the `if (use_light_search)` branch of
    // searchForSync), on a due warm cadence window only: acquireSearchWindow arms the group-start
    // search for every other pass (frame_arrival_policy::cadenceWindowDue). Runs the passed
    // waveform's detectDataSync and applies acceptLightSyncCandidate's verdict + the WARM
    // position-gate to sync_result (owns sync_reject_streak_). The waveform is PASSED (the
    // decoder's current one — the controller's own member could be stale across dual-listen swaps).
    // Returns found; the decoder fires its data_sync_accepted_callback_ when found.
    // search_start_abs: the window's first sample on the ABSOLUTE sample clock (the position gate
    // compares it with next_expected_frame_sample_, which is absolute).
    bool detectConnectedLightSync(
        IWaveform* waveform, const float* search_data, size_t search_len, size_t search_start_abs,
        bool connected,
        const signal_policy::LightSyncThresholds& thresholds, float corr_detect_threshold,
        float known_cfo, SyncResult& sync_result);

    // Search-window geometry (acquireSearchWindow): once the RMS presence probe at the cursor
    // passes, the extracted window starts kSearchBacktrackSamples BEFORE the cursor.
    static constexpr size_t kSearchBacktrackSamples = 9600;
    static constexpr size_t kRmsProbeSamples = 1000;
    // How far BEFORE the search floor a connected chirp search may start is the caller's chirp's
    // sync::chirpCfoPeakLeadSamples (INV-CHIRP-003): the dual chirp's up-peak precedes the chirp
    // start by kappa * CFO samples. This is the wideband chirp's (kappa 10 x 100 Hz = 1000).
    static constexpr size_t kWidebandChirpCfoPeakLeadSamples = 1000;

    // Window for the connected group-start STRUCTURE search (the only connected group-start search). The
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

    // The connected full-anchor light-LTS fallback (the `if (!found && use_full_ofdm_anchor_search)`
    // block of StreamingDecoder::runSyncDetectors). Runs after a full-chirp re-anchor detectSync
    // miss: tries detectDataSync, evaluates it with the cold-window rule
    // (signal_policy::lightSyncThresholds without a window), updates the owned sync_reject_streak_,
    // and accepts a weak DATA sync so real control frames in fading aren't rejected before the
    // robust decoder sees them. The
    // waveform is PASSED; sync_result carries the failed-chirp correlation in (for the sync-failure
    // trace) and the accepted fallback out. The decoder fires its callback when found.
    // A lock that read the group-start marker keeps it only when its score is significant against
    // the score's noise law at `false_alarm_budget` per search (waveform
    // groupStartMarkerNoiseThreshold): a marked frame is sliced whole and enters group
    // accumulation without the first-codeword LLR check, so a noise lock that drew the marker's
    // sign (half of them) held the decoder a whole data frame while the expected chirp went past
    // (BUG-NARROW-FIRST-ANCHOR-FALSE-FALLBACK). An insignificant lock is judged as an unmarked frame.
    FullAnchorFallbackResult detectFullAnchorFallback(
        IWaveform* waveform, const float* search_data, size_t search_len, bool is_narrowband,
        bool connected, float corr_detect_threshold, float known_cfo, double false_alarm_budget,
        SyncResult& sync_result);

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
    // / resetFrameArrivalTracking). The accessor lets the decoder log without touching the private
    // fields.
    size_t  lastFrameEndSample() const { return last_frame_end_sample_; }

    // Warm-sync prediction state (PRIVATE — the decoder reads
    // them via these getters for diagnostics, and mutates them only through the controller's
    // methods: noteGroupDelivered (force-WARM refresh), noteFrameArrival* (the cadence machine), and
    // clearRejectStreak (clear the COLD/RE_ACQUIRE light-sync reject counter on a fresh lock/reset)).
    // The owner's read: a clear posted from another thread applies first.
    uint64_t syncRejectStreak() {
        applyRequestedRejectStreakClear();
        return sync_reject_streak_;
    }
    int      consecutiveSyncMisses() const { return consecutive_sync_misses_; }
    float    frameArrivalConfidence() const { return frame_arrival_confidence_; }
    // Owner thread (the decode thread, or the owner context) only.
    void     clearRejectStreak() { sync_reject_streak_ = 0; }
    // Any other thread (BUG-MODEM-RESET-RACES-DECODE, TSan on ResetFeedRaceToneAck): the streak is
    // the decode thread's, read and rewritten outside the ring mutex, so a clear from reset() /
    // setMode() / expectFullOFDMAnchorOnce is POSTED and applied by the owner before its next read
    // or read-modify-write of it. A clear posted between a decision's read and its store stays
    // pending and applies at the next read: it is never lost.
    void     requestRejectStreakClear() {
        reject_streak_clear_requested_.store(true, std::memory_order_release);
    }
    void     applyRequestedRejectStreakClear() {
        if (reject_streak_clear_requested_.exchange(false, std::memory_order_acq_rel)) {
            sync_reject_streak_ = 0;
        }
    }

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
    // pair at the exact 28800-sample gap, so a real full-anchor control frame (one sent
    // with the dual chirp) is still acquired during the window. Not-found leaves
    // reject streaks untouched (a suppressed window is not
    // acquisition failure evidence). Set per search pass by the decoder from
    // (connected && OFDM mode && monitor.isArmed()); auto-clears when the ACK decodes
    // (monitor disarm) or the window expires — it can never wedge the search.
    void setAckListenSuppressDataSync(bool v) {
        if (v != ack_listen_suppress_data_sync_) ack_listen_suppress_logged_ = false;
        ack_listen_suppress_data_sync_ = v;
    }

    // --- PUBLIC state the decoder-side orchestration reads/writes as `sync_controller_.<name>` ---
    //
    // The shared 48 kHz audio ring (producer = StreamingDecoder::feedAudio, consumers =
    // searchForSync + the decode path); the decoder reaches buffer/cursors/floor/helpers as
    // sync_controller_.ring_.X. Constructed first (the ctor sizes it from capacity).
    SyncRingBuffer ring_;

    size_t   next_expected_frame_sample_ = 0;        // predicted next-frame absolute sample
    bool     next_expected_frame_sample_valid_ = false;
    // Atomic: set by the session's setters on other threads (under the ring mutex) and read and
    // toggled by the decode thread mid-pass (docs/DECODER_OWNERSHIP_DESIGN_2026_12_08.md). Each read
    // is one decision; no pair of fields is read together.
    std::atomic<bool> expect_full_ofdm_anchor_{false};  // force a full chirp on the next anchor
                                                     // (also toggled by the burst decode path)
    // The last descriptor ANNOUNCED a full chirp+LTS for its data group (BURST_FLAG_CURRENT_GROUP_
    // FULL_ANCHOR: a resend or a mode switch): the chirp is known to be on the air, so a 500 Hz
    // receiver searches for it rather than run the structure detector (StreamingDecoder::
    // searchForSync). Cleared on the next accepted sync.
    std::atomic<bool> announced_chirp_anchor_{false};
    // BUG-DECODE-BACKLOG load-shed applies ONLY to real-time audio (GUI/rig/
    // OTASim). Batch decode (tests, file tools) legitimately feeds faster than
    // real time and must never shed. Default OFF; the production engine opts in.
    // Set by the engine on any thread (applyStoredDecoderSettings), read by the search.
    std::atomic<bool> real_time_audio_{false};
    // A decoded descriptor fixes where its group starts: the search resumes there, and the LOAD-SHED
    // below must not skip the group's anchor span even when the descriptor was decoded late and the
    // cursor sits far behind live (BUG-LOADSHED-SKIPS-DESCRIPTOR-GROUP). Set under the ring lock by
    // protectFromLoadShedUntilLocked; cleared once the cursor passes it, and by StreamingDecoder::reset
    // (which restarts the absolute count) and SyncController::reset.
    bool     shed_protect_valid_ = false;
    size_t   shed_protect_until_abs_ = 0;
    // The load-shed's backlog cap at the last search window (0 before the first): outside a
    // protected rewind no search reads audio older than this behind live. Ring lock.
    size_t   search_backlog_cap_samples_ = 0;

    // The warm-sync phase is DERIVED on demand (derivePhase()), never stored. The CFO acquisition
    // state lives in the decoder's sync::CFOTracker: the detect* methods take the known CFO as a
    // param; the chirp seed + pilot feedback store route through CFOTracker.

    // Burst descriptor state: the transfer's declared group geometry. Latch
    // PERSISTS across the transfer (a fade-lost descriptor still decodes at the
    // declared z); reset() → COLD clears it.
    bool have_burst_descriptor_ = false;
    protocol::v2::ControlFrame::BurstHeaderInfo last_burst_descriptor_{};
    // The last decoded descriptor's group span (streaming_decode_policy::
    // structureLockInDeclaredGroup): where its group starts (descriptor end + group-start anchor)
    // and how many frames it declared. Unlike have_burst_descriptor_ this describes ONE group.
    uint64_t declared_group_start_abs_ = 0;
    int declared_group_frames_ = 0;
    // Its first member's LTS exactly: the descriptor frame's end, plus the chirp when the descriptor
    // announces a full anchor (a late join's member index, streaming_decode_policy::lateJoinMemberIndex).
    uint64_t declared_group_first_lts_abs_ = 0;

private:
    // Warm-sync prediction state (the decoder reads them via syncRejectStreak()/consecutiveSyncMisses()/frameArrivalConfidence(),
    // and mutates them only through noteGroupDelivered / the noteFrameArrival* cadence machine /
    // clearRejectStreak). The controller's own methods + derivePhase() use them directly.
    uint64_t sync_reject_streak_ = 0;        // consecutive COLD/RE_ACQUIRE light-sync rejects
    std::atomic<bool> reject_streak_clear_requested_{false};  // requestRejectStreakClear
    float    frame_arrival_confidence_ = 0.0f;
    int      consecutive_sync_misses_ = 0;
    bool     warm_sync_active_ = false;      // in the warm (locked+predicting) regime

    // ACK-LISTEN tone-lock guard state (see setAckListenSuppressDataSync above).
    bool ack_listen_suppress_data_sync_ = false;
    bool ack_listen_suppress_logged_ = false;    // once-per-window log throttle

    // Last-frame arrival memory (written only by noteFrameArrival* / seedArrivalAfterDelay /
    // resetFrameArrivalTracking; the decoder reads lastFrameEndSample()).
    bool     last_frame_arrival_valid_ = false;
    size_t   last_frame_start_sample_ = 0;
    size_t   last_frame_end_sample_ = 0;
    int64_t  last_frame_arrival_error_samples_ = 0;  // the arrival log line only

    // Log prefix mirrored from StreamingDecoder (e.g. "[BRAVO]") so the warm-sync log lines
    // emitted from here keep their station tag.
    LogPrefix log_prefix_{"StreamingDecoder"};  // any thread reads it (BUG-LISTENER-SETTINGS-CROSS-THREAD)
};

}  // namespace sync
}  // namespace ultra
