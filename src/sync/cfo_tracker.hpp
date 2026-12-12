#pragma once

#include "sync/cfo_policy.hpp"
#include "sync/chirp_phantom.hpp"  // the default phantom bound (wideband chirp)

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>

namespace ultra {
namespace sync {

// CFOTracker — the single owner of the RX *tracked* carrier-frequency-offset state (the cached
// "best estimate" CFO that each frame's demod starts from).
//
// Boundary: the chirp coarse-CFO (ChirpSync's dual-chirp gap) and the LTS/pilot residual
// (ChannelEqualizer) are ESTIMATORS — they also do timing / channel-estimation, so the CFO math
// stays in them. They FEED this tracker. CFOTracker owns the cached value, the chirp-seed drift
// clamp (`signal_policy::limitConnectedCFODrift`), and the per-frame store of a frame's reading
// (`frame_cfo::read`, INV-CFO-FRAME-001).
//
// ⚠ FEEDBACK INVARIANT (docs/CFO_CORRECTION_FLOW.md §"Invariants" #4): after each frame is
// demodulated, the pilot-corrected CFO MUST be stored back here so the NEXT frame starts from the
// corrected value. Without it a wrong chirp CFO re-injects every frame → progressive phase drift →
// CW failures on fading. Never drop the store-after-demod.
//
// `tracked()`/`store()`/`reset()` are plain load/store/zero of the cached value; the chirp-seed
// arbitration lives in `seedFromChirp()` and the per-frame store in `ingestPilotCfo()`, so the
// policy-fn calls + the store sit here instead of being woven through the decode paths.
class CFOTracker {
public:
    enum class BurstOutcomeAction {
        CERTIFIED,
        REVOKED,
        ROLLED_BACK_WARM,
        ROLLED_BACK_COLD,
        RESTORED_SESSION_REFERENCE,  // no certificate yet: back to the handshake measurement
    };

    // The current tracked CFO (Hz). Read on acquisition (as the known CFO) and before each demod.
    float tracked() const { return cfo_.load(); }

    // Arbitrate a chirp-measured CFO against the tracked value, using the chirp's
    // CORRELATION as confidence. A multipath-distorted (low-correlation) chirp reads a false CFO,
    // so a large jump is rejected to the tracked value — at EVERY stage including the handshake
    // (not connected), so a phantom never establishes — and an already-established CFO is
    // additionally protected on a connected link (signal_policy::limitConnectedCFODrift, logging
    // the clamp).
    // Returns the accepted CFO; does NOT store (the caller applies any diag override, then stores).
    //
    // Beyond the chirp's multipath phantom bound (INV-CFO-007, `phantom_bound_hz`,
    // sync::chirpPhantomBoundHz) a reading is no phantom: it is a false peak
    // (random, not repeated) or a real change of the link's frequency (a receiver that retuned or
    // corrected its clock, an operator's clarifier, another station - repeated on every frame).
    // Its pair fixed the frame's timing with its own CFO, so holding the CFO alone rescues
    // nothing. An idle receiver takes it (the last frame may have been another transmitter); a
    // connected one holds it once and takes the change when the next reading agrees with it
    // (CFO step: the certificate and the session reference are the new value's).
    float seedFromChirp(float measured_cfo, float correlation, bool connected,
                        const char* log_prefix,
                        float phantom_bound_hz = widebandChirpPhantomBoundHz());

    // BUG-ANCHOR-CFO-KILL: seed for a full dual-chirp re-anchor on a
    // CONNECTED OFDM link. Once the tracker has been pilot-refined since the last
    // reset, the chirp is a TIMING event only — the warm tracked CFO (<0.1 Hz) is
    // kept and the fade-jittered gap estimate (sigma ~0.3-1.15 Hz) discarded
    // (signal_policy::connectedAnchorCFOSeed). Before the first pilot refine the
    // cold rules apply. Does NOT store (caller applies diag overrides, then
    // stores — a warm-kept seed stores tracked->tracked, a no-op, so the CFO
    // feedback invariant is untouched).
    // A reading beyond the phantom bound of the warm value follows the same CFO-step rule as
    // seedFromChirp's connected arm (two consecutive agreeing readings move the warm value).
    float seedFromChirpConnectedAnchor(float measured_cfo, float correlation,
                                       const char* log_prefix,
                                       float phantom_bound_hz =
                                           widebandChirpPhantomBoundHz());
    // The value a chirp is clamped against (cfo_tracker.cpp).
    float clampReference(const char* log_prefix) const;

    // True once a successful decode outcome certified the estimate since the
    // last reset. Pilot feedback alone is not proof: failed demodulations also
    // publish residuals and can move the tracked value.
    bool pilotSeeded() const { return pilot_seeded_.load(); }
    // True once the tracked value came from a MEASUREMENT since the last reset (any accepted
    // chirp/LTS/pilot estimate or a certified rollback). False after reset() or a no-reference
    // revoke: the held 0 Hz is then a default, not information (signal_policy::
    // limitConnectedCFODrift never clamps a measurement back to it).
    bool established() const { return established_.load(); }

    // BUG-ANCHOR-CFO-KILL: the warm-keep is only safe while the warm
    // value is PROVEN — burst-frame pilot residuals are ingested before any LDPC
    // verdict exists (cross-frame interleave decodes at group end), so a crater
    // stretch feeds the tracker noise and it random-walks (-0.10 -> +0.29 Hz
    // across a crater run with no chirp re-centering it). A
    // DELIVERED group certifies the warm estimate; a 0/N group restores the last
    // proven numeric reference and revokes the certificate, so the next full
    // anchor takes the chirp again without comparing it to a poisoned reference.
    // A partial group restores the last certified numeric value because its
    // final pre-verdict residual is not authoritative (applyBurstDecodeOutcome).
    bool certifyWarm() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return certifyWarmLocked();
    }

    // Reconcile mutable pilot tracking with the burst's authoritative LDPC
    // outcome.  Pilot residuals are published before the cross-frame decode
    // verdict, so a partial group can contain both useful frames and a late
    // fade-driven residual that walked `cfo_` away from the value which acquired
    // the burst.  It proves neither the final mutable value (all-good) nor total
    // loss of timing (0/N): restore the last proven snapshot.  If no snapshot
    // exists, remain cold so the next full anchor trusts its chirp.
    BurstOutcomeAction applyBurstDecodeOutcome(int logical_ok, int group_size) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const bool valid = group_size > 0 && logical_ok >= 0 && logical_ok <= group_size;
        if (valid && logical_ok == group_size) {
            if (certifyWarmLocked()) {
                return BurstOutcomeAction::CERTIFIED;
            }
            const bool restored = rollbackToCertifiedLocked();
            pilot_seeded_.store(false);
            if (restored) return BurstOutcomeAction::ROLLED_BACK_COLD;
            return revokeToSessionReferenceLocked();
        }
        if (valid && logical_ok > 0) {
            const bool was_warm = pilot_seeded_.load();
            if (rollbackToCertifiedLocked()) {
                return was_warm ? BurstOutcomeAction::ROLLED_BACK_WARM
                                : BurstOutcomeAction::ROLLED_BACK_COLD;
            }
            pilot_seeded_.store(false);
            return revokeToSessionReferenceLocked();
        }
        // A proven 0/N outcome, or malformed counts, cannot leave the mutable
        // pilot walk as the connected-cold drift reference: the cold chirp clamp
        // would otherwise compare against (and potentially retain) the poison.
        const bool restored = rollbackToCertifiedLocked();
        pilot_seeded_.store(false);
        if (restored) return BurstOutcomeAction::ROLLED_BACK_COLD;
        return revokeToSessionReferenceLocked();
    }

    // No authoritative LDPC outcome exists (unproven geometry, hard process
    // abort). Discard any mutable pilot walk and preserve prior warm trust only
    // when an older certified snapshot actually exists.
    BurstOutcomeAction reconcileUncertainBurstEnd() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const bool was_warm = pilot_seeded_.load();
        if (rollbackToCertifiedLocked()) {
            return was_warm ? BurstOutcomeAction::ROLLED_BACK_WARM
                            : BurstOutcomeAction::ROLLED_BACK_COLD;
        }
        // No certificate. Never keep the mutable pilot walk (connected-cold chirp
        // sanity would compare against it and clamp a valid re-acquisition back to
        // the same unproven value); fall back to the session's handshake measurement,
        // or to the uninformative 0 Hz default only when there is none.
        pilot_seeded_.store(false);
        if (restoreSessionReferenceLocked()) {
            return BurstOutcomeAction::RESTORED_SESSION_REFERENCE;
        }
        cfo_.store(0.0f);
        established_.store(false);
        return BurstOutcomeAction::REVOKED;
    }

    // The session's reference measurement: the dual-chirp CFO of the handshake frames
    // (StreamingDecoder::setKnownCFO at connect, after LDPC-verified CONNECT/CONNECT_ACK).
    // It is not a certificate — the LTS residual still corrects it like any uncertified
    // prior — but it IS information, so a burst that proves nothing falls back to it, never
    // to a 0 Hz default (BUG-CFO-REVOKE-TO-ZERO: 0 Hz on a 7.4 Hz link is beyond the LTS
    // correction's chirp-phantom bound, 4.8 Hz plus the reading's own error, so no later frame
    // decodes). Cleared by reset().
    void setSessionReference(float cfo_hz) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!std::isfinite(cfo_hz)) return;
        session_reference_cfo_.store(cfo_hz);
        has_session_reference_.store(true);
        pushChirpLocked(cfo_hz);
    }

    // The session's chirp readings (BUG-SESSION-CFO-SINGLE-CHIRP). Each dual-chirp CFO is an
    // independent draw of the same estimator: accurate almost always, occasionally a multipath
    // phantom (up to CP / (2 kappa) = 4.8 Hz; measured 1.3 Hz on ITU Good, 2.4 Hz on Moderate in
    // ~1 of 3 handshakes) - the sparse prior lts_cfo_update.hpp describes. Until a decoded group
    // certifies the CFO, no single reading outranks another, so the reference is their MEDIAN
    // (the robust location of a sparse-outlier sample). A single handshake reading as the
    // reference, defended by the 1 Hz connected clamp, lets one phantom (e.g. 5.95 Hz on a
    // 7.30 Hz link) reject every correct later anchor and stall the session.
    // Only chirps at the trust correlation vote (a weaker lock reads phantoms far more often).
    // Call BEFORE seeding from the same chirp, so its own reading is counted.
    void noteTrustedChirp(float cfo_hz, float correlation) {
        if (!std::isfinite(cfo_hz) || !(correlation >= signal_policy::kChirpTrustCorr)) return;
        std::lock_guard<std::mutex> lock(state_mutex_);
        pushChirpLocked(cfo_hz);
    }
    // The robust session reference: the median of the chirp readings (an even count drops the
    // oldest - with two readings that disagree, the newer one, as oscillator drift would have
    // it); the handshake reference when there are none. NaN when the tracker has neither.
    float sessionReferenceCfoHz() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return robustReferenceLocked();
    }
    int chirpReadingCount() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return chirp_count_;
    }

    // Store a frame's CFO reading (frame_cfo::read: the CFO it was demodulated at plus its pilots'
    // slope when significant) as the tracked CFO - this IS the feedback invariant, centralized so a
    // call site can't drop the store - and return the stored value. A non-finite reading stores
    // nothing. The value is absolute: a frame demodulated twice stores its last reading, never the
    // sum of two moves. No clamp (INV-CFO-FRAME-001): the LTS stage already bounded its correction by
    // the prior's phantom support, the slope by its significance and unwrap tests, and a frame that
    // fails its CRC leaves the tracker as it found it (the caller restores, or never ingests).
    float ingestPilotCfo(float frame_cfo_hz);

    // Store a CFO value — the chirp seed, or the post-demod pilot-corrected feedback (the invariant).
    // ATOMIC: touched by the RX + control threads.
    void store(float cfo_hz) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!std::isfinite(cfo_hz)) {
            // Never replace a finite tracked value with NaN/Inf. The estimator
            // result is not proof, so also force the next anchor onto cold rules.
            pilot_seeded_.store(false);
            return;
        }
        cfo_.store(cfo_hz);
        established_.store(true);
    }

    // A value to demodulate the frame in hand with, from evidence too weak to ESTABLISH the tracker
    // (a chirp below the detection threshold): it neither protects itself against the next chirp
    // (the drift clamp needs an established value) nor survives as the session's measurement.
    // BUG-WEAK-CHIRP-ESTABLISHES-CFO: established, a 0.078-correlation lock during a call collision
    // that reads -52 Hz (true +7.3) makes the clamp reject every correct 7.2-7.3 Hz chirp of the
    // session - no OFDM frame decodes.
    void storeProvisional(float cfo_hz) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!std::isfinite(cfo_hz)) return;
        if (established_.load()) return;  // never overwrite a measurement with weaker evidence
        cfo_.store(cfo_hz);
    }

    // A frame held at the tracked CFO failed and decoded at its own chirp's reading, beyond the
    // phantom bound (INV-CFO-007): the CRC proves the CFO step without waiting for a second chirp.
    void adoptDecodedStep(float cfo_hz) {
        if (!std::isfinite(cfo_hz)) return;
        std::lock_guard<std::mutex> lock(state_mutex_);
        adoptStepLocked(cfo_hz, std::numeric_limits<float>::quiet_NaN());
    }

    // The whole session CFO state - tracked value, certificate, session reference and its chirp
    // readings, a reading waiting to confirm a step - to put back later. A monitor's direction
    // receiver hears the other end of the session too, whose chirps would vote for this one's
    // session reference and could step it (INV-CFO-007); a station's own receiver never hears
    // them (it is deaf while it transmits). MonitorStation restores the state its receiver had
    // after its own sender's last decoded frame (docs/MONITOR_MODE_DESIGN_2026_12_07.md).
    static constexpr int kChirpPoolSize = 5;
    struct State {
        float cfo = 0.0f;
        bool pilot_seeded = false;
        bool established = false;
        float certified_cfo = 0.0f;
        bool has_certified = false;
        float session_reference_cfo = 0.0f;
        bool has_session_reference = false;
        std::array<float, kChirpPoolSize> chirp_pool{};
        int chirp_count = 0;
        int chirp_head = 0;
        float pending_step_cfo = std::numeric_limits<float>::quiet_NaN();
    };
    State state() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        State s;
        s.cfo = cfo_.load();
        s.pilot_seeded = pilot_seeded_.load();
        s.established = established_.load();
        s.certified_cfo = certified_cfo_.load();
        s.has_certified = has_certified_.load();
        s.session_reference_cfo = session_reference_cfo_.load();
        s.has_session_reference = has_session_reference_.load();
        s.chirp_pool = chirp_pool_;
        s.chirp_count = chirp_count_;
        s.chirp_head = chirp_head_;
        s.pending_step_cfo = pending_step_cfo_;
        return s;
    }
    // Undo a frame's pilot walk: the tracked value, and whether it is established, as `before` held
    // them. A frame that failed its CRC proves nothing about the CFO (INV-CFO-007), so what its LTS
    // pair and pilots read must not become the next frame's prior (BUG-FAILED-FRAME-CFO-LATCH). The
    // certificate, the session reference, the chirp readings and a pending step stay as they are.
    void restoreWalk(const State& before) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        cfo_.store(before.cfo);
        established_.store(before.established);
    }
    void restore(const State& s) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        cfo_.store(s.cfo);
        pilot_seeded_.store(s.pilot_seeded);
        established_.store(s.established);
        certified_cfo_.store(s.certified_cfo);
        has_certified_.store(s.has_certified);
        session_reference_cfo_.store(s.session_reference_cfo);
        has_session_reference_.store(s.has_session_reference);
        chirp_pool_ = s.chirp_pool;
        chirp_count_ = s.chirp_count;
        chirp_head_ = s.chirp_head;
        pending_step_cfo_ = s.pending_step_cfo;
    }
    // Reset to 0 for a new connection / mode change (clears the pilot-refined mark).
    void reset() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        cfo_.store(0.0f);
        established_.store(false);
        pilot_seeded_.store(false);
        has_certified_.store(false);
        certified_cfo_.store(0.0f);
        has_session_reference_.store(false);
        session_reference_cfo_.store(0.0f);
        chirp_count_ = 0;
        chirp_head_ = 0;
        pending_step_cfo_ = std::numeric_limits<float>::quiet_NaN();
    }

private:
    // CFO step (INV-CFO-007): a connected reading beyond the phantom bound of the reference.
    // True when the previous reading was one too and agrees with this one within twice the
    // bound (two readings of one true CFO differ by at most two phantoms): the tracker then
    // takes the new value as its measurement, certificate and session reference. Otherwise
    // the reading waits for the next one.
    bool confirmStepLocked(float measured_cfo, float phantom_bound_hz) {
        const float pending = pending_step_cfo_;
        if (std::isfinite(pending) && std::abs(measured_cfo - pending) <= 2.0f * phantom_bound_hz) {
            adoptStepLocked(measured_cfo, pending);
            return true;
        }
        pending_step_cfo_ = measured_cfo;
        return false;
    }
    // The link's frequency moved: the new value is the measurement and the session reference,
    // and no certificate or reading from before the step outranks it.
    void adoptStepLocked(float cfo_hz, float earlier_reading_hz) {
        pending_step_cfo_ = std::numeric_limits<float>::quiet_NaN();
        cfo_.store(cfo_hz);
        established_.store(true);
        pilot_seeded_.store(false);
        has_certified_.store(false);
        session_reference_cfo_.store(cfo_hz);
        has_session_reference_.store(true);
        chirp_count_ = 0;
        chirp_head_ = 0;
        if (std::isfinite(earlier_reading_hz)) pushChirpLocked(earlier_reading_hz);
        pushChirpLocked(cfo_hz);
    }

    bool certifyWarmLocked() {
        const float current = cfo_.load();
        if (!std::isfinite(current)) {
            pilot_seeded_.store(false);
            return false;
        }
        certified_cfo_.store(current);
        has_certified_.store(true);
        pilot_seeded_.store(true);
        return true;
    }

    bool restoreSessionReferenceLocked() {
        const float ref = robustReferenceLocked();
        if (!std::isfinite(ref)) return false;
        cfo_.store(ref);
        established_.store(true);
        return true;
    }

    void pushChirpLocked(float cfo_hz) {
        chirp_pool_[static_cast<size_t>(chirp_head_)] = cfo_hz;
        chirp_head_ = (chirp_head_ + 1) % kChirpPoolSize;
        chirp_count_ = std::min(chirp_count_ + 1, kChirpPoolSize);
    }
    float robustReferenceLocked() const {
        if (chirp_count_ == 0) {
            return has_session_reference_.load() ? session_reference_cfo_.load()
                                                 : std::numeric_limits<float>::quiet_NaN();
        }
        const int n = (chirp_count_ % 2 == 0) ? chirp_count_ - 1 : chirp_count_;
        std::array<float, kChirpPoolSize> v{};
        for (int i = 0; i < n; ++i) {  // the n newest, walking back from the head
            const int idx = (chirp_head_ - 1 - i + 2 * kChirpPoolSize) % kChirpPoolSize;
            v[static_cast<size_t>(i)] = chirp_pool_[static_cast<size_t>(idx)];
        }
        std::nth_element(v.begin(), v.begin() + n / 2, v.begin() + n);
        return v[static_cast<size_t>(n / 2)];
    }
    // No certificate: the session reference if there is one, else the 0 Hz default.
    BurstOutcomeAction revokeToSessionReferenceLocked() {
        if (restoreSessionReferenceLocked()) {
            return BurstOutcomeAction::RESTORED_SESSION_REFERENCE;
        }
        cfo_.store(0.0f);
        established_.store(false);
        return BurstOutcomeAction::REVOKED;
    }

    // Restore the last CERTIFIED CFO (the value a delivered group proved). Warm
    // timing survives a fade; only the pilot-tracked CFO may have walked, so rolling
    // it back un-poisons it without a chirp re-anchor. False if nothing is certified.
    bool rollbackToCertifiedLocked() {
        if (!has_certified_.load()) return false;
        const float certified = certified_cfo_.load();
        if (!std::isfinite(certified)) {
            has_certified_.store(false);
            pilot_seeded_.store(false);
            return false;
        }
        cfo_.store(certified);
        established_.store(true);
        return true;
    }

    // Serializes compound certificate/reset transitions. The individual values
    // remain atomic for the frequent read-only telemetry path, but reset cannot
    // interleave halfway through certify/rollback and manufacture a cross-session
    // warm certificate.
    mutable std::mutex state_mutex_;
    std::atomic<float> cfo_{0.0f};
    std::atomic<bool> pilot_seeded_{false};
    std::atomic<bool> established_{false};
    std::atomic<float> certified_cfo_{0.0f};  // last DELIVERED-group CFO (cheap re-anchor)
    std::atomic<bool> has_certified_{false};
    std::atomic<float> session_reference_cfo_{0.0f};  // handshake dual-chirp CFO
    std::atomic<bool> has_session_reference_{false};
    // The session's trusted chirp readings, newest at chirp_head_ - 1 (under state_mutex_).
    std::array<float, kChirpPoolSize> chirp_pool_{};
    int chirp_count_ = 0;
    int chirp_head_ = 0;
    // The last connected chirp reading beyond the phantom bound, waiting for the next to confirm
    // a CFO step (under state_mutex_); NaN when none.
    float pending_step_cfo_ = std::numeric_limits<float>::quiet_NaN();
};

}  // namespace sync
}  // namespace ultra
