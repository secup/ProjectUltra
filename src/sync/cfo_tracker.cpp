#include "sync/cfo_tracker.hpp"

#include "sync/signal_policy.hpp"   // limitConnectedCFODrift + kMaxSyncCFODriftHz
#include "ultra/logging.hpp"        // LOG_MODEM

#include <cmath>

namespace ultra {
namespace sync {

// What a chirp is compared against. Certified: the tracked (pilot-refined) value. Uncertified with
// at least three chirp readings: their median - the tracked value is then one reading, or a pilot
// walk from a burst that proved nothing, and outranks no other reading (BUG-SESSION-CFO-SINGLE-
// CHIRP). With fewer readings a median cannot outvote a phantom, so the tracked value stands.
float CFOTracker::clampReference(const char* log_prefix) const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const float tracked_now = cfo_.load();
    if (!pilot_seeded_.load() && chirp_count_ >= 3) {
        const float ref = robustReferenceLocked();
        if (std::isfinite(ref)) {
            if (std::abs(ref - tracked_now) > signal_policy::kMaxSyncCFODriftHz) {
                LOG_MODEM(INFO,
                          "[%s] CFO reference: median of %d chirp readings %.2f Hz (tracked %.2f Hz, "
                          "uncertified)",
                          log_prefix, chirp_count_, ref, tracked_now);
            }
            return ref;
        }
    }
    return tracked_now;
}

// The chirp CFO handling of an accepted sync (StreamingDecoder::syncCfoForAcceptedSync): the
// `limitConnectedCFODrift` clamp + its "CFO sanity" log. Returns measured when un-clamped, accepted
// when clamped. The caller still applies the ULTRA_DIAG_FORCE_SYNC_CFO diag override and stores the
// final value back into the tracker.
float CFOTracker::seedFromChirp(float measured_cfo, float correlation, bool connected,
                                const char* log_prefix, float phantom_bound_hz) {
    const float known = clampReference(log_prefix);
    if (!std::isfinite(measured_cfo)) {
        LOG_MODEM(WARN, "[%s] CFO sanity: non-finite chirp estimate rejected", log_prefix);
        return std::isfinite(known) ? known : 0.0f;
    }
    const auto decision =
        signal_policy::limitConnectedCFODrift(connected, measured_cfo, known, correlation,
                                              established_.load());
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (decision.clamped && phantom_bound_hz > 0.0f &&
        std::abs(decision.diff_hz) > phantom_bound_hz) {
        // INV-CFO-007: beyond the multipath phantom bound - a false peak or a real change.
        if (!connected) {
            pending_step_cfo_ = std::numeric_limits<float>::quiet_NaN();
            LOG_MODEM(INFO,
                      "[%s] CFO: chirp %.1f Hz is %.1f Hz from the last frame's %.1f Hz, beyond the "
                      "%.1f Hz multipath phantom bound: taken (another transmitter or a retuned "
                      "link; corr=%.2f)",
                      log_prefix, measured_cfo, decision.diff_hz, known, phantom_bound_hz,
                      correlation);
            return measured_cfo;
        }
        if (confirmStepLocked(measured_cfo, phantom_bound_hz)) {
            LOG_MODEM(INFO,
                      "[%s] CFO step: two consecutive chirps read %.1f Hz, %.1f Hz from %.1f Hz "
                      "(beyond the %.1f Hz phantom bound): the link's frequency moved - taken as "
                      "the session's CFO (corr=%.2f)",
                      log_prefix, measured_cfo, decision.diff_hz, known, phantom_bound_hz,
                      correlation);
            return measured_cfo;
        }
        LOG_MODEM(INFO,
                  "[%s] CFO sanity: measured=%.1f, known=%.1f, corr=%.2f, diff=%.1f beyond the "
                  "%.1f Hz phantom bound: held for one reading (a CFO step if the next agrees)",
                  log_prefix, measured_cfo, known, correlation, decision.diff_hz,
                  phantom_bound_hz);
        return decision.accepted_cfo;
    }
    pending_step_cfo_ = std::numeric_limits<float>::quiet_NaN();
    if (decision.clamped) {
        LOG_MODEM(INFO,
                  "[%s] CFO sanity: measured=%.1f, known=%.1f, corr=%.2f, diff=%.1f > %.1f, using known",
                  log_prefix, measured_cfo, known, correlation, decision.diff_hz,
                  signal_policy::kMaxSyncCFODriftHz);
        return decision.accepted_cfo;  // low-confidence or established-drift -> trust tracked CFO
    }
    return measured_cfo;
}

// The per-decode-path "feed back pilot-corrected CFO to cached value" step, in one place:
// combinePilotCFO + the store(accepted). Doing the store here makes the feedback invariant
// (docs/CFO_CORRECTION_FLOW.md) un-droppable. The caller keeps its site-specific tail (logs /
// sync_cfo_ / burst_cfo_) using the returned update.
signal_policy::PilotCFOUpdate CFOTracker::ingestPilotCfo(float measured, float current,
                                                         bool clamp_drift) {
    auto update = signal_policy::combinePilotCFO(measured, current, clamp_drift);
    if (!std::isfinite(update.accepted_cfo)) {
        const float tracked_now = tracked();
        update.accepted_cfo = std::isfinite(current)
            ? current
            : (std::isfinite(tracked_now) ? tracked_now : 0.0f);
        update.clamped = true;
    }
    store(update.accepted_cfo);
    // NOTE (BUG-ANCHOR-CFO-KILL): ingest does NOT certify the warm value — burst
    // frames ingest residuals BEFORE any LDPC verdict exists, so a crater feeds
    // noise here. Certification is owned by decode OUTCOMES (certifyWarm on a
    // delivered group / classic decode success; applyBurstDecodeOutcome revokes on a 0/N group).
    return update;
}

// BUG-ANCHOR-CFO-KILL: connected full-anchor seed — the chirp is
// timing-only once the tracker is pilot-refined; the warm value wins (see
// signal_policy::connectedAnchorCFOSeed for the measured evidence: 25% of
// full-anchor groups killed at 16QAM vs 0% of warm-LTS groups over 4 gate runs).
float CFOTracker::seedFromChirpConnectedAnchor(float measured_cfo, float correlation,
                                               const char* log_prefix, float phantom_bound_hz) {
    const float known = clampReference(log_prefix);
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!std::isfinite(measured_cfo)) {
        LOG_MODEM(WARN, "[%s] Full-anchor CFO: non-finite chirp estimate rejected", log_prefix);
        return std::isfinite(known) ? known : 0.0f;
    }
    // INV-CFO-007: a reading beyond the phantom bound of the warm/known value is a false peak or a
    // real change, never the fade jitter the warm-keep protects against.
    if (established_.load() && phantom_bound_hz > 0.0f && std::isfinite(known) &&
        std::abs(measured_cfo - known) > phantom_bound_hz) {
        if (confirmStepLocked(measured_cfo, phantom_bound_hz)) {
            LOG_MODEM(INFO,
                      "[%s] Full-anchor CFO step: two consecutive chirps read %.1f Hz, %.1f Hz "
                      "from %.1f Hz (beyond the %.1f Hz phantom bound): taken (corr=%.2f)",
                      log_prefix, measured_cfo, measured_cfo - known, known, phantom_bound_hz,
                      correlation);
            return measured_cfo;
        }
        LOG_MODEM(INFO,
                  "[%s] Full-anchor CFO: chirp %.2f Hz is beyond the %.1f Hz phantom bound of "
                  "%.2f Hz: held for one reading (corr=%.2f)",
                  log_prefix, measured_cfo, phantom_bound_hz, known, correlation);
        return known;
    }
    pending_step_cfo_ = std::numeric_limits<float>::quiet_NaN();
    const auto seed = signal_policy::connectedAnchorCFOSeed(
        measured_cfo, known, correlation, pilot_seeded_.load(), established_.load());
    if (!seed.used_warm && seed.accepted_cfo != measured_cfo) {
        LOG_MODEM(INFO,
                  "[%s] Full-anchor CFO sanity: chirp %.2f Hz (corr=%.2f) rejected to "
                  "measured %.2f Hz",
                  log_prefix, measured_cfo, correlation, known);
    }
    if (seed.used_warm) {
        LOG_MODEM(INFO,
                  "[%s] Full-anchor CFO: warm %.2f Hz kept (chirp read %.2f Hz, corr=%.2f)",
                  log_prefix, known, measured_cfo, correlation);
    }
    return seed.accepted_cfo;
}

}  // namespace sync
}  // namespace ultra
