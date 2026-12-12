#pragma once

// Light-LTS acceptance: the thresholds of a warm or cold window and the accept / weak-accept /
// reject decision (SyncController). Part of the signal policy (sync/signal_policy.hpp includes
// every part).

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace ultra {
namespace sync {
namespace signal_policy {

// LIGHT-LTS ACCEPTANCE (SyncController::detectConnectedLightSync, ::detectFullAnchorFallback). The
// statistic is OFDMChirpWaveform::detectDataSync's score on the two-symbol light LTS: its designed
// cell on every carrier, the same for every rung (never clipped since 2026-12-12, INV-OFDM-LTS-CREST-001). Its noise law (ltsPairNoiseExceedance: occupied
// band x symbol time, the window's length) and its value on a real frame (the LTS's SNR, the
// channel) do not depend on the data constellation, and nothing here does: the rule depends only
// on the window the score was searched in.
//  - The warm cadence window (narrow_expected_window): the frame is where the descriptor or the
//    last decoded frame puts it, +-20 ms. At or above kWarmWindowFloor the frame is placed at the
//    detector's peak; below it the WARM position gate (SyncController::acceptLightSyncCandidate)
//    processes it at the predicted position, and the decoder's CRC judges either way. No weak band
//    (weak_floor == min_confidence): below the floor the predicted position is the better estimate.
//  - A cold window (the full-anchor fallback: a position nobody predicted, a frame of unknown
//    rung): the connected floors with the reject-streak relax / rescue ladder and weak accept.
// Until 2026-12-11 the caller passed "the session runs QPSK or BPSK" as `is_coherent` (written
// 2026-02, when the other OFDM rungs were differential DQPSK / D8PSK): 8PSK-64QAM, coherent, took
// the differential arm - a warm floor of 0.52 narrowed by sqrt(window ratio) to 0.25, under the
// window's noise ceiling (~0.44 wideband, ~0.66 at 500 Hz), so a dense-rung frame whose LTS sat in
// a fade was placed at a noise peak instead of the predicted position - and QPSK/BPSK a cold gate
// of 0.90 (BUG-LIGHT-SYNC-THRESHOLD-BY-MODULATION).
struct LightSyncThresholds {
    float min_confidence = 0.65f;
    float weak_floor = 0.55f;
    bool narrow_expected_window = false;
    // Telemetry (the warm-window log line): how much smaller than the wide reference the window is.
    float false_positive_window_reduction = 1.0f;
};

inline constexpr uint64_t kConnectedOFDMLightSyncRelaxStreak = 5;
inline constexpr uint64_t kConnectedOFDMLightSyncRescueStreak = 8;
inline constexpr float kConnectedOFDMLightSyncRelaxFloor = 0.40f;
inline constexpr float kConnectedOFDMLightSyncRescueFloor = 0.35f;

// The warm-window acceptance floor (sync audit §9.7): just above the light-LTS score's noise ceiling
// in the +-20 ms window (the 0.45 measured on data autocorrelation; the noise law gives 0.44 on the
// wideband grid at the connected search's false-lock budget - real faded group-start frames read
// 0.52-0.61). Below it the WARM position gate places the frame. Hand-set (docs/
// DECISION_CONSTANTS_REGISTER.md): the law gives ~0.66 for the 500 Hz grid's window, where this
// floor admits a noise peak with ~1 % probability; deriving the floor from
// ltsPairNoiseThreshold for each grid is the open follow-up (it moves every rung, QPSK included).
inline constexpr float kWarmWindowFloor = 0.50f;

inline LightSyncThresholds lightSyncThresholds(bool is_narrowband,
                                               bool connected,
                                               uint64_t sync_reject_streak,
                                               bool narrow_expected_window = false,
                                               size_t wide_window_samples = 0,
                                               size_t narrow_window_samples = 0) {
    LightSyncThresholds thresholds;

    // Any bandwidth: the descriptor locates a 500 Hz group start as exactly as a wideband one
    // (BUG-NARROW-WARM-GROUP-START-COLD-GATE).
    if (connected && narrow_expected_window &&
        wide_window_samples > narrow_window_samples && narrow_window_samples > 0) {
        thresholds.narrow_expected_window = true;
        thresholds.false_positive_window_reduction =
            static_cast<float>(wide_window_samples) /
            static_cast<float>(narrow_window_samples);
        thresholds.min_confidence = kWarmWindowFloor;
        thresholds.weak_floor = kWarmWindowFloor;
        return thresholds;
    }

    if (is_narrowband) {
        thresholds.min_confidence = 0.50f;
        thresholds.weak_floor = 0.40f;
    } else if (connected) {
        thresholds.min_confidence = 0.52f;
        thresholds.weak_floor = 0.45f;
    }

    if (connected && sync_reject_streak >= kConnectedOFDMLightSyncRelaxStreak) {
        const float extra_relax = std::min(
            0.12f,
            0.02f * static_cast<float>(
                sync_reject_streak - (kConnectedOFDMLightSyncRelaxStreak - 1)));
        thresholds.min_confidence = std::max(
            kConnectedOFDMLightSyncRelaxFloor,
            thresholds.min_confidence - extra_relax);
    }

    if (connected && !is_narrowband &&
        sync_reject_streak >= kConnectedOFDMLightSyncRescueStreak) {
        thresholds.weak_floor = kConnectedOFDMLightSyncRescueFloor;
    }

    return thresholds;
}

struct LightSyncDecision {
    bool found = false;
    bool weak_accept = false;
    bool rejected = false;
    uint64_t next_reject_streak = 0;
};

// A candidate under min_confidence is weak-accepted only after a reject streak and inside the
// thresholds' weak band [weak_floor, min_confidence); the warm window has none (weak_floor ==
// min_confidence).
inline LightSyncDecision evaluateLightSyncCandidate(bool found,
                                                    float correlation,
                                                    bool connected,
                                                    uint64_t sync_reject_streak,
                                                    LightSyncThresholds thresholds) {
    LightSyncDecision decision;
    decision.found = found;
    decision.next_reject_streak = sync_reject_streak;

    if (!found) {
        return decision;
    }

    if (correlation < thresholds.min_confidence) {
        const bool allow_weak_accept =
            connected &&
            sync_reject_streak >= 3 &&
            correlation >= std::max(thresholds.weak_floor,
                                    thresholds.min_confidence - 0.08f);

        if (!allow_weak_accept) {
            decision.found = false;
            decision.rejected = true;
            decision.next_reject_streak = sync_reject_streak + 1;
            return decision;
        }

        decision.weak_accept = true;
        decision.next_reject_streak = std::max<uint64_t>(1, sync_reject_streak / 2);
        return decision;
    }

    decision.next_reject_streak = 0;
    return decision;
}

}  // namespace signal_policy
}  // namespace sync
}  // namespace ultra
