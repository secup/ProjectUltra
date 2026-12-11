#pragma once

// Chirp and pilot CFO policy: the drift clamps, the chirp trust correlation, the dual chirp's
// multipath phantom bound, the connected full-anchor CFO seed and the pilot CFO combine (applied
// by sync::CFOTracker). Part of the signal policy (sync/signal_policy.hpp includes every part).

#include "ultra/band_plan.hpp"

#include <cmath>
#include <cstdlib>

namespace ultra {
namespace sync {
namespace signal_policy {

inline constexpr float kMaxSyncCFODriftHz = 1.0f;
inline constexpr float kMaxPilotCFODriftHz = 2.0f;
// Chirp correlation below which the gap-derived CFO is peak-jitter-dominated (a fade manufactures
// a phantom offset, e.g. -1.25 Hz at corr 0.78 on a zero-CFO channel) and must NOT be trusted to
// MOVE the tracked CFO. Separates measured phantoms (corr ~0.73-0.79) from clean locks (~0.92-0.95).
// PROTOTYPE value; principled form derives it from a peak-position-variance significance test.
inline constexpr float kChirpTrustCorr = 0.85f;

// Upper bound (Hz) of the dual-chirp multipath CFO phantom: a dominant-path switch between the
// up- and down-chirp moves one correlation peak by up to the delay spread tau, a CFO error of
// tau / (2 kappa) with kappa = fs / chirp_rate samples per Hz (lts_cfo_update.hpp), i.e.
// tau x chirp_rate / 2. tau is bounded by the ITU-R F.1487 Poor design delay (2 ms), the worst
// channel any waveform is specified for: the wideband chirp (300 -> 2700 Hz in 500 ms, 4800 Hz/s)
// gives 4.8 Hz, the narrowband one (500 Hz in 1 s) 0.5 Hz. Noise moves a peak far less (the
// chirp's processing gain is its time-bandwidth product, 31 dB wideband).
inline constexpr float chirpMultipathPhantomBoundHz(float f_start_hz, float f_end_hz,
                                                    float duration_ms) {
    constexpr double kDesignMaxDelaySpreadS = 2.0e-3;
    const double sweep_hz = f_end_hz > f_start_hz ? double(f_end_hz) - double(f_start_hz)
                                                  : double(f_start_hz) - double(f_end_hz);
    const double rate_hz_per_s = duration_ms > 0.0f ? sweep_hz / (double(duration_ms) / 1000.0)
                                                    : 0.0;
    return static_cast<float>(kDesignMaxDelaySpreadS * rate_hz_per_s / 2.0);
}
inline constexpr float kWidebandChirpPhantomBoundHz =
    chirpMultipathPhantomBoundHz(band_plan::kWideChirp.low_hz, band_plan::kWideChirp.high_hz,
                                 band_plan::kWideChirpDurationMs);

struct CFODriftDecision {
    float accepted_cfo = 0.0f;
    float diff_hz = 0.0f;
    bool clamped = false;
};

// known_established: the tracked value came from a MEASUREMENT since the last reset (any accepted
// chirp, LTS or pilot estimate, or a certified rollback). An unestablished tracker holds the
// DEFAULT 0 Hz, which is not information: a real radio's dial offset is almost never 0, so
// "falling back to 0" turns a low-confidence-but-right chirp (e.g. 7.3 Hz at corr 0.80) into a
// 7.3 Hz error the LTS stage cannot repair (outside its 5 Hz window). Measured with a 7.3 Hz
// simulator dial offset: 27/48 Good@20 frames forced to 0 Hz, 62.5 % FER vs 4.2 % at the true
// CFO; a 0 Hz simulator hides this. An unestablished tracker
// therefore ACCEPTS the chirp; a multipath phantom in it (<= CP / (2 kappa) = 4.8 Hz) is
// corrected by the first OFDM frame's LTS stage (src/ofdm/lts_cfo_update.hpp: uncertified
// prior).
inline CFODriftDecision limitConnectedCFODrift(bool connected,
                                               float measured_cfo,
                                               float known_cfo,
                                               float correlation,
                                               bool known_established,
                                               float max_drift_hz = kMaxSyncCFODriftHz,
                                               float min_trust_corr = kChirpTrustCorr) {
    CFODriftDecision decision;
    decision.accepted_cfo = measured_cfo;
    decision.diff_hz = measured_cfo - known_cfo;

    // Reject a large CFO jump we cannot trust and KEEP the tracked value. Two triggers:
    //  (1) LOW-CONFIDENCE chirp (correlation < kChirpTrustCorr): a fade-jittered chirp peak
    //      manufactures a phantom CFO. Gated at EVERY stage, INCLUDING connected=false (the
    //      handshake), so the phantom never ESTABLISHES in `known` — the root the connected-only
    //      clamp could not reach (by the time a station is connected the handshake set `known`).
    //  (2) the original connected clamp: an established (MEASURED) CFO is protected from a
    //      drifting chirp even at high correlation.
    // A genuine first acquisition (clean high-corr chirp, even a large real dial offset) is NOT
    // gated: low_confidence is false and there is no established CFO to clamp to, so it's accepted.
    const bool large_drift = std::abs(decision.diff_hz) > max_drift_hz;
    const bool low_confidence = correlation < min_trust_corr;
    if (large_drift && known_established && (low_confidence || connected)) {
        decision.accepted_cfo = known_cfo;
        decision.clamped = true;
    }

    return decision;
}

// ═══ BUG-ANCHOR-CFO-KILL: connected full-anchor CFO seed ═══
// On a CONNECTED OFDM link the full dual-chirp re-anchor is a TIMING event — its
// gap-derived CFO estimate has sigma ~0.3-1.15 Hz under fading (differential
// up/down peak jitter manufactures phantoms on a ~0 Hz channel), while the warm
// pilot-tracked CFO was refined to <0.1 Hz on the previous group seconds ago
// (oscillator drift ~mHz/s). Inverse-variance combining puts <5% weight on the
// chirp — the principled limit is: keep the warm value. The drift clamp above
// cannot catch this (sub-1 Hz phantoms pass unconditionally; >1 Hz passes at
// high corr while tracked ~= 0), the per-frame LTS correction leaves a certified
// prior alone (src/ofdm/lts_cfo_update.hpp: K -> 0), and the poisoned seed propagates
// to every frame of the group (burst_cfo_) — measured 0/N group kills at 16QAM
// (~10 deg phase margin) at 17-24 dB min-frame SNR: 25% of full-anchor groups
// failed vs 0% of warm-LTS groups over 4 gate runs. Cold acquisition (no
// pilot-refined estimate since reset) keeps full chirp trust via the fallback.
struct ConnectedAnchorCFOSeed {
    float accepted_cfo = 0.0f;
    bool used_warm = false;
};
inline ConnectedAnchorCFOSeed connectedAnchorCFOSeed(float measured_cfo,
                                                     float known_cfo,
                                                     float correlation,
                                                     bool pilot_seeded,
                                                     bool known_established) {
    if (!pilot_seeded) {
        // No pilot-refined estimate since reset — cold rules apply (chirp
        // trusted, subject to the standard drift clamp against a MEASURED value).
        const auto d = limitConnectedCFODrift(true, measured_cfo, known_cfo, correlation,
                                              known_established);
        return {d.accepted_cfo, false};
    }
    return {known_cfo, true};  // warm prior sigma <0.1 Hz >> fading-chirp sigma
}

struct PilotCFOUpdate {
    float residual_cfo = 0.0f;
    float unclamped_cfo = 0.0f;
    float accepted_cfo = 0.0f;
    float drift_hz = 0.0f;
    bool clamped = false;
};

inline PilotCFOUpdate combinePilotCFO(float measured_cfo,
                                      float reference_cfo,
                                      bool clamp_drift,
                                      float max_drift_hz = kMaxPilotCFODriftHz) {
    PilotCFOUpdate update;
    update.residual_cfo = measured_cfo;
    update.unclamped_cfo = measured_cfo;
    update.accepted_cfo = update.unclamped_cfo;
    update.drift_hz = update.unclamped_cfo - reference_cfo;

    if (clamp_drift && std::abs(update.drift_hz) > max_drift_hz) {
        update.accepted_cfo = reference_cfo + std::copysign(max_drift_hz, update.drift_hz);
        update.clamped = true;
    }

    return update;
}

}  // namespace signal_policy
}  // namespace sync
}  // namespace ultra
