#pragma once

#include "ultra/band_plan.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>

namespace ultra {
namespace sync {
namespace signal_policy {

inline constexpr float kMinLLRForSingleCWDecode = 1.5f;
inline constexpr float kMinLLRForEscalation = 1.5f;
inline constexpr float kMinPreSyncLLR = 1.5f;
inline constexpr float kMinBurstContinuationLLR = 2.0f;
inline constexpr float kNearZeroLLR = 0.1f;
inline constexpr float kMaxErasureLikeFraction = 0.30f;
// SHAPE-BASED false-lock rejection: the fraction of
// the population at which near-zero LLRs alone prove noise. Measured populations: every
// genuine noise/false lock logged (PING-window noise, tone-locks, echo-era junk) reads
// near_zero 52-99%; genuine-but-weak frames (16QAM head frame after a mode-hop COLD
// reset: mean 0.94, near_zero 18.5%) sit far below. A `mean < 1.5` test alone is
// modulation-blind — 16QAM's inner bits give mean |LLR| ~1 at moderate SNR (vs QPSK
// 3-8), so a mean-alone guard shreds real, LDPC-decodable 16QAM frames as "false
// locks" (three consecutive RTOs per incident).
inline constexpr float kNoiseZeroDominatedFraction = 0.50f;
inline constexpr float kMinLTSSignalPower = 1.0e-3f;
// Below one step of a 24-bit converter (2^-23 of full scale = 1.2e-7): no live input, only a muted
// or disconnected stream (or unwritten memory), reads this low. The ONE absolute level the
// receiver may test; every other presence decision is a ratio or relative to measured noise
// (INV-RX-LEVEL-001).
inline constexpr float kDigitalSilenceRms = 1.0e-7f;
inline constexpr float kMinLTSChannelMagnitude = 5.0e-2f;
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

// A waveform sync detector reports the start of its TRAINING span, not necessarily a
// sample already present in the window it searched.  A dual-chirp detector can legally
// lock the down-chirp at the end of the copied window and announce training after the
// following gap.  Treat that as a short wait, never as permission to clamp the training
// cursor backward to the current write head.
enum class TrainingStartDisposition : uint8_t {
    INVALID,
    READY,
    DEFER,
};

struct TrainingStartDecision {
    TrainingStartDisposition disposition = TrainingStartDisposition::INVALID;
    size_t detected_abs = 0;
    size_t samples_missing = 0;
};

inline TrainingStartDecision classifyDetectedTrainingStart(
    size_t search_start_abs, int training_start_offset, size_t total_fed_samples) {
    TrainingStartDecision decision;
    if (training_start_offset < 0) {
        return decision;
    }

    const size_t offset = static_cast<size_t>(training_start_offset);
    if (offset > std::numeric_limits<size_t>::max() - search_start_abs) {
        return decision;
    }

    decision.detected_abs = search_start_abs + offset;
    if (decision.detected_abs > total_fed_samples) {
        decision.disposition = TrainingStartDisposition::DEFER;
        decision.samples_missing = decision.detected_abs - total_fed_samples;
    } else {
        decision.disposition = TrainingStartDisposition::READY;
    }
    return decision;
}

inline float meanAbsLLR(const float* bits, size_t count) {
    if (!bits || count == 0) {
        return 0.0f;
    }

    float sum = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        sum += std::abs(bits[i]);
    }
    return sum / static_cast<float>(count);
}

struct LLRQuality {
    size_t count = 0;
    size_t near_zero_count = 0;
    float mean_abs = 0.0f;
    float near_zero_fraction = 1.0f;
    bool reject_as_false_lock = true;
};

inline LLRQuality evaluatePreSyncLLR(const float* bits,
                                     size_t available_count,
                                     size_t max_count,
                                     float min_mean_abs = kMinPreSyncLLR,
                                     float near_zero_threshold = kNearZeroLLR,
                                     float max_near_zero_fraction = kMaxErasureLikeFraction) {
    LLRQuality quality;
    quality.count = std::min(available_count, max_count);
    if (!bits || quality.count == 0) {
        return quality;
    }

    float sum = 0.0f;
    for (size_t i = 0; i < quality.count; ++i) {
        const float llr_abs = std::abs(bits[i]);
        sum += llr_abs;
        if (llr_abs <= near_zero_threshold) {
            ++quality.near_zero_count;
        }
    }

    quality.mean_abs = sum / static_cast<float>(quality.count);
    quality.near_zero_fraction = static_cast<float>(quality.near_zero_count) /
                                 static_cast<float>(quality.count);
    // Reject on the population SHAPE, not the mean alone. Noise is zero-DOMINATED
    // (fraction > 0.50 — every measured noise lock reads 52-99%); a low mean with a low
    // near-zero fraction is a weak-but-REAL signal — exactly what LDPC exists to decode
    // (a mean-alone test shreds genuine 16QAM head frames at mean ~0.9). The
    // low-mean arm survives but requires erasure-like support (mean < min AND
    // fraction > 0.30) so a truly degenerate stream still short-circuits pre-LDPC.
    quality.reject_as_false_lock =
        quality.near_zero_fraction > kNoiseZeroDominatedFraction ||
        (quality.mean_abs < min_mean_abs &&
         quality.near_zero_fraction > max_near_zero_fraction);
    return quality;
}

inline bool invalidOFDMLTSTraining(bool is_ofdm,
                                   bool connected,
                                   float lts_signal_power,
                                   float lts_channel_mag) {
    if (!is_ofdm || !connected) {
        return false;
    }

    if (!std::isfinite(lts_signal_power) || !std::isfinite(lts_channel_mag)) {
        return true;
    }

    return lts_signal_power < kMinLTSSignalPower &&
           lts_channel_mag < kMinLTSChannelMagnitude;
}

// False group-start locks a connected search may make: one per hour of continuous searching
// (a probability budget, not a tuned threshold). The frame-structure group-start search and the
// light-LTS group-start significance test below both spend it per search pass.
inline constexpr double kConnectedFalseGroupStartsPerHour = 1.0;

inline double connectedSearchPassFalseLockBudget(size_t step_samples, double sample_rate_hz) {
    if (sample_rate_hz <= 0.0) return 0.0;
    return kConnectedFalseGroupStartsPerHour * static_cast<double>(step_samples) /
           (3600.0 * sample_rate_hz);
}

// NOISE LAW OF THE LIGHT-LTS SYNC SCORE (OFDMChirpWaveform::detectDataSync; BUG-NARROW-FIRST-
// ANCHOR-FALSE-FALLBACK). The score's noise tail is the Schmidl-Cox pair correlation: the
// normalized inner product of two one-symbol stretches of noise, each of n_sym = B_occ * T_sym
// independent complex samples when the receiver's noise fills exactly the signal's occupied band
// (an IF filter as narrow as the signal - the worst case; a wider noise band only lowers the
// score). So |rho|^2 ~ Beta(1, n_sym - 1): P(|rho| >= t) = (1 - t^2)^(n_sym - 1). The statistic
// is a moving sum one symbol long, correlated like 1 - |lag| / L, and the probability that its
// maximum over a search region of R symbols crosses t is (Pickands, H_1 = 1)
//   P(max >= t) ~= R * n_sym * t^2 * (1 - t^2)^(n_sym - 1).
// No fitted parameter. Measured (detectDataSync on band-limited noise, 2000 passes per point):
// 500 Hz (n_sym 23) P(>=0.50) 0.065 / P(>=0.55) 0.017 / P(>=0.60) 0.0015 against 0.083 / 0.020
// / 0.0036; wideband (n_sym 64.5) P(>=0.35) 0.011-0.016 / P(>=0.40) 0.0010 against 0.016 / 0.0013.
// CTest SignalPolicy pins the law against detectDataSync on noise.
inline double ltsPairNoiseExceedance(double t, double n_sym, double region_symbols) {
    if (!(t > 0.0) || n_sym <= 1.0 || region_symbols <= 0.0) return 1.0;
    if (t >= 1.0) return 0.0;
    const double t2 = t * t;
    return std::min(1.0, region_symbols * n_sym * t2 * std::pow(1.0 - t2, n_sym - 1.0));
}

// The score a lock needs before noise reaches it with probability at most `budget` per search:
// the smallest t in the law's falling tail with ltsPairNoiseExceedance(t) <= budget (bisection;
// the expression rises to its peak at t^2 = 1 / n_sym and falls monotonically after it).
inline float ltsPairNoiseThreshold(double n_sym, double region_symbols, double budget) {
    if (n_sym <= 1.0 || region_symbols <= 0.0 || !(budget > 0.0)) return 1.0f;
    double lo = std::sqrt(1.0 / n_sym), hi = 1.0;
    if (ltsPairNoiseExceedance(lo, n_sym, region_symbols) <= budget) return static_cast<float>(lo);
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);
        (ltsPairNoiseExceedance(mid, n_sym, region_symbols) > budget ? lo : hi) = mid;
    }
    return static_cast<float>(hi);
}

struct LightSyncThresholds {
    float min_confidence = 0.65f;
    float weak_floor = 0.55f;
    bool narrow_expected_window = false;
    float false_positive_window_reduction = 1.0f;
    float threshold_reduction_db = 0.0f;
};

inline constexpr uint64_t kConnectedOFDMLightSyncRelaxStreak = 5;
inline constexpr uint64_t kConnectedOFDMLightSyncRescueStreak = 8;
inline constexpr float kConnectedOFDMLightSyncRelaxFloor = 0.40f;
inline constexpr float kConnectedOFDMLightSyncRescueFloor = 0.35f;

// WARM contiguous-data position floor (sync audit §9.7). A coherent group-start
// frame in the warm narrow window is contiguous with a just-decoded chirp
// anchor (the descriptor), so its timing is already known — the cold 0.90 gate
// (which guards against stale-phase / high-false-alarm COLD acquisition) does
// not apply. The frame's own light LTS correlation is fade-variable (measured
// 0.55-0.91 on Good@20 seed 1); the narrow predicted window has tiny
// false-alarm volume, so acceptance is position + LDPC gated, floored just
// above the data-autocorrelation noise ceiling (~0.45; real faded group-start
// data sits at 0.52-0.61). Deeper fades (< floor) are processed at the predicted
// position (the WARM position gate); a miss there hands over to the group-start search.
inline constexpr float kWarmWindowCoherentFloor = 0.50f;

inline float deriveNarrowWindowMagnitudeThreshold(float wide_window_threshold,
                                                  size_t wide_window_samples,
                                                  size_t narrow_window_samples) {
    if (wide_window_threshold <= 0.0f ||
        wide_window_samples == 0 ||
        narrow_window_samples == 0 ||
        narrow_window_samples >= wide_window_samples) {
        return wide_window_threshold;
    }

    const float reduction_factor = static_cast<float>(wide_window_samples) /
                                   static_cast<float>(narrow_window_samples);
    const float threshold_reduction_db = 10.0f * std::log10(reduction_factor);
    const float magnitude_scale = std::pow(10.0f, threshold_reduction_db / 20.0f);
    return wide_window_threshold / magnitude_scale;
}

inline LightSyncThresholds lightSyncThresholds(bool is_coherent,
                                               bool is_narrowband,
                                               bool connected,
                                               uint64_t sync_reject_streak,
                                               bool narrow_expected_window = false,
                                               size_t wide_window_samples = 0,
                                               size_t narrow_window_samples = 0) {
    LightSyncThresholds thresholds;
    if (is_coherent) {
        thresholds.min_confidence = 0.90f;
        thresholds.weak_floor = 0.85f;
    } else if (is_narrowband) {
        thresholds.min_confidence = 0.50f;
        thresholds.weak_floor = 0.40f;
    } else if (connected) {
        thresholds.min_confidence = 0.52f;
        thresholds.weak_floor = 0.45f;
    }

    // Any bandwidth: the descriptor locates a 500 Hz group start as exactly as a wideband one.
    // Until 2026-12-11 the 500 Hz grid was excluded here (written 2026-05-20, when 500 Hz ran
    // differential DQPSK on its own 0.50 / 0.40 gate). Coherent since 2026-11-10, its QPSK frames
    // fell into the cold 0.90 gate above with no WARM position gate: a group-start member at a 0 dB
    // channel (light LTS ~0.30) was never acquired, and a light-anchored hole repair of member 1
    // was lost on every resend (BUG-NARROW-WARM-GROUP-START-COLD-GATE).
    if (connected && narrow_expected_window &&
        wide_window_samples > narrow_window_samples && narrow_window_samples > 0) {
        thresholds.narrow_expected_window = true;
        thresholds.false_positive_window_reduction =
            static_cast<float>(wide_window_samples) /
            static_cast<float>(narrow_window_samples);
        thresholds.threshold_reduction_db =
            10.0f * std::log10(thresholds.false_positive_window_reduction);
        if (is_coherent) {
            // Position + LDPC gated WARM acceptance for the
            // contiguous coherent group-start frame. NOT the √r narrowing law
            // (which over-relaxes 0.90→0.43, below the noise ceiling — see audit
            // §8.4); a noise-floor-aware floor justified by the predicted-window
            // context + downstream LDPC validation.
            thresholds.min_confidence = kWarmWindowCoherentFloor;
            thresholds.weak_floor = kWarmWindowCoherentFloor;
            return thresholds;
        }
        const float wide_threshold = thresholds.min_confidence;
        const float narrowed_threshold = deriveNarrowWindowMagnitudeThreshold(
            wide_threshold, wide_window_samples, narrow_window_samples);
        thresholds.min_confidence = narrowed_threshold;
        thresholds.weak_floor = std::min(thresholds.weak_floor, narrowed_threshold);
        return thresholds;
    }

    if (!is_coherent && connected &&
        sync_reject_streak >= kConnectedOFDMLightSyncRelaxStreak) {
        const float extra_relax = std::min(
            0.12f,
            0.02f * static_cast<float>(
                sync_reject_streak - (kConnectedOFDMLightSyncRelaxStreak - 1)));
        thresholds.min_confidence = std::max(
            kConnectedOFDMLightSyncRelaxFloor,
            thresholds.min_confidence - extra_relax);
    }

    if (!is_coherent && connected && !is_narrowband &&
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

inline LightSyncDecision evaluateLightSyncCandidate(bool found,
                                                    float correlation,
                                                    bool is_coherent,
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
            !is_coherent &&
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
    //      manufactures a phantom CFO. Gated at EVERY stage, INCLUDING the connected=false PING,
    //      so the phantom never ESTABLISHES in `known` — the root the connected-only clamp could
    //      not reach (by the time we are connected the PING already poisoned `known`).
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
// high corr while tracked ~= 0), the per-frame LTS refine is gated off on
// fading (channel_equalizer_lts cv >= 0.20), and the poisoned seed propagates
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
