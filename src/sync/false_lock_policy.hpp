#pragma once

// False-lock rejection after a sync: a frame whose soft bits (pre-decode LLR population) or
// LTS training (connected OFDM) show no signal is dropped before the FEC runs. Part of the
// signal policy (sync/signal_policy.hpp includes every part).

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ultra {
namespace sync {
namespace signal_policy {

inline constexpr float kMinLLRForSingleCWDecode = 1.5f;
inline constexpr float kMinLLRForEscalation = 1.5f;
inline constexpr float kMinPreSyncLLR = 1.5f;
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

inline constexpr float kMinLTSSignalPower = 1.0e-3f;
inline constexpr float kMinLTSChannelMagnitude = 5.0e-2f;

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

}  // namespace signal_policy
}  // namespace sync
}  // namespace ultra
