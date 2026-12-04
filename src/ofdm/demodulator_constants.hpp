#pragma once

// Demodulator constants - centralized for maintainability
// All magic numbers from demodulator.cpp extracted here

#include <cstddef>

namespace ultra {
namespace demod_constants {

// =============================================================================
// LDPC
// =============================================================================
constexpr size_t LDPC_BLOCK_SIZE = 648;

// =============================================================================
// LLR LIMITS
// =============================================================================
// LLR clipping to prevent overconfident decisions
// On fading channels, channel estimation errors can produce huge LLRs
// that are confidently WRONG. Clipping allows LDPC to correct them.
// Value of 20.0 allows proper soft information at high SNR while still
// preventing runaway values on fading channels.
constexpr float MAX_LLR = 20.0f;

// Minimum LLR magnitude — keep very small to avoid numerical issues
// but allow near-zero LLRs for faded carriers (soft erasure).
// A large floor (e.g. 0.5) forces random-sign weak decisions on faded carriers
// instead of letting LDPC treat them as erasures.
constexpr float MIN_LLR_MAG = 0.01f;

// =============================================================================
// PILOT SEQUENCE
// =============================================================================
constexpr uint32_t PILOT_RNG_SEED = 0x50494C54;  // "PILT" in ASCII

// =============================================================================
// FREQUENCY OFFSET TRACKING
// =============================================================================
constexpr float FREQ_OFFSET_ALPHA = 0.3f;  // Smoothing factor for tracking (after lock)
constexpr int CFO_ACQUISITION_SYMBOLS = 10;  // Use fast alpha for first N symbols
constexpr float MAX_CFO_HZ = 90.0f;  // Clamp of the pilot CFO tracker

// =============================================================================
// TIMING RECOVERY
// =============================================================================
constexpr float TIMING_ALPHA = 0.3f;  // Smoothing factor for timing estimate

// =============================================================================
// CHANNEL ESTIMATION
// =============================================================================
// Phase difference threshold for interpolation vs nearest-pilot
constexpr float PHASE_INTERPOLATION_THRESHOLD = 1.5708f;  // π/2 = 90°

// Default SNR assumption for first symbol (15 dB = 31.6 linear)
constexpr float DEFAULT_SNR_LINEAR = 31.6f;

// RX-local hard-erasure floor. gamma_k = |H_k|^2 / sigma^2 is measured from
// the current frame's LTS and per-symbol pilot tracking. Hardware Watterson
// Good/Moderate showed -3 dB still carries useful LDPC soft information; hard
// erasure is justified only when the bit channel is effectively noise. Below
// -6 dB, DQPSK differential evidence is dominated by reference noise, so LLR=0
// is safer than signed but misleading evidence.
constexpr float RX_ERASURE_GAMMA_FLOOR_LINEAR = 0.25f;  // -6.02 dB

// Per-carrier adaptive LLR scaling: variance-to-noise inflation factor
// Higher = more aggressive noise inflation for unstable carriers
// norm_var = carrier_eq_mag_var / carrier_eq_mag_ema² measures relative instability
// nv *= (1 + K * norm_var): stable carriers (norm_var≈0) unchanged, fading carriers inflated
constexpr float CARRIER_ADAPTIVE_K = 10.0f;

// =============================================================================
// SOFT DEMAPPING
// =============================================================================
// QAM normalization factors
constexpr float QPSK_SCALE = 0.7071067811865476f;  // 1/sqrt(2)
constexpr float QAM16_THRESHOLD = 0.6324555320336759f;  // 2/sqrt(10)
constexpr float QAM32_SCALE = 0.1961161351381840f;  // 1/sqrt(26)
constexpr float QAM64_D2 = 0.3086067f;  // 2/sqrt(42)
constexpr float QAM64_D4 = 0.6172134f;  // 4/sqrt(42)
constexpr float QAM256_D2 = 0.1290994f;  // 2/sqrt(170)
constexpr float QAM256_D4 = 0.2581989f;  // 4/sqrt(170)
constexpr float QAM256_D8 = 0.5163978f;  // 8/sqrt(170)

// =============================================================================
// CHANNEL ESTIMATION ERROR MARGINS
// =============================================================================
// For higher-order modulations, add channel estimation error margin
// Residual CE error acts like additional noise
constexpr float CE_MARGIN_BPSK_QPSK = 1.0f;
constexpr float CE_MARGIN_8PSK = 1.1f;
constexpr float CE_MARGIN_QAM16 = 1.2f;
constexpr float CE_MARGIN_QAM32 = 1.5f;
constexpr float CE_MARGIN_QAM64 = 1.8f;
constexpr float CE_MARGIN_QAM256 = 2.5f;

// =============================================================================
// ADAPTIVE EQUALIZER
// =============================================================================
constexpr float ADAPTIVE_EQ_P_MIN = 0.001f;
constexpr float ADAPTIVE_EQ_P_MAX = 1000.0f;

// Noise variance limits for soft demapping
constexpr float MIN_CARRIER_NOISE_VAR = 1e-6f;
constexpr float MAX_CARRIER_NOISE_VAR = 100.0f;

// =============================================================================
// CONSTELLATION DISPLAY
// =============================================================================
constexpr size_t MAX_CONSTELLATION_SYMBOLS = 500;

} // namespace demod_constants
} // namespace ultra
