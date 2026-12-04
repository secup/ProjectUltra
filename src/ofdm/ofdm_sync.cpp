// OFDM training-symbol CFO estimate (part of OFDMDemodulator::Impl)
//
// The Schmidl-Cox preamble search, its correlation helpers, coarse CFO and LTS
// timing refinement were deleted 2026-12-04 (REMOVAL_BACKLOG R3): only the test-only
// self-synchronizing OFDMDemodulator::process() reached them. Production frames are
// found by OFDMChirpWaveform (chirp / warm LTS / frame structure) and demodulated by
// processPresynced(), which can still call the estimator below.

#define _USE_MATH_DEFINES
#include <cmath>
#include "demodulator_impl.hpp"
#include "ultra/logging.hpp"
#include <algorithm>

namespace ultra {

// =============================================================================
// CFO ESTIMATION FROM TRAINING SYMBOLS (for chirp-sync mode)
// =============================================================================
//
// Uses SYMBOL-TO-SYMBOL correlation (not CP correlation).
// Training symbols are identical, so correlating sym1 with sym2 gives CFO phase.
//
// This method is ROBUST to multipath because:
// - Both symbols experience the same channel distortion
// - The distortion cancels out in the correlation
// - Only the CFO-induced phase rotation remains
//
// Phase difference = 2π × CFO × T_symbol
// where T_symbol = (fft_size + cp_len) / sample_rate
//
float OFDMDemodulator::Impl::estimateCFOFromTraining(const float* samples, size_t num_symbols, float coarse_cfo_hz) {
    if (num_symbols < 2) {
        LOG_SYNC(DEBUG, "CFO estimation needs at least 2 training symbols, got %zu", num_symbols);
        return 0.0f;
    }

    size_t fft_len = config.fft_size;
    size_t cp_len = config.getCyclicPrefix();
    size_t sym_len = symbol_samples;  // CP + FFT + guard

    // Need at least 2 symbols
    size_t total_samples = 2 * sym_len;

    // IMPORTANT: Must downconvert to baseband BEFORE correlating!
    // A Hilbert (analytic) signal stays at passband frequency, and a
    // passband correlation would see carrier phase rotation (fc × T_symbol),
    // which is NOT CFO - it's just normal carrier phase advance.
    //
    // Solution: Use a local mixer to downconvert to baseband, then correlate.
    // The mixer runs at center_freq, same as TX used for upconversion.

    NCO local_mixer(config.center_freq, config.sample_rate);

    // Phase increment for coarse CFO correction (if provided)
    float cfo_phase_inc = -2.0f * M_PI * coarse_cfo_hz / config.sample_rate;
    float cfo_phase = 0.0f;

    // Downconvert both symbols to baseband, applying coarse CFO correction
    std::vector<Complex> baseband(total_samples);
    for (size_t i = 0; i < total_samples; ++i) {
        Complex osc = local_mixer.next();
        Complex mixed = samples[i] * std::conj(osc);

        // Apply coarse CFO correction if provided (two-stage CFO)
        if (std::abs(coarse_cfo_hz) > 0.01f) {
            Complex cfo_corr(std::cos(cfo_phase), std::sin(cfo_phase));
            mixed *= cfo_corr;
            cfo_phase += cfo_phase_inc;
        }

        baseband[i] = mixed;
    }

    // Symbol-to-symbol correlation at BASEBAND:
    // Correlate symbol 1 with symbol 2
    // Symbol 1: samples [0, sym_len)
    // Symbol 2: samples [sym_len, 2*sym_len)
    //
    // For best results, correlate just the FFT portion (skip CP and guard)
    // Symbol 1 FFT: [cp_len, cp_len + fft_len)
    // Symbol 2 FFT: [sym_len + cp_len, sym_len + cp_len + fft_len)

    Complex P(0.0f, 0.0f);
    float E1 = 0.0f, E2 = 0.0f;

    size_t s1_start = cp_len;                    // Symbol 1 FFT start
    size_t s2_start = sym_len + cp_len;          // Symbol 2 FFT start

    for (size_t i = 0; i < fft_len; ++i) {
        if (s1_start + i < baseband.size() && s2_start + i < baseband.size()) {
            Complex z1 = baseband[s1_start + i];
            Complex z2 = baseband[s2_start + i];
            P += std::conj(z1) * z2;
            E1 += std::norm(z1);
            E2 += std::norm(z2);
        }
    }

    // Normalize and check quality
    float corr_mag = std::abs(P) / std::sqrt(E1 * E2 + 1e-10f);

    if (corr_mag < 0.3f) {
        LOG_SYNC(WARN, "CFO estimation: low correlation (%.3f) - training symbols may be corrupted", corr_mag);
        return 0.0f;
    }

    // Phase is due to CFO over one symbol period
    // Symbol period = (fft_len + cp_len + guard) / fs = sym_len / fs
    float phase = std::atan2(P.imag(), P.real());

    // CFO = phase × fs / (2π × sym_len)
    // Note: We use sym_len (full symbol including guard) because that's the
    // actual time between corresponding samples in sym1 and sym2
    float cfo_hz = phase * config.sample_rate / (2.0f * M_PI * sym_len);

    // Maximum unambiguous CFO = fs / (2 × sym_len)
    // For sym_len=592 at 48kHz: max_cfo = 48000/(2×592) = 40.5 Hz
    // For sym_len=1184 at 48kHz: max_cfo = 48000/(2×1184) = 20.3 Hz
    float max_cfo = config.sample_rate / (2.0f * sym_len);

    if (std::abs(coarse_cfo_hz) > 0.01f) {
        LOG_SYNC(INFO, "Residual CFO from training: phase=%.3f rad (%.1f°), corr=%.3f, residual=%.1f Hz (coarse=%.1f Hz)",
                 phase, phase * 180.0f / M_PI, corr_mag, cfo_hz, coarse_cfo_hz);
    } else {
        LOG_SYNC(INFO, "CFO from training symbols: phase=%.3f rad (%.1f°), corr=%.3f, CFO=%.1f Hz (max ±%.1f Hz)",
                 phase, phase * 180.0f / M_PI, corr_mag, cfo_hz, max_cfo);
    }

    // Clamp to unambiguous range
    cfo_hz = std::max(-max_cfo, std::min(max_cfo, cfo_hz));

    return cfo_hz;
}

} // namespace ultra
