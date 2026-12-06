#pragma once

// Soft demapping functions for OFDM demodulator
// Computes LLRs (log-likelihood ratios) for various modulation schemes

#include "ultra/types.hpp"
#include "demodulator_constants.hpp"
#include <cmath>
#include <cstdlib>
#include <vector>
#include <array>
#include <algorithm>

namespace ultra {
namespace soft_demap {

using namespace demod_constants;

// =============================================================================
// LLR CLIPPING
// =============================================================================

inline float clipLLR(float llr) {
    float clipped = std::max(-MAX_LLR, std::min(MAX_LLR, llr));
    // Apply minimum magnitude while preserving sign
    if (std::abs(clipped) < MIN_LLR_MAG) {
        clipped = (clipped >= 0) ? MIN_LLR_MAG : -MIN_LLR_MAG;
    }
    return clipped;
}


// =============================================================================
// COHERENT MODULATION DEMAPPERS
// =============================================================================

// BPSK: -1 maps to bit 0, +1 maps to bit 1
// LLR convention: negative = bit 1, positive = bit 0
inline float demapBPSK(Complex sym, float noise_var) {
    return clipLLR(-2.0f * sym.real() / noise_var);
}

// QPSK: I and Q are independent BPSK channels
inline std::vector<float> demapQPSK(Complex sym, float noise_var) {
    float scale = -2.0f * QPSK_SCALE / noise_var;
    return {clipLLR(sym.real() * scale), clipLLR(sym.imag() * scale)};
}

// Coherent 8PSK max-log metrics for the LDPC demapper (demap8PSK). Keep this
// calculation in one place: any other consumer of the 8PSK posterior metric must
// call it rather than carry a private copy that can silently drift apart.
inline std::array<float, 3> psk8MaxLogDistanceDeltas(Complex sym) {
    static constexpr int gray_bits[8] = {0, 1, 3, 2, 6, 7, 5, 4};
    static const float pi = 3.14159265358979f;

    float dist_sq[8];
    for (int i = 0; i < 8; ++i) {
        const float angle = i * (pi / 4.0f) + pi / 8.0f;
        const Complex ref(std::cos(angle), std::sin(angle));
        const Complex diff = sym - ref;
        dist_sq[i] = std::norm(diff);
    }

    std::array<float, 3> deltas{};
    for (int bit = 0; bit < 3; ++bit) {
        const int mask = 1 << (2 - bit);
        float min_d0 = 1.0e30f;
        float min_d1 = 1.0e30f;
        for (int i = 0; i < 8; ++i) {
            if (gray_bits[i] & mask) {
                min_d1 = std::min(min_d1, dist_sq[i]);
            } else {
                min_d0 = std::min(min_d0, dist_sq[i]);
            }
        }
        deltas[bit] = min_d1 - min_d0;
    }
    return deltas;
}

// soft_demap's coherent scalar demappers receive the post-equalizer variance of
// ONE real component. For circular complex noise with per-real variance sigma^2,
// max-log is
//
//   log P(b=0|y)/P(b=1|y) ~= (d1^2 - d0^2) / (2 sigma^2).
//
// The 8PSK coefficient used here is 2 (i.e. 2/sigma^2), while the dimensionally
// correct per-real-variance coefficient is 0.5. An 800-frame Good@20 comparison of the
// two was exactly tied: normalized min-sum is largely invariant to a uniform LLR scale.
constexpr float kPsk8MaxLogCoefficient = 2.0f;

inline std::array<float, 3> demap8PSKUnclipped(
    Complex sym, float noise_var, float max_log_coeff = kPsk8MaxLogCoefficient) {
    const float scale = max_log_coeff /
                        std::max(noise_var, MIN_CARRIER_NOISE_VAR);
    const auto deltas = psk8MaxLogDistanceDeltas(sym);
    return {scale * deltas[0], scale * deltas[1], scale * deltas[2]};
}

// Coherent 8PSK soft demapping. This is the absolute-phase version of the
// differential D8PSK Gray constellation: same 22.5 degree offset and same
// bit mapping, but no previous-symbol multiplication.
inline std::vector<float> demap8PSK(Complex sym, float noise_var) {
    const auto raw = demap8PSKUnclipped(sym, noise_var);
    std::vector<float> llrs;
    llrs.reserve(raw.size());
    for (float llr : raw) {
        llrs.push_back(clipLLR(llr));
    }

    return llrs;
}

// 16-QAM soft demapping with correct LLR signs
// Gray code: levels[] = {-3, -1, 3, 1} for bits 00,01,10,11
inline std::vector<float> demapQAM16(Complex sym, float noise_var) {
    std::vector<float> llrs(4);
    float I = sym.real();
    float Q = sym.imag();
    float scale = 2.0f / noise_var;

    // I bits (bits 3,2 of 4-bit word)
    llrs[0] = clipLLR(-scale * I);                      // bit3 (MSB): sign
    llrs[1] = clipLLR(scale * (std::abs(I) - QAM16_THRESHOLD));  // bit2: outer/inner

    // Q bits (bits 1,0 of 4-bit word)
    llrs[2] = clipLLR(-scale * Q);                      // bit1 (MSB): sign
    llrs[3] = clipLLR(scale * (std::abs(Q) - QAM16_THRESHOLD));  // bit0: outer/inner

    return llrs;
}

// 32-QAM BRUTE-FORCE soft demapping (max-log-MAP)
// 8×4 grid: 8 Q levels × 4 I levels = 32 points
inline std::vector<float> demapQAM32(Complex sym, float noise_var) {
    // I levels (2 bits): Gray code 00→-3, 01→-1, 11→+1, 10→+3
    static const float I_LEVELS[4] = {-3, -1, 1, 3};
    static const int I_GRAY[4] = {0, 1, 3, 2};

    // Q levels (3 bits): Gray code
    static const float Q_LEVELS[8] = {-7, -5, -3, -1, 1, 3, 5, 7};
    static const int Q_GRAY[8] = {0, 1, 3, 2, 6, 7, 5, 4};

    // Build constellation with bit mappings (static initialization)
    struct Point {
        Complex pos;
        int bits;
    };
    // Built once, thread-safely (a function-local static's initializer runs exactly once).
    struct Table {
        Point p[32];
    };
    static const Table table = [&] {
        Table built{};
        for (int qi = 0; qi < 8; ++qi) {
            for (int ii = 0; ii < 4; ++ii) {
                int idx = qi * 4 + ii;
                built.p[idx].pos = Complex(I_LEVELS[ii] * QAM32_SCALE,
                                           Q_LEVELS[qi] * QAM32_SCALE);
                built.p[idx].bits = (Q_GRAY[qi] << 2) | I_GRAY[ii];
            }
        }
        return built;
    }();
    const Point* constellation = table.p;

    std::vector<float> llrs(5);
    float scale_factor = 2.0f / noise_var;

    // For each bit position, find minimum distance to points with bit=0 and bit=1
    for (int b = 0; b < 5; ++b) {
        int bit_mask = 1 << (4 - b);
        float min_dist_0 = 1e10f;
        float min_dist_1 = 1e10f;

        for (int i = 0; i < 32; ++i) {
            Complex diff = sym - constellation[i].pos;
            float dist_sq = diff.real() * diff.real() + diff.imag() * diff.imag();

            if (constellation[i].bits & bit_mask) {
                if (dist_sq < min_dist_1) min_dist_1 = dist_sq;
            } else {
                if (dist_sq < min_dist_0) min_dist_0 = dist_sq;
            }
        }

        llrs[b] = clipLLR(scale_factor * (min_dist_1 - min_dist_0));
    }

    return llrs;
}

// 64-QAM soft demapping
inline std::vector<float> demapQAM64(Complex sym, float noise_var) {
    std::vector<float> llrs(6);
    float I = sym.real();
    float Q = sym.imag();
    float scale = 2.0f / noise_var;

    // I bits (bits 5,4,3 of 6-bit word)
    llrs[0] = clipLLR(-scale * I);
    llrs[1] = clipLLR(scale * (std::abs(I) - QAM64_D4));
    llrs[2] = clipLLR(scale * (std::abs(std::abs(I) - QAM64_D4) - QAM64_D2));

    // Q bits (bits 2,1,0 of 6-bit word)
    llrs[3] = clipLLR(-scale * Q);
    llrs[4] = clipLLR(scale * (std::abs(Q) - QAM64_D4));
    llrs[5] = clipLLR(scale * (std::abs(std::abs(Q) - QAM64_D4) - QAM64_D2));

    return llrs;
}

// 256-QAM soft demapping
inline std::vector<float> demapQAM256(Complex sym, float noise_var) {
    std::vector<float> llrs(8);
    float I = sym.real();
    float Q = sym.imag();
    float scale = 2.0f / noise_var;

    // I bits (bits 7,6,5,4 of 8-bit word)
    llrs[0] = clipLLR(-scale * I);
    llrs[1] = clipLLR(scale * (std::abs(I) - QAM256_D8));
    llrs[2] = clipLLR(scale * (std::abs(std::abs(I) - QAM256_D8) - QAM256_D4));
    llrs[3] = clipLLR(scale * (std::abs(std::abs(std::abs(I) - QAM256_D8) - QAM256_D4) - QAM256_D2));

    // Q bits (bits 3,2,1,0 of 8-bit word)
    llrs[4] = clipLLR(-scale * Q);
    llrs[5] = clipLLR(scale * (std::abs(Q) - QAM256_D8));
    llrs[6] = clipLLR(scale * (std::abs(std::abs(Q) - QAM256_D8) - QAM256_D4));
    llrs[7] = clipLLR(scale * (std::abs(std::abs(std::abs(Q) - QAM256_D8) - QAM256_D4) - QAM256_D2));

    return llrs;
}

// =============================================================================
// CHANNEL ESTIMATION ERROR MARGIN HELPER
// =============================================================================

inline float getCEErrorMargin(Modulation mod) {
    switch (mod) {
        case Modulation::DBPSK:
        case Modulation::DQPSK:
            return CE_MARGIN_BPSK_QPSK;
        case Modulation::BPSK:
        case Modulation::QPSK:
            return CE_MARGIN_BPSK_QPSK;
        case Modulation::D8PSK:
            return CE_MARGIN_8PSK;
        case Modulation::QAM8:
            return CE_MARGIN_8PSK;
        case Modulation::QAM16:
            return CE_MARGIN_QAM16;
        case Modulation::QAM32:
            return CE_MARGIN_QAM32;
        case Modulation::QAM64:
            return CE_MARGIN_QAM64;
        case Modulation::QAM256:
            return CE_MARGIN_QAM256;
        default:
            return CE_MARGIN_BPSK_QPSK;
    }
}

} // namespace soft_demap
} // namespace ultra
