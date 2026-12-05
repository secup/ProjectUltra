#pragma once
// The coherent OFDM constellations and their bit labels: bits -> symbol, as the transmitter sends
// them (OFDMModulator) and as anything that must agree with it computes them (the BICM mutual-
// information tables in bicm_mi_table.hpp, tools/gen_bicm_mi.cpp). One definition: the decision
// geometry in dd_evm_model.hpp and the demappers in soft_demap.hpp must describe these points.
#include <vector>
#include <cmath>
#include <cstdint>
#include "ultra/types.hpp"

namespace ultra {
namespace ofdm_constellation {

// Gray-coded BPSK
inline constexpr Complex BPSK_MAP[] = {
    Complex(-1, 0), Complex(1, 0)
};

// Gray-coded QPSK
inline constexpr float QPSK_SCALE = 0.7071067811865476f; // 1/sqrt(2)
inline const Complex QPSK_MAP[] = {
    Complex(-QPSK_SCALE, -QPSK_SCALE),  // 00
    Complex(-QPSK_SCALE,  QPSK_SCALE),  // 01
    Complex( QPSK_SCALE, -QPSK_SCALE),  // 10
    Complex( QPSK_SCALE,  QPSK_SCALE),  // 11
};

// Gray-coded 16-QAM
inline constexpr float QAM16_SCALE = 0.3162277660168379f; // 1/sqrt(10)
inline Complex qam16_point(int bits) {
    // Gray code mapping
    static const float levels[] = {-3, -1, 3, 1};
    int i_bits = (bits >> 2) & 0x3;
    int q_bits = bits & 0x3;
    return Complex(levels[i_bits] * QAM16_SCALE, levels[q_bits] * QAM16_SCALE);
}

inline Complex qam8_point(int bits) {
    // Coherent 8PSK uses the same Gray phase ordering as the differential
    // D8PSK rung, but referenced to the absolute pilot/LTS phase.
    static const int data_to_phase[8] = {0, 1, 3, 2, 7, 6, 4, 5};
    static const float pi = 3.14159265358979f;
    const float angle = data_to_phase[bits & 7] * (pi / 4.0f) + pi / 8.0f;
    return Complex(std::cos(angle), std::sin(angle));
}

// 32-QAM rectangular constellation (5 bits per symbol)
// Uses 8×4 grid: 8 Q levels × 4 I levels = 32 points
// Gray-coded for minimum bit errors on adjacent symbol errors
//
// Bit mapping:
//   b4b3b2: Q position (3 bits, Gray coded for 8 levels)
//   b1b0: I position (2 bits, Gray coded for 4 levels)
//
// Average power calculation:
// I variance: (9+1+1+9)/4 × scale² = 5 × scale²
// Q variance: (49+25+9+1+1+9+25+49)/8 × scale² = 21 × scale²
// Total: 26 × scale² = 1 → scale = 1/sqrt(26)
inline Complex qam32_point(int bits) {
    constexpr float QAM32_SCALE = 0.1961161351381840f;  // 1/sqrt(26) for unit average power

    // Gray-coded I levels (2 bits): 00→-3, 01→-1, 11→+1, 10→+3
    static const float I_LEVELS[4] = {-3, -1, 1, 3};
    static const int I_GRAY[4] = {0, 1, 3, 2};  // Gray decode: 00→0, 01→1, 11→2, 10→3

    // Gray-coded Q levels (3 bits): 000→-7, 001→-5, 011→-3, 010→-1, 110→+1, 111→+3, 101→+5, 100→+7
    static const float Q_LEVELS[8] = {-7, -5, -3, -1, 1, 3, 5, 7};
    static const int Q_GRAY[8] = {0, 1, 3, 2, 6, 7, 5, 4};  // Gray decode

    int q_bits = (bits >> 2) & 0x7;  // bits 4,3,2
    int i_bits = bits & 0x3;         // bits 1,0

    // Find actual Q and I indices from Gray code
    int q_idx = 0, i_idx = 0;
    for (int i = 0; i < 4; ++i) if (I_GRAY[i] == i_bits) { i_idx = i; break; }
    for (int i = 0; i < 8; ++i) if (Q_GRAY[i] == q_bits) { q_idx = i; break; }

    return Complex(I_LEVELS[i_idx] * QAM32_SCALE, Q_LEVELS[q_idx] * QAM32_SCALE);
}

// Map bits to constellation point
inline Complex mapBits(uint32_t bits, Modulation mod) {
    switch (mod) {
        case Modulation::BPSK:
            return BPSK_MAP[bits & 1];
        case Modulation::QPSK:
            return QPSK_MAP[bits & 3];
        case Modulation::QAM8:
            return qam8_point(bits & 0x7);
        case Modulation::QAM16:
            return qam16_point(bits & 0xF);
        case Modulation::QAM32:
            return qam32_point(bits & 0x1F);
        case Modulation::QAM64: {
            // 64-QAM: 6 bits -> I(3 bits) + Q(3 bits)
            static const float levels[] = {-7, -5, -1, -3, 7, 5, 1, 3};
            static const float scale = 0.1543033499620919f;  // 1/sqrt(42)
            int i_bits = (bits >> 3) & 0x7;
            int q_bits = bits & 0x7;
            return Complex(levels[i_bits] * scale, levels[q_bits] * scale);
        }
        case Modulation::QAM256: {
            // 256-QAM: 8 bits -> I(4 bits) + Q(4 bits)
            // Gray-coded: {-15,-13,-9,-11,-1,-3,-7,-5,15,13,9,11,1,3,7,5}
            static const float levels[] = {-15,-13,-9,-11,-1,-3,-7,-5,15,13,9,11,1,3,7,5};
            static const float scale = 0.0645497224367903f;  // 1/sqrt(170) for unit power
            int i_bits = (bits >> 4) & 0xF;
            int q_bits = bits & 0xF;
            return Complex(levels[i_bits] * scale, levels[q_bits] * scale);
        }
        default:
            return QPSK_MAP[bits & 3];
    }
}


// The transmitter's constellation as a point list (index = label, mapBits over every label), built
// once per modulation. A modulation without a map of its own (mapBits' default) is QPSK's.
inline const std::vector<Complex>& points(Modulation mod) {
    auto build = [](Modulation m) {
        const uint32_t n = 1u << getBitsPerSymbol(m);
        std::vector<Complex> p(n);
        for (uint32_t b = 0; b < n; ++b) p[b] = mapBits(b, m);
        return p;
    };
    static const std::vector<Complex> bpsk = build(Modulation::BPSK), qpsk = build(Modulation::QPSK),
                                      qam8 = build(Modulation::QAM8), qam16 = build(Modulation::QAM16),
                                      qam32 = build(Modulation::QAM32), qam64 = build(Modulation::QAM64),
                                      qam256 = build(Modulation::QAM256);
    switch (mod) {
        case Modulation::BPSK: return bpsk;
        case Modulation::QAM8: return qam8;
        case Modulation::QAM16: return qam16;
        case Modulation::QAM32: return qam32;
        case Modulation::QAM64: return qam64;
        case Modulation::QAM256: return qam256;
        default: return qpsk;
    }
}

// The hard decision: the transmitter's point nearest to sym (Euclidean). One rule for every
// constellation - square and rectangular QAM, 8PSK - with the transmitter's exact point values.
inline Complex nearestPoint(Complex sym, Modulation mod) {
    const auto& p = points(mod);
    Complex best = p[0];
    float best_d = std::norm(sym - p[0]);
    for (size_t i = 1; i < p.size(); ++i) {
        const float d = std::norm(sym - p[i]);
        if (d < best_d) {
            best_d = d;
            best = p[i];
        }
    }
    return best;
}

}  // namespace ofdm_constellation
}  // namespace ultra
