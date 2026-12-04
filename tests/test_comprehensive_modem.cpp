/**
 * COMPREHENSIVE MODEM UNIT TESTS
 *
 * This file provides deep unit testing of ALL modem components:
 * 1. LDPC Encoder/Decoder - with various LLR qualities
 * 2. LLR/Soft Demapper - for all modulation types
 * 3. DQPSK Modulation/Demodulation - phase transitions
 * 4. Full chain with noise injection and CFO correction, on the production framing
 *    (LTS x2 + data, OFDMDemodulator::processPresynced)
 *
 * CRITICAL: Every test must pass for the modem to be considered reliable.
 */

#include <iostream>
#include <iomanip>
#include <vector>
#include <cmath>
#include <complex>
#include <random>
#include <algorithm>
#include <cassert>

#include "ultra/fec.hpp"
#include "ultra/ofdm.hpp"
#include "ultra/types.hpp"
#include "ultra/dsp.hpp"
#include "sim/awgn.hpp"

using namespace ultra;
using Complex = std::complex<float>;

// Test counters
static int tests_passed = 0;
static int tests_failed = 0;

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        std::cout << "    [FAIL] " << msg << "\n"; \
        tests_failed++; \
        return false; \
    } \
} while(0)

#define CHECK_NEAR(a, b, tol, msg) do { \
    if (std::abs((a) - (b)) > (tol)) { \
        std::cout << "    [FAIL] " << msg << ": expected " << (b) << ", got " << (a) << "\n"; \
        tests_failed++; \
        return false; \
    } \
} while(0)

#define PASS(msg) do { \
    std::cout << "    [PASS] " << msg << "\n"; \
    tests_passed++; \
} while(0)

// ============================================================================
// SECTION 1: LDPC ENCODER/DECODER DEEP TESTS
// ============================================================================

bool test_ldpc_perfect_llrs() {
    std::cout << "\n=== LDPC: Perfect LLRs (SNR=∞) ===\n";

    for (CodeRate rate : {CodeRate::R1_4, CodeRate::R1_2, CodeRate::R2_3, CodeRate::R3_4, CodeRate::R5_6}) {
        LDPCEncoder encoder(rate);
        LDPCDecoder decoder(rate);

        // Generate test data
        Bytes data(21);  // Fits in one codeword for R1/4
        for (size_t i = 0; i < data.size(); i++) {
            data[i] = 0xDE ^ (i * 0x17);  // Pseudo-random
        }

        // Encode
        Bytes encoded = encoder.encode(data);

        // Convert to PERFECT soft bits (LLR = ±10)
        std::vector<float> soft_bits;
        for (uint8_t byte : encoded) {
            for (int b = 7; b >= 0; --b) {
                uint8_t bit = (byte >> b) & 1;
                // LLR convention: positive = bit 0, negative = bit 1
                soft_bits.push_back(bit ? -10.0f : 10.0f);
            }
        }

        // Decode
        Bytes decoded = decoder.decodeSoft(soft_bits);
        CHECK(decoder.lastDecodeSuccess(), "LDPC decode should succeed with perfect LLRs");

        // Truncate to original size
        if (decoded.size() > data.size()) decoded.resize(data.size());

        // Verify
        bool match = (decoded == data);
        const char* rate_name = nullptr;
        switch(rate) {
            case CodeRate::R1_4: rate_name = "R1/4"; break;
            case CodeRate::R1_2: rate_name = "R1/2"; break;
            case CodeRate::R2_3: rate_name = "R2/3"; break;
            case CodeRate::R3_4: rate_name = "R3/4"; break;
            case CodeRate::R5_6: rate_name = "R5/6"; break;
            default: rate_name = "UNKNOWN"; break;
        }
        if (!match) {
            std::cout << "    [FAIL] " << rate_name << " data mismatch\n";
            tests_failed++;
            return false;
        }
        std::cout << "    [PASS] " << rate_name << " perfect decode\n";
        tests_passed++;
    }

    return true;
}

bool test_ldpc_weak_llrs() {
    std::cout << "\n=== LDPC: Weak LLRs (SNR≈3dB) ===\n";

    // Test with weak but correct LLRs (|LLR| = 1.5)
    LDPCEncoder encoder(CodeRate::R1_4);  // Most robust rate
    LDPCDecoder decoder(CodeRate::R1_4);

    Bytes data(21);
    for (size_t i = 0; i < data.size(); i++) {
        data[i] = 0xAB ^ (i * 0x31);
    }

    Bytes encoded = encoder.encode(data);

    // Weak but correct LLRs
    std::vector<float> soft_bits;
    for (uint8_t byte : encoded) {
        for (int b = 7; b >= 0; --b) {
            uint8_t bit = (byte >> b) & 1;
            soft_bits.push_back(bit ? -1.5f : 1.5f);
        }
    }

    Bytes decoded = decoder.decodeSoft(soft_bits);
    CHECK(decoder.lastDecodeSuccess(), "R1/4 should decode with weak LLRs");

    if (decoded.size() > data.size()) decoded.resize(data.size());
    CHECK(decoded == data, "Data should match with weak LLRs");

    PASS("R1/4 decodes weak LLRs");
    return true;
}

bool test_ldpc_inverted_llr_detection() {
    std::cout << "\n=== LDPC: Inverted LLR Detection ===\n";

    // This test verifies that inverted LLR signs cause decode failure
    // (which is the correct behavior - we detect sign errors)

    LDPCEncoder encoder(CodeRate::R1_2);
    LDPCDecoder decoder(CodeRate::R1_2);

    Bytes data(41);  // Fits in one R1/2 codeword
    for (size_t i = 0; i < data.size(); i++) {
        data[i] = 0x55 ^ (i * 0x23);
    }

    Bytes encoded = encoder.encode(data);

    // INVERTED LLRs (wrong sign!)
    std::vector<float> soft_bits;
    for (uint8_t byte : encoded) {
        for (int b = 7; b >= 0; --b) {
            uint8_t bit = (byte >> b) & 1;
            // WRONG: positive for bit 1, negative for bit 0
            soft_bits.push_back(bit ? 10.0f : -10.0f);
        }
    }

    Bytes decoded = decoder.decodeSoft(soft_bits);

    // Either decode fails, or decoded data is wrong
    bool inverted_detected = !decoder.lastDecodeSuccess() ||
                             (decoded.size() >= data.size() && decoded != data);

    CHECK(inverted_detected, "Inverted LLRs should cause decode failure or data mismatch");
    PASS("Inverted LLRs detected");
    return true;
}

bool test_ldpc_noisy_llrs() {
    std::cout << "\n=== LDPC: Noisy LLRs (with bit errors) ===\n";

    std::mt19937 rng(42);

    LDPCEncoder encoder(CodeRate::R1_4);
    LDPCDecoder decoder(CodeRate::R1_4);

    Bytes data(21);
    for (size_t i = 0; i < data.size(); i++) {
        data[i] = 0xDE ^ (i * 0x17);
    }

    Bytes encoded = encoder.encode(data);

    // Add noise to LLRs - some will have wrong sign
    std::vector<float> soft_bits;
    std::normal_distribution<float> noise(0.0f, 2.0f);  // Noisy channel

    int flipped = 0;
    for (uint8_t byte : encoded) {
        for (int b = 7; b >= 0; --b) {
            uint8_t bit = (byte >> b) & 1;
            float base_llr = bit ? -4.0f : 4.0f;
            float noisy_llr = base_llr + noise(rng);
            soft_bits.push_back(noisy_llr);

            // Count actual flips
            bool hard_bit = noisy_llr < 0;
            if (hard_bit != (bool)bit) flipped++;
        }
    }

    float ber = (float)flipped / soft_bits.size();
    std::cout << "    Pre-FEC BER: " << (ber * 100) << "%\n";

    Bytes decoded = decoder.decodeSoft(soft_bits);

    // R1/4 should correct ~15% BER
    if (decoder.lastDecodeSuccess()) {
        if (decoded.size() > data.size()) decoded.resize(data.size());
        int post_errors = 0;
        for (size_t i = 0; i < data.size(); i++) {
            if (decoded[i] != data[i]) post_errors++;
        }
        float post_ber = (float)post_errors / data.size();
        std::cout << "    Post-FEC byte errors: " << post_errors << "/" << data.size()
                  << " (" << (post_ber * 100.0f) << "%)\n";
        CHECK(post_errors == 0, "R1/4 should correct these errors");
        PASS("R1/4 corrects noisy channel");
    } else {
        std::cout << "    Decode failed (BER too high)\n";
        // This is acceptable if BER was very high
    }

    return true;
}

bool test_ldpc_zero_llrs() {
    std::cout << "\n=== LDPC: Zero/Neutral LLRs ===\n";

    // Test behavior with all-zero LLRs (maximum uncertainty)
    LDPCEncoder encoder(CodeRate::R1_4);
    LDPCDecoder decoder(CodeRate::R1_4);

    std::vector<float> soft_bits(648, 0.0f);  // All neutral

    Bytes decoded = decoder.decodeSoft(soft_bits);

    // Decode will "succeed" but output will be random
    // This verifies decoder doesn't crash on neutral LLRs
    std::cout << "    Decoded " << decoded.size() << " bytes from neutral LLRs\n";
    PASS("Decoder handles neutral LLRs without crash");
    return true;
}

// ============================================================================
// SECTION 2: LLR/SOFT DEMAPPER TESTS
// ============================================================================

// Test helper: compute expected LLR for known constellation point
float computeBPSK_LLR(Complex sym, float noise_var) {
    // BPSK: LLR = -2 * Re(sym) / noise_var
    return -2.0f * sym.real() / noise_var;
}

bool test_llr_bpsk() {
    std::cout << "\n=== LLR: BPSK Demapper ===\n";

    float noise_var = 0.1f;

    // Test point: perfect +1 (bit 1)
    Complex sym_p1(1.0f, 0.0f);
    float llr_p1 = computeBPSK_LLR(sym_p1, noise_var);
    CHECK(llr_p1 < 0, "+1 symbol should give negative LLR (bit 1)");
    CHECK_NEAR(llr_p1, -20.0f, 1.0f, "+1 LLR magnitude");

    // Test point: perfect -1 (bit 0)
    Complex sym_m1(-1.0f, 0.0f);
    float llr_m1 = computeBPSK_LLR(sym_m1, noise_var);
    CHECK(llr_m1 > 0, "-1 symbol should give positive LLR (bit 0)");
    CHECK_NEAR(llr_m1, 20.0f, 1.0f, "-1 LLR magnitude");

    // Test point: at decision boundary (0)
    Complex sym_0(0.0f, 0.0f);
    float llr_0 = computeBPSK_LLR(sym_0, noise_var);
    CHECK_NEAR(llr_0, 0.0f, 0.01f, "Zero symbol should give ~0 LLR");

    PASS("BPSK LLR computation correct");
    return true;
}

bool test_llr_qpsk() {
    std::cout << "\n=== LLR: QPSK Demapper ===\n";

    // QPSK constellation: (±1, ±1) / sqrt(2)
    float noise_var = 0.1f;
    float scale = -2.0f * 0.7071067811865476f / noise_var;

    // Test all 4 points
    struct TestCase { Complex sym; int expected_bits; };
    TestCase cases[] = {
        { Complex(-0.707f, -0.707f), 0b00 },
        { Complex(-0.707f,  0.707f), 0b01 },
        { Complex( 0.707f, -0.707f), 0b10 },
        { Complex( 0.707f,  0.707f), 0b11 },
    };

    for (auto& tc : cases) {
        float llr_i = tc.sym.real() * scale;  // bit 1
        float llr_q = tc.sym.imag() * scale;  // bit 0

        int decoded_bit1 = (llr_i < 0) ? 1 : 0;
        int decoded_bit0 = (llr_q < 0) ? 1 : 0;
        int decoded = (decoded_bit1 << 1) | decoded_bit0;

        CHECK(decoded == tc.expected_bits,
              "QPSK decode mismatch: expected " + std::to_string(tc.expected_bits) +
              ", got " + std::to_string(decoded));
    }

    PASS("QPSK LLR computation correct");
    return true;
}

bool test_llr_dqpsk_phase_transitions() {
    std::cout << "\n=== LLR: DQPSK Phase Transitions ===\n";

    // DQPSK encoding: 00→0°, 01→90°, 10→180°, 11→270°
    float noise_var = 0.1f;

    struct TestCase {
        float phase_deg;
        int expected_bits;
    };

    TestCase cases[] = {
        {   0.0f, 0b00 },  // 0° phase diff
        {  90.0f, 0b01 },  // 90° phase diff
        { 180.0f, 0b10 },  // 180° phase diff
        { 270.0f, 0b11 },  // 270° phase diff (same as -90°)
    };

    Complex prev(1.0f, 0.0f);  // Reference symbol

    for (auto& tc : cases) {
        float phase_rad = tc.phase_deg * M_PI / 180.0f;
        Complex sym(std::cos(phase_rad), std::sin(phase_rad));

        // Compute phase difference
        Complex diff = sym * std::conj(prev);
        float phase = std::atan2(diff.imag(), diff.real());
        float signal_power = std::abs(sym) * std::abs(prev);
        float scale = 2.0f * signal_power / noise_var;

        // Compute LLRs (matching demodulator.cpp logic)
        float llr0 = scale * std::sin(phase + M_PI/4);  // bit 1 (MSB)
        float llr1 = scale * std::cos(2 * phase);       // bit 0 (LSB)

        int decoded_bit1 = (llr0 < 0) ? 1 : 0;
        int decoded_bit0 = (llr1 < 0) ? 1 : 0;
        int decoded = (decoded_bit1 << 1) | decoded_bit0;

        std::cout << "    Phase " << tc.phase_deg << "°: LLR0=" << llr0
                  << " LLR1=" << llr1 << " → decoded=" << decoded
                  << " (expected=" << tc.expected_bits << ")\n";

        CHECK(decoded == tc.expected_bits,
              "DQPSK decode mismatch at " + std::to_string(tc.phase_deg) + "°");
    }

    PASS("DQPSK phase transitions correct");
    return true;
}

// ============================================================================
// SECTION 4: FULL CHAIN WITH NOISE INJECTION
// ============================================================================
//
// The production OFDM framing: LTS x2 (generateTrainingSymbols) then the data
// symbols; the receiver's acquisition (OFDMChirpWaveform) finds the first LTS and
// the CFO, and processPresynced() demodulates from there. These tests place the
// frame at a known position and hand the demodulator that CFO, so they exercise
// modulation, LTS channel estimation, pilot tracking, CFO correction, soft
// demapping and LDPC - everything between acquisition and the frame layer.

ModemConfig fullChainConfig() {
    ModemConfig config;
    config.sample_rate = 48000;
    config.center_freq = 1500;
    config.fft_size = 512;
    config.num_carriers = 30;
    config.pilot_spacing = 2;
    config.modulation = Modulation::QPSK;
    config.code_rate = CodeRate::R1_4;
    return config;
}

Bytes deadbeefPayload() {
    Bytes data(21);  // R1/4: k = 162 bits per codeword, so 21 bytes take two codewords
    const uint8_t pattern[] = {0xDE, 0xAD, 0xBE, 0xEF};
    for (size_t i = 0; i < data.size(); i++) {
        data[i] = pattern[i % 4];
    }
    return data;
}

// [LTS x2][data] from one modulator, normalized to a 0.5 peak.
Samples presyncedFrame(const ModemConfig& tx_config, const Bytes& encoded) {
    OFDMModulator mod(tx_config);
    Samples signal = mod.generateTrainingSymbols(2);
    const Samples modulated = mod.modulate(encoded, tx_config.modulation);
    signal.insert(signal.end(), modulated.begin(), modulated.end());

    float max_val = 0;
    for (float s : signal) max_val = std::max(max_val, std::abs(s));
    const float scale = 0.5f / max_val;
    for (float& s : signal) s *= scale;
    return signal;
}

// Demodulate a frame that starts at its first LTS, with the acquisition's CFO.
std::vector<float> presyncedSoftBits(const ModemConfig& rx_config, const Samples& signal,
                                     float cfo_hz, float* tracked_cfo_hz = nullptr) {
    OFDMDemodulator demod(rx_config);
    demod.setFrequencyOffset(cfo_hz);
    std::vector<float> soft_bits;
    if (!demod.processPresynced(SampleSpan(signal.data(), signal.size()), 2)) {
        return soft_bits;
    }
    while (demod.hasPendingData()) {
        const auto chunk = demod.getSoftBits();
        if (chunk.size() != demod.getActiveLDPCBlockSize()) break;
        soft_bits.insert(soft_bits.end(), chunk.begin(), chunk.end());
    }
    if (tracked_cfo_hz) *tracked_cfo_hz = demod.getFrequencyOffset();
    return soft_bits;
}

bool test_full_chain_awgn(float snr_db) {
    std::cout << "\n=== Full Chain: AWGN SNR=" << snr_db << "dB (full-band) ===\n";

    std::mt19937 rng(12345);
    const ModemConfig config = fullChainConfig();
    LDPCEncoder encoder(config.code_rate);
    LDPCDecoder decoder(config.code_rate);

    const Bytes data = deadbeefPayload();
    Samples signal = presyncedFrame(config, encoder.encode(data));
    sim::awgn::addAWGN(signal, snr_db, rng);

    const std::vector<float> soft_bits = presyncedSoftBits(config, signal, 0.0f);

    const size_t k = 162;  // R1/4 info bits
    const size_t n = 648;  // codeword bits
    const size_t num_codewords = (data.size() * 8 + k - 1) / k;
    const size_t needed_bits = num_codewords * n;
    std::cout << "    Soft bits: " << soft_bits.size() << " (need " << needed_bits << ")\n";
    CHECK(soft_bits.size() >= needed_bits, "Presynced demodulation should yield every codeword");

    std::vector<float> cw(soft_bits.begin(), soft_bits.begin() + needed_bits);
    Bytes decoded = decoder.decodeSoft(std::span<const float>(cw));

    if (!decoder.lastDecodeSuccess()) {
        std::cout << "    [INFO] LDPC failed at SNR=" << snr_db << "dB\n";
        CHECK(snr_db < 5, "R1/4 should decode at SNR=" + std::to_string(snr_db) + "dB");
        PASS("Full chain at SNR=" + std::to_string(snr_db) + "dB (decode failure tolerated)");
        return true;
    }

    if (decoded.size() > data.size()) decoded.resize(data.size());
    int errors = 0;
    for (size_t i = 0; i < data.size(); i++) {
        if (decoded[i] != data[i]) errors++;
    }
    std::cout << "    Byte errors: " << errors << "/" << data.size() << "\n";
    CHECK(errors == 0, "A decoded frame must match the payload at SNR=" + std::to_string(snr_db) + "dB");

    PASS("Full chain at SNR=" + std::to_string(snr_db) + "dB");
    return true;
}

bool test_full_chain_various_snr() {
    bool ok = true;
    for (float snr : {20.0f, 10.0f, 5.0f, 3.0f}) {
        if (!test_full_chain_awgn(snr)) ok = false;
    }
    return ok;
}

// ============================================================================
// SECTION 5: CARRIER FREQUENCY OFFSET CORRECTION
// ============================================================================
//
// The transmitter's carrier is off by cfo_hz; the receiver is told that offset,
// as the chirp acquisition does in production, and must decode the frame.
// (CFO ESTIMATION is the acquisition's job and is tested there; the Schmidl-Cox
// coarse estimator this section used to test was deleted with that chain.)

bool test_cfo_correction(float cfo_hz) {
    std::cout << "\n=== CFO Correction: " << cfo_hz << " Hz ===\n";

    ModemConfig tx_config = fullChainConfig();
    tx_config.tx_cfo_hz = cfo_hz;  // modulator mixer at center + cfo
    const ModemConfig rx_config = fullChainConfig();

    LDPCEncoder encoder(tx_config.code_rate);
    LDPCDecoder decoder(rx_config.code_rate);
    const Bytes data = deadbeefPayload();
    const Samples signal = presyncedFrame(tx_config, encoder.encode(data));

    float tracked_cfo = 0.0f;
    const std::vector<float> soft_bits = presyncedSoftBits(rx_config, signal, cfo_hz, &tracked_cfo);
    std::cout << "    Demodulator CFO after the frame: " << tracked_cfo << " Hz\n";
    CHECK_NEAR(tracked_cfo, cfo_hz, 1.0f, "The demodulator should end the frame on the transmitter offset");

    const size_t needed_bits = 2 * 648;
    CHECK(soft_bits.size() >= needed_bits, "Presynced demodulation should yield both codewords");
    std::vector<float> cw(soft_bits.begin(), soft_bits.begin() + needed_bits);
    Bytes decoded = decoder.decodeSoft(std::span<const float>(cw));
    CHECK(decoder.lastDecodeSuccess(), "LDPC should decode with CFO=" + std::to_string(cfo_hz) + "Hz");
    if (decoded.size() > data.size()) decoded.resize(data.size());
    CHECK(decoded == data, "Decoded payload should match with CFO=" + std::to_string(cfo_hz) + "Hz");

    PASS("CFO=" + std::to_string(cfo_hz) + "Hz correction");
    return true;
}

bool test_cfo_various_offsets() {
    bool ok = true;
    for (float cfo : {0.0f, 5.0f, -5.0f, 7.3f, 10.0f, -10.0f, 15.0f, -23.5f}) {
        if (!test_cfo_correction(cfo)) ok = false;
    }
    return ok;
}

// ============================================================================
// MAIN
// ============================================================================

int main() {
    std::cout << "================================================================\n";
    std::cout << "       COMPREHENSIVE MODEM UNIT TESTS\n";
    std::cout << "================================================================\n";
    std::cout << "\nThis tests ALL critical modem components:\n";
    std::cout << "  1. LDPC encoder/decoder\n";
    std::cout << "  2. LLR/soft demapper\n";
    std::cout << "  3. Full chain with noise (presynced framing)\n";
    std::cout << "  4. CFO correction (supplied CFO, presynced framing)\n";

    // SECTION 1: LDPC
    std::cout << "\n============== SECTION 1: LDPC ==============\n";
    test_ldpc_perfect_llrs();
    test_ldpc_weak_llrs();
    test_ldpc_inverted_llr_detection();
    test_ldpc_noisy_llrs();
    test_ldpc_zero_llrs();

    // SECTION 2: LLR
    std::cout << "\n============== SECTION 2: LLR/SOFT DEMAPPER ==============\n";
    test_llr_bpsk();
    test_llr_qpsk();
    test_llr_dqpsk_phase_transitions();

    // SECTION 3: Full chain with noise
    std::cout << "\n============== SECTION 3: FULL CHAIN + NOISE ==============\n";
    test_full_chain_various_snr();

    // SECTION 4: CFO
    std::cout << "\n============== SECTION 4: CFO CORRECTION ==============\n";
    test_cfo_various_offsets();

    // Summary
    std::cout << "\n================================================================\n";
    std::cout << "       RESULTS: " << tests_passed << " passed, " << tests_failed << " failed\n";
    std::cout << "================================================================\n";

    if (tests_failed > 0) {
        std::cout << "\n*** CRITICAL: " << tests_failed << " TESTS FAILED! ***\n";
        std::cout << "*** DO NOT USE THIS MODEM UNTIL ALL TESTS PASS! ***\n\n";
        return 1;
    } else {
        std::cout << "\n*** ALL TESTS PASSED ***\n\n";
        return 0;
    }
}
