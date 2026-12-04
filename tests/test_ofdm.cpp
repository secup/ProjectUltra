#include "ultra/ofdm.hpp"
#include "ultra/dsp.hpp"
#include "ofdm/soft_demap.hpp"
#include "sim/awgn.hpp"
#include <iostream>
#include <cmath>
#include <random>
#include <vector>

namespace {

bool checkCoherent8PskLlrSigns() {
    static const int data_to_phase[8] = {0, 1, 3, 2, 7, 6, 4, 5};
    constexpr float pi = 3.14159265358979f;
    constexpr float noise_var = 0.05f;

    for (int bits = 0; bits < 8; ++bits) {
        const float angle = data_to_phase[bits] * (pi / 4.0f) + pi / 8.0f;
        ultra::Complex sym(std::cos(angle), std::sin(angle));
        auto llrs = ultra::soft_demap::demap8PSK(sym, noise_var);
        if (llrs.size() != 3) {
            std::cout << "  8PSK LLR size failed for bits=" << bits << "\n";
            return false;
        }
        for (int bit = 0; bit < 3; ++bit) {
            const bool expected_one = (bits & (1 << (2 - bit))) != 0;
            if (expected_one && llrs[bit] >= 0.0f) {
                std::cout << "  8PSK LLR sign failed for bits=" << bits
                          << " bit=" << bit << " llr=" << llrs[bit] << "\n";
                return false;
            }
            if (!expected_one && llrs[bit] <= 0.0f) {
                std::cout << "  8PSK LLR sign failed for bits=" << bits
                          << " bit=" << bit << " llr=" << llrs[bit] << "\n";
                return false;
            }
        }
    }
    return true;
}

bool checkCoherent8PskLlrMagnitudes() {
    constexpr float noise_var_per_real = 0.4f;
    constexpr float coeff = 0.5f;
    const ultra::Complex probe(0.31f, -0.47f);  // Deliberately off-constellation.

    const auto deltas = ultra::soft_demap::psk8MaxLogDistanceDeltas(probe);
    const auto raw = ultra::soft_demap::demap8PSKUnclipped(
        probe, noise_var_per_real, coeff);
    for (size_t bit = 0; bit < raw.size(); ++bit) {
        const float expected = deltas[bit] / (2.0f * noise_var_per_real);
        if (std::abs(raw[bit] - expected) > 1.0e-6f) {
            std::cout << "  8PSK LLR magnitude failed for bit=" << bit
                      << " got=" << raw[bit] << " expected=" << expected << "\n";
            return false;
        }
    }

    const float helper_min = ultra::soft_demap::psk8MinAbsLLRNoClip(
        probe, noise_var_per_real);
    const auto production_raw = ultra::soft_demap::demap8PSKUnclipped(
        probe, noise_var_per_real);
    const float expected_min = std::min(
        std::abs(production_raw[0]),
        std::min(std::abs(production_raw[1]), std::abs(production_raw[2])));
    if (std::abs(helper_min - expected_min) > 1.0e-6f) {
        std::cout << "  8PSK DD/demapper helper mismatch: got=" << helper_min
                  << " expected=" << expected_min << "\n";
        return false;
    }
    return true;
}

// The production OFDM framing: the waveform sends two LTS training symbols
// (generateTrainingSymbols) and then the data symbols, and the receiver hands
// processPresynced() the samples from the first LTS with the CFO its acquisition
// measured (setFrequencyOffset). Round-trip one constellation through it on the
// wideband geometry and compare the LLR signs with the transmitted bits.
bool checkPresyncedRoundTrip(ultra::Modulation mod, const char* mod_name) {
    ultra::ModemConfig config;
    config.sample_rate = 48000;
    config.fft_size = 1024;
    config.num_carriers = 59;
    config.cp_mode = ultra::CyclicPrefixMode::MEDIUM;
    config.use_pilots = true;
    config.pilot_spacing = 10;
    config.modulation = mod;

    std::vector<uint8_t> tx_data(2 * 81);  // two 648-bit LDPC codewords
    for (size_t i = 0; i < tx_data.size(); ++i) {
        tx_data[i] = static_cast<uint8_t>((i * 37u + 0x5Au) & 0xFFu);
    }

    ultra::OFDMModulator tx(config);
    ultra::Samples audio = tx.generateTrainingSymbols(2);
    const ultra::Samples data = tx.modulate(tx_data, mod);
    audio.insert(audio.end(), data.begin(), data.end());

    std::mt19937 rng(42);
    ultra::sim::awgn::addAWGN(audio, 25.0f, rng);  // full-band (24 kHz) SNR

    ultra::OFDMDemodulator rx(config);
    rx.setFrequencyOffset(0.0f);
    if (!rx.processPresynced(audio, 2)) {
        std::cout << "  " << mod_name << " presynced: no codeword's worth of soft bits\n";
        return false;
    }
    std::vector<float> llrs;
    while (rx.hasPendingData()) {
        const auto chunk = rx.getSoftBits();
        if (chunk.size() != rx.getActiveLDPCBlockSize()) break;
        llrs.insert(llrs.end(), chunk.begin(), chunk.end());
    }
    const size_t tx_bits = tx_data.size() * 8;
    if (llrs.size() < tx_bits) {
        std::cout << "  " << mod_name << " presynced: " << llrs.size() << " soft bits, need "
                  << tx_bits << "\n";
        return false;
    }
    size_t errors = 0;
    for (size_t i = 0; i < tx_bits; ++i) {
        const bool sent_one = ((tx_data[i / 8] >> (7 - i % 8)) & 1u) != 0;
        const bool read_one = llrs[i] < 0.0f;  // negative LLR = bit 1
        if (sent_one != read_one) ++errors;
    }
    std::cout << "  " << mod_name << " presynced round trip: " << errors << "/" << tx_bits
              << " hard-decision errors";
    if (errors != 0) {
        std::cout << " FAILED\n";
        return false;
    }
    std::cout << " OK\n";
    return true;
}

} // namespace

int main() {
    std::cout << "Testing OFDM implementation...\n\n";

    std::cout << "Testing coherent 8PSK soft demapper...\n";
    if (!checkCoherent8PskLlrSigns()) {
        return 1;
    }
    if (!checkCoherent8PskLlrMagnitudes()) {
        return 1;
    }
    std::cout << "  8PSK LLR signs and max-log magnitudes OK\n";

    ultra::ModemConfig config;
    config.sample_rate = 48000;
    config.fft_size = 512;
    config.num_carriers = 48;
    config.cp_mode = ultra::CyclicPrefixMode::LONG;  // 64 samples

    // Test modulator
    std::cout << "Testing OFDM modulator...\n";
    ultra::OFDMModulator modulator(config);

    // Generate test data
    std::vector<uint8_t> test_data(32);
    for (size_t i = 0; i < test_data.size(); ++i) {
        test_data[i] = static_cast<uint8_t>(i * 7 + 13);
    }

    // Test each modulation scheme
    for (auto mod : {ultra::Modulation::BPSK, ultra::Modulation::QPSK,
                     ultra::Modulation::QAM8, ultra::Modulation::QAM16}) {
        auto samples = modulator.modulate(test_data, mod);

        const char* mod_name = "";
        switch (mod) {
            case ultra::Modulation::BPSK: mod_name = "BPSK"; break;
            case ultra::Modulation::QPSK: mod_name = "QPSK"; break;
            case ultra::Modulation::QAM8: mod_name = "8PSK"; break;
            case ultra::Modulation::QAM16: mod_name = "QAM16"; break;
            default: mod_name = "?"; break;
        }

        std::cout << "  " << mod_name << ": " << samples.size() << " samples";

        // Check signal properties
        float peak = ultra::dsp::peak(samples);
        float rms = ultra::dsp::rms(samples);

        std::cout << " (peak=" << peak << ", rms=" << rms << ")";

        if (samples.size() > 0 && peak < 10 && peak > 0.01) {
            std::cout << " OK\n";
        } else {
            std::cout << " FAILED\n";
            return 1;
        }
    }

    // Round trip through the production framing (LTS x2 + data, processPresynced)
    std::cout << "\nTesting presynced demodulation (LTS x2 + data, AWGN 25 dB full-band)...\n";
    if (!checkPresyncedRoundTrip(ultra::Modulation::QPSK, "QPSK") ||
        !checkPresyncedRoundTrip(ultra::Modulation::QAM8, "8PSK") ||
        !checkPresyncedRoundTrip(ultra::Modulation::QAM16, "QAM16")) {
        return 1;
    }

    // Test data rate calculations
    std::cout << "\nTheoretical data rates:\n";
    for (auto mod : {ultra::Modulation::BPSK, ultra::Modulation::QPSK,
                     ultra::Modulation::QAM8, ultra::Modulation::QAM16,
                     ultra::Modulation::QAM64}) {
        size_t bits_per_symbol = modulator.bitsPerSymbol(mod);
        size_t samples_per_symbol = modulator.samplesPerSymbol();
        float symbol_rate = static_cast<float>(config.sample_rate) / samples_per_symbol;
        float raw_bps = bits_per_symbol * symbol_rate;

        const char* mod_name = "";
        switch (mod) {
            case ultra::Modulation::BPSK: mod_name = "BPSK"; break;
            case ultra::Modulation::QPSK: mod_name = "QPSK"; break;
            case ultra::Modulation::QAM8: mod_name = "8PSK"; break;
            case ultra::Modulation::QAM16: mod_name = "QAM16"; break;
            case ultra::Modulation::QAM64: mod_name = "QAM64"; break;
            default: break;
        }

        std::cout << "  " << mod_name << ": " << bits_per_symbol << " bits/sym, "
                  << static_cast<int>(raw_bps) << " raw bps\n";
    }

    std::cout << "\nAll OFDM tests passed!\n";
    return 0;
}
