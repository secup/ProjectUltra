// OFDM baseband conversion (CFO-corrected mix-down) and the symbol FFT
// Part of OFDMDemodulator::Impl

#define _USE_MATH_DEFINES
#include <cmath>
#include "demodulator_impl.hpp"
#include "demodulator_constants.hpp"
#include "ultra/logging.hpp"
#include <algorithm>
#include <atomic>

namespace ultra {

using namespace demod_constants;

// =============================================================================
// BASEBAND CONVERSION
// =============================================================================

const std::vector<Complex>& OFDMDemodulator::Impl::toBaseband(SampleSpan samples) {
    auto& baseband = baseband_scratch;
    baseband.resize(samples.size());

    // Phase increment per sample for frequency correction
    float phase_increment = -2.0f * M_PI * freq_offset_hz / config.sample_rate;

    // Log CFO correction
    static std::atomic<int> tb_call_count{0};
    if (std::abs(freq_offset_hz) > 0.01f && tb_call_count < 5) {
        LOG_DEMOD(DEBUG, "toBaseband #%d: CFO=%.2f Hz, phase_inc=%.6f, start_phase=%.2f rad (%.1f deg), samples=%zu",
                  tb_call_count.load(), freq_offset_hz, phase_increment, freq_correction_phase,
                  freq_correction_phase * 180.0f / M_PI, samples.size());
        tb_call_count++;
    }

    for (size_t i = 0; i < samples.size(); ++i) {
        Complex osc = mixer.next();
        Complex mixed = samples[i] * std::conj(osc);

        // Apply frequency offset correction
        if (std::abs(freq_offset_hz) > 0.01f) {
            Complex correction(std::cos(freq_correction_phase),
                               std::sin(freq_correction_phase));
            mixed *= correction;
            freq_correction_phase += phase_increment;

            // Wrap phase
            if (freq_correction_phase > M_PI) {
                freq_correction_phase -= 2.0f * M_PI;
            } else if (freq_correction_phase < -M_PI) {
                freq_correction_phase += 2.0f * M_PI;
            }
        }

        baseband[i] = mixed;
    }

    return baseband;
}

const std::vector<Complex>& OFDMDemodulator::Impl::extractSymbol(const std::vector<Complex>& baseband, size_t offset) {
    size_t start = offset + config.getCyclicPrefix();

    auto& symbol = symbol_scratch;
    symbol.resize(config.fft_size);
    std::fill(symbol.begin(), symbol.end(), Complex(0, 0));
    for (size_t i = 0; i < config.fft_size && (start + i) < baseband.size(); ++i) {
        symbol[i] = baseband[start + i];
    }

    auto& freq = freq_domain_scratch;
    freq.resize(config.fft_size);
    fft.forward(symbol.data(), freq.data());

    return freq;
}

} // namespace ultra
