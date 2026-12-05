#pragma once

// multi_carrier_dpsk_modulator.hpp - the MC-DPSK / M-FSK modulator (large bodies in the .cpp).

#include "multi_carrier_dpsk_config.hpp"
#include "ultra/types.hpp"
#include "sync/chirp_sync.hpp"
#include <vector>
#include <complex>
#include <cmath>

namespace ultra {

// Multi-Carrier DPSK Modulator
class MultiCarrierDPSKModulator {
public:
    explicit MultiCarrierDPSKModulator(const MultiCarrierDPSKConfig& cfg)
        : config_(cfg)
        , carrier_freqs_(cfg.getCarrierFreqs())
        , carrier_phases_(cfg.num_carriers, 0.0f)
        , prev_symbols_(cfg.num_carriers, Complex(1.0f, 0.0f))
        , chirp_sync_(cfg.getChirpConfig())
    {
    }

    // Generate complete preamble: chirp + training + reference
    Samples generatePreamble();

    // Generate training sequence (known pattern for all carriers)
    Samples generateTrainingSequence();

    // Generate reference symbol (initial phase reference for all carriers)
    Samples generateReferenceSymbol();

    // The training and reference symbols sum every carrier, in phase at a symbol's first sample
    // (peak = full scale 1.0). Under M-FSK the payload runs at the chirp's amplitude, so they are
    // scaled to that peak too: nothing in the frame sets the transmitter's peak above the payload.
    float preambleSymbolScale() const {
        return config_.isMfsk() ? config_.getChirpConfig().amplitude : 1.0f;
    }

    // M-FSK payload: one tone per symbol time, MSB-first bit groups, continuous phase across
    // symbols and calls (a phase step would splatter and dent the envelope through the TX filter).
    Samples modulateMfsk(const std::vector<int>& bits_in);

    // Modulate data bytes
    Samples modulate(const Bytes& data);

    // Reset state
    void reset() {
        carrier_phases_.assign(config_.num_carriers, 0.0f);
        prev_symbols_.assign(config_.num_carriers, Complex(1.0f, 0.0f));
        mfsk_phase_ = 0.0;
    }

    const MultiCarrierDPSKConfig& getConfig() const { return config_; }

private:
    double mfsk_phase_ = 0.0;
    MultiCarrierDPSKConfig config_;
    std::vector<float> carrier_freqs_;
    std::vector<float> carrier_phases_;
    std::vector<Complex> prev_symbols_;
    sync::ChirpSync chirp_sync_;
};

} // namespace ultra
