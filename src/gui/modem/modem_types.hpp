#pragma once

// ModemEngine shared types and helper classes
// Separated for cleaner organization and potential reuse

#include "ultra/types.hpp"
#include <cmath>

namespace ultra {
namespace gui {

// Statistics for display (local to modem engine)
struct LoopbackStats {
    float snr_db = 0.0f;  // Consumer-facing routed value; see snr_source.
    SNRSource snr_source = SNRSource::NONE;
    bool mcdpsk_snr_routed_data_aided = false;  // snr_db is the data-aided MC-DPSK estimate
    bool has_idle_in_band_snr_db = false;
    float idle_in_band_snr_db = 0.0f;
    bool has_ofdm_broadband_snr_db = false;
    float ofdm_broadband_snr_db = 0.0f;
    float ofdm_internal_snr_db = 0.0f;
    float sync_quality_db = 0.0f;
    bool has_frame_physical_snr_db = false;  // the last delivered frame's physical SNR
    float frame_physical_snr_db = 0.0f;
    float ber = 0.0f;
    int frames_sent = 0;
    int frames_received = 0;
    int frames_failed = 0;
    bool synced = false;
    int throughput_bps = 0;
};

// Audio filter configuration
struct FilterConfig {
    bool enabled = false;          // Disabled by default (radio's SSB filter sufficient)
    float center_freq = 1500.0f;   // Center frequency in Hz
    float bandwidth = 2900.0f;     // Bandwidth in Hz (covers 2.8 kHz modem + margin)
    int taps = 101;                // FIR filter taps (more = sharper cutoff)

    // Computed passband edges
    float lowFreq() const { return center_freq - bandwidth / 2.0f; }
    float highFreq() const { return center_freq + bandwidth / 2.0f; }
};

} // namespace gui
} // namespace ultra
