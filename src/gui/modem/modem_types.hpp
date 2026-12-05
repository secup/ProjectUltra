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

struct OperatorSNRDisplay {
    bool valid = false;
    float snr_db = 0.0f;
    SNRSource source = SNRSource::NONE;
};

inline bool isOperatorPhysicalSNRSource(SNRSource source) {
    return source == SNRSource::IDLE_IN_BAND ||
           source == SNRSource::OFDM_BROADBAND ||
           source == SNRSource::MCDPSK_IN_BAND;
}

// prefer_ofdm_broadband: set during an ACTIVE OFDM connection so the meter shows the OFDM in-band
// DECODE SNR whenever it is available — the real link SNR the decoder sees (~22 dB on the IONOS
// link that ran R5/6) — held steady across between-burst gaps (where snr_source momentarily flips
// to the idle noise-floor estimate that under-reads to ~10 dB on a noisy band). When IDLE/
// disconnected (default false) the OFDM value is STALE, so prefer the LIVE current source (idle)
// over it — see test_snr_source_routing::idleMeterPrefersInBandSource. sync_quality is never a
// physical SNR and never drives the meter.
inline OperatorSNRDisplay selectOperatorSNRDisplay(const LoopbackStats& stats,
                                                   bool prefer_ofdm_broadband = false) {
    if (prefer_ofdm_broadband &&
        stats.has_ofdm_broadband_snr_db && std::isfinite(stats.ofdm_broadband_snr_db)) {
        return {true, stats.ofdm_broadband_snr_db, SNRSource::OFDM_BROADBAND};
    }
    if (isOperatorPhysicalSNRSource(stats.snr_source) &&
        std::isfinite(stats.snr_db)) {
        return {true, stats.snr_db, stats.snr_source};
    }
    if (stats.has_idle_in_band_snr_db && std::isfinite(stats.idle_in_band_snr_db)) {
        return {true, stats.idle_in_band_snr_db, SNRSource::IDLE_IN_BAND};
    }
    if (stats.has_ofdm_broadband_snr_db && std::isfinite(stats.ofdm_broadband_snr_db)) {
        return {true, stats.ofdm_broadband_snr_db, SNRSource::OFDM_BROADBAND};
    }
    return {};
}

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
