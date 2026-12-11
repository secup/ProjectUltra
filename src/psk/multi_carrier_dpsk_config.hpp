#pragma once

// multi_carrier_dpsk_config.hpp - MC-DPSK configuration, the 16-FSK reading offset, the presets.

#include "ultra/band_plan.hpp"
#include "sync/chirp_sync.hpp"
#include <algorithm>
#include <vector>

namespace ultra {

// A 16-FSK payload's in-band level over the DBPSK CONNECT's data span, both leaving the production TX
// (ModemEngine: peak control, the chirp lift, the TX filter) at one peak: the 16-FSK payload is constant
// envelope at the peak, the CONNECT's 8-carrier sum (h = 6 control clip) rides below it. A 16-FSK frame's
// readings are reported less this, on the DBPSK control scale every MC-DPSK threshold was calibrated on.
// MEASURED on the TX render: CTest SnrTruth prints it ("16-FSK payload over the DBPSK CONNECT's data
// span, same peak": +7.06 dB; +9.11 on a linear TX). It was 6.5 until 2026-12-10, fitted on the GUI gate
// to readings that carried the 16-FSK estimator's own errors (BUG-MFSK-READING-CEILING, fixed); with the
// estimator certified against the truth the constant is the TX level gap alone. To be replaced by the
// one-scale channel SNR (every span's level below the peak, measured; docs/KNOWN_BUGS.md
// BUG-FOLLOW-ENTRY-TWO-SCALES).
inline constexpr float kMfskOverDbpskReadingDb = 7.06f;

// Configuration for multi-carrier DPSK
struct MultiCarrierDPSKConfig {
    float sample_rate = 48000.0f;

    // Carrier configuration
    int num_carriers = 8;           // 3-16 carriers
    float freq_low = 500.0f;        // Lowest carrier frequency
    float freq_high = 2500.0f;      // Highest carrier frequency

    // Symbol rate: ~94 baud = 510 samples/symbol at 48kHz
    int samples_per_symbol = 512;   // 93.75 baud

    // Modulation
    int bits_per_symbol = 2;        // 2 = DQPSK, 1 = DBPSK

    // M-ary FSK data symbols (low-SNR): > 0 sends each data symbol as ONE of
    // mfsk_tones tones evenly spaced over [freq_low, freq_high], continuous phase, at the chirp's
    // amplitude - a constant envelope, so a peak-limited transmitter puts its full PEP into the
    // payload (an 8-carrier DPSK symbol averages 6-9 dB below its peak). Detection is
    // noncoherent (tone energies), log2(mfsk_tones) bits per symbol time. The chirp, training and
    // reference symbols stay; the training and reference are scaled to the chirp's peak so no
    // part of the frame sets the transmitter's peak above the payload. 0 = DPSK (bits_per_symbol).
    int mfsk_tones = 0;

    // Training
    int training_symbols = 8;       // Training symbols for sync

    // Chirp sync config
    float chirp_f_start = band_plan::kWideChirp.low_hz;
    float chirp_f_end = band_plan::kWideChirp.high_hz;
    float chirp_duration_ms = band_plan::kWideChirpDurationMs;  // each way (up, then down)

    // TX CFO for simulation (simulates radio tuning error)
    float tx_cfo_hz = 0.0f;

    // Receiver sample-clock + residual-CFO tracking in the differential demod.
    // Two stations never share a sample clock (independent soundcard crystals, ppm
    // offset). That offset rotates each carrier's per-symbol differential phase
    // PROPORTIONALLY to carrier frequency (a dial CFO rotates all carriers equally);
    // the demod fits/removes both before soft-bit mapping so a normal cheap-card ppm
    // offset is a non-event -- like any commercial soundcard modem. Default ON; a
    // deadband makes it a strict no-op when there is nothing to correct.
    bool track_clock_offset = true;

    // Get carrier frequencies (evenly spaced)
    std::vector<float> getCarrierFreqs() const {
        std::vector<float> freqs(num_carriers);
        if (num_carriers == 1) {
            freqs[0] = (freq_low + freq_high) / 2.0f;
        } else {
            float spacing = (freq_high - freq_low) / (num_carriers - 1);
            for (int i = 0; i < num_carriers; i++) {
                freqs[i] = freq_low + i * spacing;
            }
        }
        return freqs;
    }

    // Get symbol rate in baud
    float getSymbolRate() const {
        return sample_rate / samples_per_symbol;
    }

    // Get raw bit rate (before FEC)
    bool isMfsk() const { return mfsk_tones >= 2; }
    // Coded bits carried per symbol time: one tone of M (log2 M bits) for M-FSK, every carrier's
    // constellation bits for DPSK. Every frame-length computation goes through this.
    int bitsPerSymbolTime() const {
        if (isMfsk()) {
            int b = 0;
            while ((1 << (b + 1)) <= mfsk_tones) ++b;
            return std::max(1, b);
        }
        return std::max(1, num_carriers * bits_per_symbol);
    }
    std::vector<float> getMfskToneFreqs() const {
        std::vector<float> f(static_cast<size_t>(std::max(0, mfsk_tones)));
        for (int i = 0; i < mfsk_tones; ++i) {
            f[static_cast<size_t>(i)] =
                freq_low + (freq_high - freq_low) * static_cast<float>(i) /
                               static_cast<float>(std::max(1, mfsk_tones - 1));
        }
        return f;
    }

    float getRawBitRate() const {
        return getSymbolRate() * static_cast<float>(bitsPerSymbolTime());
    }

    // The constellation a modulation runs on this geometry: M-FSK sends one of 16 tones per symbol
    // time (log2 16 = 4 bits), DPSK puts bits_per_symbol on every carrier. The one mapping every
    // MC-DPSK path applies (waveform configure, the engine's profile, the airtime model).
    static constexpr int kMfskDataTones = 16;
    static int bitsPerSymbolFor(Modulation mod) {
        if (mod == Modulation::DBPSK || isMfskModulation(mod)) return 1;
        return mod == Modulation::D8PSK ? 3 : 2;
    }
    void setModulation(Modulation mod) {
        mfsk_tones = isMfskModulation(mod) ? kMfskDataTones : 0;
        bits_per_symbol = bitsPerSymbolFor(mod);
    }

    // Get chirp config for sync
    sync::ChirpConfig getChirpConfig() const {
        sync::ChirpConfig cfg;
        cfg.sample_rate = sample_rate;
        cfg.f_start = chirp_f_start;
        cfg.f_end = chirp_f_end;
        cfg.duration_ms = chirp_duration_ms;
        cfg.gap_ms = band_plan::kChirpGapMs;
        cfg.tx_cfo_hz = tx_cfo_hz;  // Pass TX CFO for simulation
        return cfg;
    }
};

// Preset configurations matching commercial HF modem speed levels
namespace mc_dpsk_presets {

// Robust-Low: 8 carriers, DBPSK, 23.4 baud (2048 samples/symbol),
// R1/4 LDPC. Targets SNR -3 to -8 dB Moderate fading. Trades 4x
// frame airtime for +6 dB symbol energy and +3 dB DBPSK margin.
inline MultiCarrierDPSKConfig robust_low() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 8;
    cfg.samples_per_symbol = 2048;  // 23.4375 baud, +6 dB vs 512
    cfg.bits_per_symbol = 1;        // DBPSK, +3 dB vs DQPSK
    return cfg;
}

// Robust-Mid: 8 carriers, DBPSK, 46.9 baud (1024 samples/symbol),
// R1/4 LDPC. Targets SNR -3 to 0 dB Moderate fading. Same
// modulation/FEC as Robust-Low; halved samples_per_symbol gives
// 2x airtime for 3 dB margin cost. Same 3-CW bounded variable
// frame geometry.
inline MultiCarrierDPSKConfig robust_mid() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 8;
    cfg.samples_per_symbol = 1024;  // 46.875 baud, 2x faster than Robust-Low
    cfg.bits_per_symbol = 1;        // DBPSK
    return cfg;
}

// Robust: 8 carriers, DQPSK, 46.9 baud (1024 samples/symbol),
// R1/4 LDPC. Targets SNR 0 to +3 dB Moderate fading. Same SPS
// as Robust-Mid; flip DBPSK -> DQPSK for 2x bps (-3 dB margin).
inline MultiCarrierDPSKConfig robust() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 8;
    cfg.samples_per_symbol = 1024;
    cfg.bits_per_symbol = 2;  // DQPSK
    return cfg;
}

// Level 8 equivalent: 8 carriers, ~735 bps raw
inline MultiCarrierDPSKConfig level8() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 8;
    cfg.samples_per_symbol = 512;
    cfg.bits_per_symbol = 2;
    return cfg;
}

// Narrowband preset: 4 DQPSK carriers inside the 500 Hz narrowband chirp band (1250-1750 Hz,
// 1000 ms chirps for dual-listen).
//
// The carriers must be ORTHOGONAL over one symbol: a rectangular symbol of T = sps/fs seconds
// leaks a carrier spaced df into its neighbour's correlator by sinc(df*T), zero only when df is
// a whole multiple of the symbol rate 1/T. A non-orthogonal spacing (e.g. 133.3 Hz at 93.75 baud,
// df*T = 1.42) gives each carrier -10 dB of its neighbours: even a noiseless frame reads ~8 dB,
// the clock/jitter trackers take that leakage for a dial offset and jitter, and no narrowband
// CONNECT decodes (BUG-NARROW-MCDPSK-CONNECT). This preset uses the handshake's 21.3 ms symbol
// (1024 samples, 46.875 baud,
// the same multipath/Doppler tolerance as the wideband connect waveform) and a spacing of 3 symbol
// rates (140.625 Hz) centred on 1500 Hz: 1289.1 / 1429.7 / 1570.3 / 1710.9 Hz, main lobes
// 1242-1758 Hz, 375 bps raw. Three symbol rates rather than one keeps the neighbours' leakage
// small under the timing and multipath errors that break exact orthogonality.
inline MultiCarrierDPSKConfig narrowband() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 4;
    cfg.samples_per_symbol = 1024;
    const float symbol_rate = cfg.sample_rate / static_cast<float>(cfg.samples_per_symbol);
    const float spacing = 3.0f * symbol_rate;
    cfg.freq_low = 1500.0f - 1.5f * spacing;
    cfg.freq_high = 1500.0f + 1.5f * spacing;
    cfg.bits_per_symbol = 2;       // DQPSK
    cfg.chirp_f_start = band_plan::kNarrowChirp.low_hz;
    cfg.chirp_f_end = band_plan::kNarrowChirp.high_hz;
    cfg.chirp_duration_ms = 1000.0f;
    return cfg;
}

} // namespace mc_dpsk_presets

} // namespace ultra
