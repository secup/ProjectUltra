// multi_carrier_dpsk.hpp - Multi-Carrier DPSK for mid-SNR range
//
// Fills the gap between single-carrier DPSK (very low SNR) and OFDM (high SNR)
// Based on commercial HF modem levels 5-10: 3-13 carriers at ~94 baud
//
// Features:
// - Configurable carrier count (3-16)
// - ~94 baud symbol rate per carrier
// - DQPSK modulation (differential, no pilots needed)
// - Integrated chirp sync (follows OFDM demodulator pattern)
// - Frequency diversity (survives selective fading)

#pragma once

#include "sync/cfo_acquisition.hpp"
#include "ultra/types.hpp"
#include "ultra/dsp.hpp"
#include "ultra/logging.hpp"
#include "sync/chirp_sync.hpp"
#include <cstdlib>
#include <vector>
#include <complex>
#include <cmath>
#include <random>
#include <algorithm>
#include <limits>

namespace ultra {

// A 16-FSK frame's reading over a DBPSK frame's on the same channel, on the production TX path (GUI gate,
// `--tx-model hardware`): the DBPSK CONNECT (8-carrier sum, h = 6 control clip) reads 5.3-5.8 dB
// below the channel at 0 and 20 dB (the gate's level log: its payload 5.45 dB under the noise reference),
// 16-FSK (constant envelope at the peak) 0.4-0.7 dB above it at -12..-8 dB. Its readings are reported less
// this, so every MC-DPSK threshold calibrated on DPSK readings holds. (tools/lowsnr_floor, which peak-
// normalizes a frame without the TX chain's filter and level stages, measured only 1.9 dB.)
// 2026-12-01: those 16-FSK readings divided by a nominal 2900 Hz and read 0.46 dB low against the
// DBPSK ones (whose +0.5 dB "residual calibration" was that same gap); on the reference FIR's noise
// bandwidth (inBandNoiseBandwidthHz) the measured spread is 6.2-7.0 dB (was 6.0, published 16-FSK
// readings move < 0.05 dB).
inline constexpr float kMfskOverDbpskReadingDb = 6.5f;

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
    float chirp_f_start = 300.0f;
    float chirp_f_end = 2700.0f;
    float chirp_duration_ms = 500.0f;  // 500ms each for up/down chirps
    bool use_dual_chirp = true;        // Up+down chirp for CFO estimation
    float chirp_threshold = 0.15f;     // Detection threshold (lower for dual chirp)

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

    // Get chirp config for sync
    sync::ChirpConfig getChirpConfig() const {
        sync::ChirpConfig cfg;
        cfg.sample_rate = sample_rate;
        cfg.f_start = chirp_f_start;
        cfg.f_end = chirp_f_end;
        cfg.duration_ms = chirp_duration_ms;
        cfg.gap_ms = 100.0f;  // Gap between up and down chirps
        cfg.use_dual_chirp = use_dual_chirp;  // Use configured value
        cfg.tx_cfo_hz = tx_cfo_hz;  // Pass TX CFO for simulation
        return cfg;
    }
};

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
    Samples generatePreamble() {
        Samples chirp = chirp_sync_.generate();
        Samples training = generateTrainingSequence();
        Samples ref = generateReferenceSymbol();

        Samples preamble;
        preamble.reserve(chirp.size() + training.size() + ref.size());
        preamble.insert(preamble.end(), chirp.begin(), chirp.end());
        preamble.insert(preamble.end(), training.begin(), training.end());
        preamble.insert(preamble.end(), ref.begin(), ref.end());
        return preamble;
    }

    // Generate training sequence (known pattern for all carriers)
    Samples generateTrainingSequence() {
        Samples output(config_.samples_per_symbol * config_.training_symbols, 0.0f);

        // Training pattern: alternating +1, +j, -1, -j for each carrier
        // This creates orthogonal training across carriers
        for (int sym = 0; sym < config_.training_symbols; sym++) {
            for (int c = 0; c < config_.num_carriers; c++) {
                // Phase rotation for training: carrier index * symbol index * 90deg
                float phase_offset = (c * sym) * M_PI / 2.0f;
                Complex training_sym = std::polar(1.0f, phase_offset);

                // Generate this symbol for this carrier
                float freq = carrier_freqs_[c];
                float phase_inc = 2.0f * M_PI * freq / config_.sample_rate;

                for (int i = 0; i < config_.samples_per_symbol; i++) {
                    int idx = sym * config_.samples_per_symbol + i;
                    float t = i * phase_inc;  // Start at 0 each symbol
                    Complex carrier = std::polar(1.0f, t);
                    Complex modulated = training_sym * carrier;
                    output[idx] += preambleSymbolScale() * modulated.real() / config_.num_carriers;
                }
            }
        }

        // Update reference symbols for differential encoding
        for (int c = 0; c < config_.num_carriers; c++) {
            float phase_offset = (c * (config_.training_symbols - 1)) * M_PI / 2.0f;
            prev_symbols_[c] = std::polar(1.0f, phase_offset);
        }

        return output;
    }

    // Generate reference symbol (initial phase reference for all carriers)
    Samples generateReferenceSymbol() {
        Samples output(config_.samples_per_symbol, 0.0f);

        for (int c = 0; c < config_.num_carriers; c++) {
            float freq = carrier_freqs_[c];
            float phase_inc = 2.0f * M_PI * freq / config_.sample_rate;

            // Reference symbol is +1 (0 deg phase) for all carriers
            Complex ref_sym(1.0f, 0.0f);
            prev_symbols_[c] = ref_sym;

            for (int i = 0; i < config_.samples_per_symbol; i++) {
                float t = i * phase_inc;  // Start at 0
                Complex carrier = std::polar(1.0f, t);
                Complex modulated = ref_sym * carrier;
                output[i] += preambleSymbolScale() * modulated.real() / config_.num_carriers;
            }
        }

        return output;
    }

    // The training and reference symbols sum every carrier, in phase at a symbol's first sample
    // (peak = full scale 1.0). Under M-FSK the payload runs at the chirp's amplitude, so they are
    // scaled to that peak too: nothing in the frame sets the transmitter's peak above the payload.
    float preambleSymbolScale() const {
        return config_.isMfsk() ? config_.getChirpConfig().amplitude : 1.0f;
    }

    // M-FSK payload: one tone per symbol time, MSB-first bit groups, continuous phase across
    // symbols and calls (a phase step would splatter and dent the envelope through the TX filter).
    Samples modulateMfsk(const std::vector<int>& bits_in) {
        const int bps = config_.bitsPerSymbolTime();
        std::vector<int> bits = bits_in;
        const size_t num_symbols = (bits.size() + static_cast<size_t>(bps) - 1) / static_cast<size_t>(bps);
        bits.resize(num_symbols * static_cast<size_t>(bps), 0);
        const auto tones = config_.getMfskToneFreqs();
        const double amp = config_.getChirpConfig().amplitude;
        const double fs = config_.sample_rate;
        Samples output(num_symbols * static_cast<size_t>(config_.samples_per_symbol), 0.0f);
        size_t bit_idx = 0;
        for (size_t sym = 0; sym < num_symbols; ++sym) {
            int t = 0;
            for (int b = 0; b < bps; ++b) t = (t << 1) | bits[bit_idx++];
            t = std::min(t, config_.mfsk_tones - 1);
            const double w = 2.0 * M_PI * static_cast<double>(tones[static_cast<size_t>(t)]) / fs;
            for (int i = 0; i < config_.samples_per_symbol; ++i) {
                output[sym * static_cast<size_t>(config_.samples_per_symbol) + static_cast<size_t>(i)] =
                    static_cast<float>(amp * std::cos(mfsk_phase_));
                mfsk_phase_ += w;
            }
            mfsk_phase_ = std::fmod(mfsk_phase_, 2.0 * M_PI);
        }
        return output;
    }

    // Modulate data bytes
    Samples modulate(const Bytes& data) {
        // Convert bytes to bits
        std::vector<int> bits;
        for (uint8_t byte : data) {
            for (int b = 7; b >= 0; b--) {
                bits.push_back((byte >> b) & 1);
            }
        }
        if (config_.isMfsk()) {
            return modulateMfsk(bits);
        }

        // Calculate symbols needed
        int bits_per_ofdm_symbol = config_.bitsPerSymbolTime();
        int num_symbols = (bits.size() + bits_per_ofdm_symbol - 1) / bits_per_ofdm_symbol;

        // Pad bits if needed
        bits.resize(num_symbols * bits_per_ofdm_symbol, 0);

        Samples output(num_symbols * config_.samples_per_symbol, 0.0f);

        int bit_idx = 0;
        for (int sym = 0; sym < num_symbols; sym++) {
            for (int c = 0; c < config_.num_carriers; c++) {
                // Get bits for this carrier
                int symbol_bits = 0;
                for (int b = 0; b < config_.bits_per_symbol; b++) {
                    symbol_bits = (symbol_bits << 1) | bits[bit_idx++];
                }

                // DQPSK: map bits to phase change
                float phase_change = 0.0f;
                if (config_.bits_per_symbol == 2) {
                    // DQPSK: 00=+45deg, 01=+135deg, 11=-135deg, 10=-45deg
                    static const float dqpsk_phases[] = {
                        M_PI/4, 3*M_PI/4, -3*M_PI/4, -M_PI/4
                    };
                    phase_change = dqpsk_phases[symbol_bits];
                } else {
                    // DBPSK: 0=0deg, 1=180deg
                    phase_change = symbol_bits ? M_PI : 0.0f;
                }

                // Differential encoding
                Complex diff = std::polar(1.0f, phase_change);
                Complex current = prev_symbols_[c] * diff;
                current /= std::abs(current);  // Normalize
                prev_symbols_[c] = current;

                // Generate carrier with this symbol
                float freq = carrier_freqs_[c];
                float phase_inc = 2.0f * M_PI * freq / config_.sample_rate;

                for (int i = 0; i < config_.samples_per_symbol; i++) {
                    int idx = sym * config_.samples_per_symbol + i;
                    float t = i * phase_inc;  // Start at 0 each symbol
                    Complex carrier = std::polar(1.0f, t);
                    Complex modulated = current * carrier;
                    output[idx] += modulated.real() / config_.num_carriers;
                }
            }
        }

        return output;
    }

    // Reset state
    void reset() {
        carrier_phases_.assign(config_.num_carriers, 0.0f);
        prev_symbols_.assign(config_.num_carriers, Complex(1.0f, 0.0f));
        mfsk_phase_ = 0.0;
    }

    const MultiCarrierDPSKConfig& getConfig() const { return config_; }
    const sync::ChirpSync& getChirpSync() const { return chirp_sync_; }

private:
    double mfsk_phase_ = 0.0;
    MultiCarrierDPSKConfig config_;
    std::vector<float> carrier_freqs_;
    std::vector<float> carrier_phases_;
    std::vector<Complex> prev_symbols_;
    sync::ChirpSync chirp_sync_;
};

// Multi-Carrier DPSK Demodulator
// Follows OFDM demodulator pattern: process() feeds samples, returns true when frame ready
class MultiCarrierDPSKDemodulator {
public:
    enum class State {
        IDLE,           // Looking for chirp preamble
        GOT_CHIRP,      // Chirp found, waiting for training + ref + data
        FRAME_READY     // Frame demodulated, soft bits available
    };

    explicit MultiCarrierDPSKDemodulator(const MultiCarrierDPSKConfig& cfg)
        : config_(cfg)
        , carrier_freqs_(cfg.getCarrierFreqs())
        , prev_symbols_(cfg.num_carriers, Complex(1.0f, 0.0f))
        , chirp_sync_(cfg.getChirpConfig())
        , state_(State::IDLE)
        , cfo_hz_(0.0f)
        , chirp_position_(-1)
        , last_chirp_corr_(0.0f)
    {
        // Calculate expected sizes
        chirp_samples_ = chirp_sync_.getTotalSamples();
        training_samples_ = cfg.training_symbols * cfg.samples_per_symbol;
        ref_samples_ = cfg.samples_per_symbol;
        preamble_samples_ = chirp_samples_ + training_samples_ + ref_samples_;
    }

    // Process incoming samples (like OFDM demodulator)
    // Returns true when a frame is ready (soft bits available)
    bool process(SampleSpan samples) {
        // Append to internal buffer
        sample_buffer_.insert(sample_buffer_.end(), samples.begin(), samples.end());

        // State machine
        switch (state_) {
            case State::IDLE:
                return processIdle();

            case State::GOT_CHIRP:
                return processGotChirp();

            case State::FRAME_READY:
                // Already have a frame ready, don't process more until getSoftBits() called
                return true;
        }
        return false;
    }

    // Get soft bits from demodulated frame
    // Untracked counterpart of the last demodulateSoft() output (empty unless the residual
    // tracker applied a correction). Consumed once.
    std::vector<float> takeUntrackedSoftBits() { return std::move(untracked_soft_bits_); }

    std::vector<float> getSoftBits() {
        auto result = std::move(soft_bits_);
        soft_bits_.clear();
        if (state_ == State::FRAME_READY) {
            state_ = State::IDLE;
        }
        return result;
    }

    // Check if synchronized (found chirp)
    bool isSynced() const {
        return state_ == State::GOT_CHIRP || state_ == State::FRAME_READY;
    }

    // Check if frame is ready
    bool isFrameReady() const {
        return state_ == State::FRAME_READY;
    }

    // Check if has pending data to process
    bool hasPendingData() const {
        return !sample_buffer_.empty() || state_ != State::IDLE;
    }

    // Get estimated CFO
    float getEstimatedCFO() const { return cfo_hz_; }
    bool hasEstimatedSNR() const { return last_snr_valid_; }
    float getEstimatedSNR() const { return last_snr_db_; }

    // Data-aided fade-averaged SNR over the last demodulated DATA span (#58 /
    // BUG-CONNECT-SNR-VARIANCE). Unlike the training estimate (~170 ms = ONE
    // fade state), this averages per-symbol differential SNR linearly across
    // the whole frame (a CONNECT frame spans seconds ~ multiple coherence
    // times) -> fade-averaged by construction. Validity here means "enough
    // data symbols were measured"; the CONSUMER must additionally gate on the
    // frame's LDPC decode success (decode-then-measure) before trusting it.
    bool hasDataAidedSNR() const { return last_data_aided_snr_valid_; }
    float getDataAidedSNRdB() const { return last_data_aided_snr_db_; }

    // PHYSICAL in-band channel SNR (handoff §2): pure power ratio of the
    // received training span vs an externally supplied noise reference —
    // no phase model, so unlike the training/data-aided estimators it reads
    // the CHANNEL's S:N, not the demod-usable margin. The reference must be
    // measured at BURST TIME on the same chain (the decoder's inter-chirp-gap
    // RMS): S:N-holding channel simulators scale idle noise differently from
    // burst noise, and real-radio fade state matches only within the frame.
    void setNoiseReferenceRMS(float rms) { noise_ref_rms_ = rms; }
    float noiseReferenceRMS() const { return noise_ref_rms_; }
    bool hasPhysicalSNR() const { return last_physical_snr_valid_; }
    // The last DPSK frame's noise-referenced in-band SNR (noise bins, ratio of the means) and the
    // CV of its per-symbol noise level (0 on stationary noise, large under atmospheric crashes).
    bool hasNoiseBinSNR() const { return last_noise_bin_snr_valid_; }
    float getNoiseBinSNRdB() const { return last_noise_bin_snr_db_; }
    float getNoiseLevelCV() const { return noise_bin_level_cv_; }
    float getNoiseBinMeanSNRdB() const { return noise_bin_mean_snr_db_; }  // ratio of the means
    // The last frame's noise as the decoder saw it: each data symbol's level over the frame mean
    // (shrunk, NoiseLevelProfile) and the mean as a white-noise variance per sample at the carriers
    // (empty / 0 when unmeasured). The up-step margin test adds noise shaped like it.
    const std::vector<double>& lastNoiseLevels() const { return last_noise_levels_; }
    double lastNoiseVariancePerSample() const { return last_noise_var_per_sample_; }
    // Samples from the start of a frame span (training) to its first data symbol.
    size_t preambleSamples() const { return training_samples_ + ref_samples_; }
    float getPhysicalSNRdB() const { return last_physical_snr_db_; }

    // Set CFO (from external estimation like dual chirp)
    void setCFO(float cfo_hz) { cfo_hz_ = cfo_hz; cfo_initial_phase_ = 0.0f; }

    // Set CFO with initial phase (for continuous audio streams where CFO has accumulated)
    // initial_phase_rad: the accumulated CFO phase at the start of samples
    void setCFOWithPhase(float cfo_hz, float initial_phase_rad) {
        cfo_hz_ = cfo_hz;
        cfo_initial_phase_ = initial_phase_rad;
    }


    // Set chirp detected externally (bypass internal chirp detection)
    // Call this when using external detectSync() and passing training+ref+data samples
    // (not data-only - the demodulator needs training and ref for CFO refinement and reference)
    void setChirpDetected(float cfo_hz = 0.0f) {
        cfo_hz_ = cfo_hz;
        state_ = State::GOT_CHIRP;
        external_chirp_detected_ = true;  // Flag to adjust offsets in processGotChirp
        sample_buffer_.clear();  // Clear any stale samples
    }

    // Get last chirp correlation value
    float getLastChirpCorrelation() const { return last_chirp_corr_; }

    // Get combined fading index (frequency selectivity + temporal variation)
    // Combines frequency CV (multipath) with temporal CV (Doppler spread)
    // This separates Good (low Doppler) from Moderate (high Doppler) channels
    float getFadingIndex() const {
        float freq_cv = getFrequencyFadingIndex();
        // beta=1.0 weights temporal variation equally with frequency selectivity
        // Temporal CV is the key differentiator: Good ~0.02-0.05, Moderate ~0.10-0.20
        constexpr float beta = 1.0f;
        return freq_cv + beta * temporal_fading_index_;
    }

    // Get frequency-domain fading index only (CV of per-carrier magnitudes)
    float getFrequencyFadingIndex() const {
        if (carrier_magnitudes_.empty()) return 0.0f;

        // Calculate mean
        float sum = 0.0f;
        for (float m : carrier_magnitudes_) sum += m;
        float mean = sum / carrier_magnitudes_.size();

        if (mean < 0.001f) return 0.0f;  // No signal

        // Calculate standard deviation
        float var_sum = 0.0f;
        for (float m : carrier_magnitudes_) {
            float diff = m - mean;
            var_sum += diff * diff;
        }
        float std_dev = std::sqrt(var_sum / carrier_magnitudes_.size());

        // Coefficient of variation (normalized std dev)
        return std_dev / mean;
    }

    // Get temporal fading index only (Doppler-related magnitude variation over time)
    float getTemporalFadingIndex() const { return temporal_fading_index_; }

    // Check if channel appears to be fading based on combined fading index
    // threshold: fading index above this is considered "fading" (default 0.65)
    bool isFading(float threshold = 0.65f) const {
        return getFadingIndex() > threshold;
    }

    // Set expected data size in bytes (to know when frame is complete)
    void setExpectedDataBytes(size_t bytes) {
        expected_data_bytes_ = bytes;
    }

    // Reset state
    void reset() {
        state_ = State::IDLE;
        sample_buffer_.clear();
        soft_bits_.clear();
        prev_symbols_.assign(config_.num_carriers, Complex(1.0f, 0.0f));
        cfo_hz_ = 0.0f;
        last_physical_snr_valid_ = false;
        last_physical_snr_db_ = 0.0f;
        noise_ref_rms_ = 0.0f;
        cfo_initial_phase_ = 0.0f;
        corr_cfo_hz_ = 0.0f;
        corr_origin_ = nullptr;
        corr_origin_phase_ = 0.0;
        corr_next_phase_ = 0.0;
        external_chirp_detected_ = false;
        chirp_position_ = -1;
        last_chirp_corr_ = 0.0f;
        expected_data_bytes_ = 0;
        carrier_magnitudes_.clear();
        temporal_fading_index_ = 0.0f;
        last_snr_valid_ = false;
        last_snr_db_ = 0.0f;
        last_data_aided_snr_valid_ = false;
        last_data_aided_snr_db_ = 0.0f;
    }

    const MultiCarrierDPSKConfig& getConfig() const { return config_; }

    // --- Legacy API for backward compatibility ---
    // These are used by existing code that manually handles chirp detection

    void processTraining(SampleSpan training) {
        if (training.size() < training_samples_) return;

        // Estimate RESIDUAL CFO from training sequence phase progression
        // This measures what's LEFT after any pre-set CFO (from dual chirp) is applied
        // Note: demodulateOneSymbol uses current cfo_hz_, so if dual chirp pre-set it,
        // this will estimate the residual (should be near zero if dual chirp is accurate)
        std::vector<Complex> sym0(config_.num_carriers);
        std::vector<Complex> sym1(config_.num_carriers);

        for (int c = 0; c < config_.num_carriers; c++) {
            sym0[c] = demodulateOneSymbol(training.data(), c);
            sym1[c] = demodulateOneSymbol(training.data() + config_.samples_per_symbol, c);
        }

        float phase_diff_sum = 0.0f;
        for (int c = 0; c < config_.num_carriers; c++) {
            float expected_phase = (c * 1 - c * 0) * M_PI / 2.0f;
            Complex expected_diff = std::polar(1.0f, expected_phase);
            Complex actual_diff = sym1[c] * std::conj(sym0[c]);
            Complex error = actual_diff * std::conj(expected_diff);
            phase_diff_sum += std::arg(error);
        }

        float avg_phase_error = phase_diff_sum / config_.num_carriers;
        float symbol_duration = config_.samples_per_symbol / config_.sample_rate;
        float residual_cfo = avg_phase_error / (2.0f * M_PI * symbol_duration);

        // ADD residual to existing CFO (don't replace)
        // This allows dual chirp to pre-set rough CFO, training refines it
        cfo_hz_ += residual_cfo;
        cfo_hz_ = std::clamp(cfo_hz_, -sync::kCfoAcquisitionRangeHz, sync::kCfoAcquisitionRangeHz);
    }

    void setReference(SampleSpan ref_symbol) {
        if (ref_symbol.size() < (size_t)config_.samples_per_symbol) return;

        for (int c = 0; c < config_.num_carriers; c++) {
            prev_symbols_[c] = demodulateOneSymbol(ref_symbol.data(), c);
            if (std::abs(prev_symbols_[c]) > 0.001f) {
                prev_symbols_[c] /= std::abs(prev_symbols_[c]);
            } else {
                prev_symbols_[c] = Complex(1.0f, 0.0f);
            }
        }
    }

    // log I0(x), the noncoherent tone likelihood (polynomial fits, A&S 9.8.1/9.8.2; |rel err| < 2e-7).
    static double logBesselI0(double x) {
        if (x < 3.75) {
            const double t = (x / 3.75) * (x / 3.75);
            return std::log(1.0 + t * (3.5156229 + t * (3.0899424 + t * (1.2067492 +
                            t * (0.2659732 + t * (0.0360768 + t * 0.0045813))))));
        }
        const double t = 3.75 / x;
        return x - 0.5 * std::log(x) +
               std::log(0.39894228 + t * (0.01328592 + t * (0.00225319 + t * (-0.00157565 +
                        t * (0.00916281 + t * (-0.02057706 + t * (0.02635537 +
                        t * (-0.01647633 + t * 0.00392377))))))));
    }

    // What one M-FSK frame's demodulation saw: every tone's correlator energy per symbol, the frame's
    // noise s2 and frame-wide signal energy a2 (the EM prior). Copies of the same frame (handshake
    // retries) are demodulated jointly from these (jointMfskSoftBits).
    struct MfskObservation {
        int tones = 0;
        size_t symbols = 0;
        std::vector<double> E, mag;  // [symbol * tones + tone]
        double s2 = 0.0;             // the frame's mean noise per tone
        std::vector<double> s2_sym;  // each symbol's noise per tone (empty: s2 throughout)
        double a2 = 0.0;
        double noiseAt(size_t s) const { return s < s2_sym.size() ? s2_sym[s] : s2; }
    };
    const MfskObservation& lastMfskObservation() const { return last_mfsk_observation_; }

    // INV-HANDSHAKE-COMBINE-001: noncoherent M-FSK demodulation of K copies of one frame. Every copy
    // carries the same tone at each symbol, so the posterior of the sent tone is the product of the
    // copies' likelihoods (sum of their log-I0 tone metrics), each copy's amplitudes are re-estimated
    // from that joint posterior (the per-copy EM of demodulateMfskSoft, which at low SNR otherwise
    // fits noise peaks), and the bit LLRs come from the summed tone metrics. Summing per-copy BIT
    // LLRs instead throws away the joint tone structure (4 bits ride one tone) before combining.
    // One copy gives demodulateMfskSoft's bits exactly.
    //
    // tone_masks (INV-MCDPSK-DATA-COMBINE-001): copies of one frame whose codewords differ by a KNOWN
    // bit pattern (a DATA frame resent with another end-of-turn flag: the turbo code is linear, so the
    // two codewords differ by a fixed pattern). (*tone_masks)[k], when non-null, holds one value per
    // symbol: copy k sent tone (t XOR mask) where the first copy sent tone t (tones carry bits in
    // natural binary, so a bit flip is an XOR of the tone index). The masks move only the tone LABELS:
    // each copy's amplitudes are still estimated over its PHYSICAL neighbouring tones. The bits come
    // out for the first copy's codeword. nullptr (or a null entry) = the same codeword.
    static std::vector<float> jointMfskSoftBits(
        const std::vector<const MfskObservation*>& copies, int bits_per_symbol,
        const std::vector<const std::vector<uint8_t>*>* tone_masks = nullptr) {
        std::vector<float> soft_bits;
        if (copies.empty() || copies[0] == nullptr) return soft_bits;
        const size_t m_sz = static_cast<size_t>(copies[0]->tones);
        const size_t nsym = copies[0]->symbols;
        if (m_sz < 2 || nsym == 0) return soft_bits;
        for (const auto* c : copies) {
            if (!c || static_cast<size_t>(c->tones) != m_sz || c->symbols != nsym ||
                c->E.size() != nsym * m_sz || !(c->s2 > 0.0)) {
                return soft_bits;
            }
        }
        if (tone_masks && tone_masks->size() != copies.size()) return soft_bits;
        auto maskOf = [&](size_t k, size_t s) -> size_t {
            if (!tone_masks) return 0;
            const std::vector<uint8_t>* mk = (*tone_masks)[k];
            return (mk && s < mk->size()) ? static_cast<size_t>((*mk)[s]) % m_sz : 0;
        };
        const size_t K = copies.size();
        const long M = static_cast<long>(m_sz);
        constexpr long kWin = 12;
        constexpr int kEmIterations = 2;
        std::vector<std::vector<double>> amp(K);
        for (size_t k = 0; k < K; ++k) amp[k].assign(nsym * m_sz, std::sqrt(copies[k]->a2));
        std::vector<double> lam(m_sz), post(nsym * m_sz);
        auto metrics = [&](size_t s) {
            double mx = -1e300;
            for (size_t m = 0; m < m_sz; ++m) {
                double v = 0.0;
                for (size_t k = 0; k < K; ++k) {
                    const size_t i = s * m_sz + (m ^ maskOf(k, s));  // copy k's physical tone
                    const double a = amp[k][i];
                    const double s2 = copies[k]->noiseAt(s);
                    v += logBesselI0(2.0 * a * copies[k]->mag[i] / s2) - a * a / s2;
                }
                lam[m] = v;
                mx = std::max(mx, v);
            }
            return mx;
        };
        for (int it = 0; it < kEmIterations; ++it) {
            for (size_t s = 0; s < nsym; ++s) {
                const double mx = metrics(s);
                double z = 0.0;
                for (size_t m = 0; m < m_sz; ++m) z += std::exp(lam[m] - mx);
                for (size_t m = 0; m < m_sz; ++m) post[s * m_sz + m] = std::exp(lam[m] - mx) / z;
            }
            for (size_t k = 0; k < K; ++k) {
                const auto& E = copies[k]->E;
                const auto& obs = *copies[k];
                const double a2 = copies[k]->a2;
                for (size_t s = 0; s < nsym; ++s) {
                    for (size_t m = 0; m < m_sz; ++m) {
                        double num = 0.0, den = 0.0;
                        for (long ds = -kWin; ds <= kWin; ++ds) {
                            const long ss = static_cast<long>(s) + ds;
                            if (ss < 0 || ss >= static_cast<long>(nsym)) continue;
                            for (long dm = -1; dm <= 1; ++dm) {
                                const long mm = static_cast<long>(m) + dm;
                                if (mm < 0 || mm >= M) continue;
                                // Physical tone mm of copy k; its posterior is that of the first
                                // copy's tone label mm XOR mask.
                                const size_t i = static_cast<size_t>(ss) * m_sz + static_cast<size_t>(mm);
                                const size_t pi = static_cast<size_t>(ss) * m_sz +
                                                  (static_cast<size_t>(mm) ^ maskOf(k, static_cast<size_t>(ss)));
                                num += post[pi] * (E[i] - obs.noiseAt(static_cast<size_t>(ss)));
                                den += post[pi];
                            }
                        }
                        amp[k][s * m_sz + m] = std::sqrt(std::max((num + a2) / (den + 1.0), 0.01 * a2));
                    }
                }
            }
        }
        const int bps = bits_per_symbol;
        soft_bits.reserve(nsym * static_cast<size_t>(bps));
        for (size_t s = 0; s < nsym; ++s) {
            metrics(s);
            for (int b = 0; b < bps; ++b) {
                double l0 = -1e300, l1 = -1e300;
                for (long m = 0; m < M; ++m) {
                    double& acc = ((m >> (bps - 1 - b)) & 1) ? l1 : l0;
                    const double v = lam[static_cast<size_t>(m)];
                    acc = (acc < v) ? v + std::log1p(std::exp(acc - v))
                                    : acc + std::log1p(std::exp(v - acc));
                }
                soft_bits.push_back(static_cast<float>(std::clamp(l0 - l1, -20.0, 20.0)));
            }
        }
        return soft_bits;
    }

    // M-FSK soft demodulation (config_.mfsk_tones). Per symbol time, the complex correlation with
    // every tone at tone + CFO (the same continuous-CFO correlator as the DPSK carriers). Under
    // noise each correlator is circular Gaussian with power s2 per symbol; one tone also carries
    // the signal, amplitude a. The bit LLRs are the exact noncoherent ones: tone metric
    // log I0(2 a |r| / s2) - a^2 / s2, log-sum-exp over the tones carrying each bit value.
    //   s2: median of the non-maximal tone energies / ln 2 (exponential median), one value per
    //       frame (the noise floor does not fade).
    //   a:  per tone and symbol, EM over the frame: the posterior of the sent tone under the
    //       current amplitudes, then each tone's a^2 from its posterior-weighted excess energy
    //       over +-kWin symbols and the neighbouring tones (a fade moves in time and frequency),
    //       with one frame-wide observation as a prior so a sparse window stays sane. Frame-wide
    //       a^2 = E[sum of tone energies] - M s2, unbiased at any SNR (the maximal tone is often a
    //       noise peak at low SNR). Measured (tools/mfsk_proto): 16-FSK R1/2 decodes
    //       20/20 at the GUI gate's -10 dB AWGN on a peak-limited TX.
    std::vector<float> demodulateMfskSoft(SampleSpan data) {
        const int M = config_.mfsk_tones;
        const int bps = config_.bitsPerSymbolTime();
        const int N = config_.samples_per_symbol;
        const int num_symbols = static_cast<int>(data.size()) / N;
        std::vector<float> soft_bits;
        if (num_symbols <= 0 || M < 2) return soft_bits;
        const auto tones = config_.getMfskToneFreqs();
        const double fs = static_cast<double>(config_.sample_rate);
        const size_t nsym = static_cast<size_t>(num_symbols);
        const size_t m_sz = static_cast<size_t>(M);
        std::vector<double> mag(nsym * m_sz), E(nsym * m_sz);
        for (size_t s = 0; s < nsym; ++s) {
            const float* sym = data.data() + s * static_cast<size_t>(N);
            double cfo_phase0 = 0.0;
            if (corr_cfo_hz_ != 0.0f && corr_origin_ != nullptr) {
                cfo_phase0 = corr_origin_phase_ + 2.0 * M_PI * static_cast<double>(corr_cfo_hz_) *
                                                      static_cast<double>(sym - corr_origin_) / fs;
            }
            for (size_t m = 0; m < m_sz; ++m) {
                const double w = 2.0 * M_PI * (static_cast<double>(tones[m]) +
                                               static_cast<double>(corr_cfo_hz_)) / fs;
                double re = 0.0, im = 0.0;
                double ph = std::fmod(cfo_phase0, 2.0 * M_PI);
                for (int i = 0; i < N; ++i) {
                    re += static_cast<double>(sym[i]) * std::cos(ph);
                    im -= static_cast<double>(sym[i]) * std::sin(ph);
                    ph += w;
                }
                E[s * m_sz + m] = re * re + im * im;
                mag[s * m_sz + m] = std::sqrt(E[s * m_sz + m]);
            }
        }
        std::vector<double> rest;
        rest.reserve(nsym * (m_sz - 1));
        double sum_all = 0.0;
        for (size_t s = 0; s < nsym; ++s) {
            const auto b = E.begin() + static_cast<std::ptrdiff_t>(s * m_sz);
            const auto mx = std::max_element(b, b + M);
            for (auto it = b; it != b + M; ++it) {
                sum_all += *it;
                if (it != mx) rest.push_back(*it);
            }
        }
        const auto mid = rest.begin() + static_cast<std::ptrdiff_t>(rest.size() / 2);
        std::nth_element(rest.begin(), mid, rest.end());
        double s2 = std::max(*mid / std::log(2.0), 1e-30);
        // Each symbol's own noise (INV-MCDPSK-NOISE-BINS-001): the tones other than the strongest
        // carry only noise. The frame-wide median above is the noise BETWEEN atmospheric crashes.
        const NoiseLevelProfile noise_prof = mfskNoiseProfile(E, nsym, m_sz);
        std::vector<double> s2_sym;
        if (noise_prof.valid) {
            s2 = std::max(noise_prof.mean, 1e-30);
            s2_sym = noise_prof.shrunk;
            for (auto& v : s2_sym) v = std::max(v, 1e-3 * s2);
        }
        auto noise_at = [&](size_t sym) { return s2_sym.empty() ? s2 : s2_sym[sym]; };
        const double a2 = std::max(sum_all / static_cast<double>(nsym) - static_cast<double>(M) * s2,
                                   1e-3 * s2);
        last_mfsk_observation_.tones = M;
        last_mfsk_observation_.symbols = nsym;
        last_mfsk_observation_.E = E;
        last_mfsk_observation_.mag = mag;
        last_mfsk_observation_.s2 = s2;
        last_mfsk_observation_.s2_sym = s2_sym;
        last_mfsk_observation_.a2 = a2;
        noise_bin_level_cv_ = static_cast<float>(noise_prof.levelCv());
        if (noise_prof.valid) {
            // The tone correlator (an unnormalized sum over n samples) of white noise of variance v per
            // sample has energy n v.
            last_noise_var_per_sample_ = s2 / static_cast<double>(N);
            last_noise_levels_.resize(s2_sym.size());
            for (size_t k = 0; k < s2_sym.size(); ++k) last_noise_levels_[k] = s2_sym[k] / s2;
        }
        constexpr long kWin = 12;
        constexpr int kEmIterations = 2;
        std::vector<double> amp(nsym * m_sz, std::sqrt(a2));
        std::vector<double> lam(m_sz), post(nsym * m_sz);
        auto metrics = [&](size_t s) {
            double mx = -1e300;
            const double s2s = noise_at(s);
            for (size_t m = 0; m < m_sz; ++m) {
                const size_t i = s * m_sz + m;
                lam[m] = logBesselI0(2.0 * amp[i] * mag[i] / s2s) - amp[i] * amp[i] / s2s;
                mx = std::max(mx, lam[m]);
            }
            return mx;
        };
        for (int it = 0; it < kEmIterations; ++it) {
            for (size_t s = 0; s < nsym; ++s) {
                const double mx = metrics(s);
                double z = 0.0;
                for (size_t m = 0; m < m_sz; ++m) z += std::exp(lam[m] - mx);
                for (size_t m = 0; m < m_sz; ++m) post[s * m_sz + m] = std::exp(lam[m] - mx) / z;
            }
            for (size_t s = 0; s < nsym; ++s) {
                for (size_t m = 0; m < m_sz; ++m) {
                    double num = 0.0, den = 0.0;
                    for (long ds = -kWin; ds <= kWin; ++ds) {
                        const long ss = static_cast<long>(s) + ds;
                        if (ss < 0 || ss >= static_cast<long>(nsym)) continue;
                        for (long dm = -1; dm <= 1; ++dm) {
                            const long mm = static_cast<long>(m) + dm;
                            if (mm < 0 || mm >= M) continue;
                            const size_t i = static_cast<size_t>(ss) * m_sz + static_cast<size_t>(mm);
                            num += post[i] * (E[i] - noise_at(static_cast<size_t>(ss)));
                            den += post[i];
                        }
                    }
                    amp[s * m_sz + m] = std::sqrt(std::max((num + a2) / (den + 1.0), 0.01 * a2));
                }
            }
        }
        soft_bits.reserve(nsym * static_cast<size_t>(bps));
        for (size_t s = 0; s < nsym; ++s) {
            metrics(s);
            for (int b = 0; b < bps; ++b) {
                double l0 = -1e300, l1 = -1e300;
                for (int m = 0; m < M; ++m) {
                    double& acc = ((m >> (bps - 1 - b)) & 1) ? l1 : l0;
                    const double v = lam[static_cast<size_t>(m)];
                    acc = (acc < v) ? v + std::log1p(std::exp(acc - v))
                                    : acc + std::log1p(std::exp(v - acc));
                }
                soft_bits.push_back(static_cast<float>(std::clamp(l0 - l1, -20.0, 20.0)));
            }
        }
        // Fading index, noise-corrected. At the decided tone E = |a + n|^2 with n ~ CN(0, s2): without
        // fading E has mean a^2 + s2 and variance 2 a^2 s2 + s2^2. Only the variance beyond that is the
        // channel's. Temporal: the excess variance of E over the frame (confident symbols only, so a
        // wrong tone decision is not read as a fade), as an amplitude CV ~ power CV / 2. Frequency:
        // the per-tone mean powers' spread beyond their estimation variance. At low SNR the raw
        // amplitude spread is all noise: uncorrected, AWGN reads 0.55-0.8 (a fading class) at -4..-10 dB,
        // which moves the connect pick to its fading threshold.
        {
            std::vector<double> tone_sum(m_sz, 0.0);
            std::vector<int> tone_n(m_sz, 0);
            double e_sum = 0.0, e_sq = 0.0;
            int n_conf = 0;
            for (size_t s = 0; s < nsym; ++s) {
                size_t best = 0;
                for (size_t m = 1; m < m_sz; ++m) {
                    if (post[s * m_sz + m] > post[s * m_sz + best]) best = m;
                }
                if (post[s * m_sz + best] < 0.9) continue;
                const double e = E[s * m_sz + best];
                e_sum += e;
                e_sq += e * e;
                ++n_conf;
                tone_sum[best] += e;
                ++tone_n[best];
            }
            temporal_fading_index_ = 0.0f;
            carrier_magnitudes_.assign(m_sz, 0.0f);
            if (n_conf >= 8) {
                const double mean_e = e_sum / n_conf;
                const double a2_hat = std::max(mean_e - s2, 1e-3 * s2);
                // The part of the decided tone's power variance the noise explains - its swing
                // included (a crash is not a fade).
                const double noise_var = noise_prof.valid ? noise_prof.noiseVarianceOfPower(1.0, a2_hat)
                                                          : 2.0 * a2_hat * s2 + s2 * s2;
                const double var_e = std::max(0.0, e_sq / n_conf - mean_e * mean_e);
                const double fade_var = std::max(0.0, var_e - noise_var);
                temporal_fading_index_ = static_cast<float>(0.5 * std::sqrt(fade_var) / a2_hat);
                // Per-tone mean power minus the noise, shrunk toward the frame mean by its estimation
                // variance (tones seen few times carry little evidence).
                double tone_var_sum = 0.0, est_var_sum = 0.0;
                int tones_used = 0;
                for (size_t m = 0; m < m_sz; ++m) {
                    if (tone_n[m] < 2) continue;
                    const double p_m = tone_sum[m] / tone_n[m] - s2;
                    tone_var_sum += (p_m - a2_hat) * (p_m - a2_hat);
                    est_var_sum += noise_var / tone_n[m];
                    ++tones_used;
                }
                const double freq_cv =
                    tones_used >= 3
                        ? std::sqrt(std::max(0.0, (tone_var_sum - est_var_sum) / tones_used)) / a2_hat
                        : 0.0;
                // carrier_magnitudes_ feeds getFrequencyFadingIndex() (CV of its entries): encode the
                // corrected power CV as amplitudes 1 +- cv/2 alternating, which have exactly that CV.
                for (size_t m = 0; m < m_sz; ++m) {
                    carrier_magnitudes_[m] =
                        static_cast<float>(1.0 + ((m % 2) ? 0.5 : -0.5) * freq_cv);
                }
            }
        }
        // Data-aided in-band SNR: Es/N0 = a^2 / s2 per symbol, over the in-band noise bandwidth
        // (inBandNoiseBandwidthHz, the reference FIR's) - then reported DBPSK-EQUIVALENT (kMfskOverDbpskReadingDb):
        // every MC-DPSK threshold (the connect pick, the follow's crossings) is calibrated on the
        // DPSK frames' readings, and a 16-FSK frame carries more average power at the same peak.
        // The RATIO OF THE MEANS (mean signal over the frame's mean noise, crashes at their power). The
        // reading decides OFDM entry and the up-crossing, and OFDM's decoder knows no per-symbol noise:
        // under crashes its effective SNR is the mean, not the capacity-equivalent one these metrics
        // extract (NoiseLevelProfile::effectiveSnr, which credited a 40m power-line bed's quiet into a
        // premature crossing: GUI 0 dB 304 s against 177 s on MC-DPSK).
        const double snr_inband = (a2 / s2) * static_cast<double>(config_.getSymbolRate()) /
                                  inBandNoiseBandwidthHz(config_.sample_rate);
        last_data_aided_snr_valid_ = false;
        if (snr_inband > 0.0 && std::isfinite(snr_inband)) {
            last_data_aided_snr_db_ = std::clamp(
                static_cast<float>(10.0 * std::log10(snr_inband)) - kMfskOverDbpskReadingDb,
                -20.0f, 60.0f);
            last_data_aided_snr_valid_ = true;
        }
        return soft_bits;
    }

    std::vector<float> demodulateSoft(SampleSpan data) {
        last_noise_levels_.clear();
        last_noise_var_per_sample_ = 0.0;
        if (config_.isMfsk()) {
            return demodulateMfskSoft(data);
        }
        int num_symbols = data.size() / config_.samples_per_symbol;
        std::vector<float> soft_bits;
        soft_bits.reserve(num_symbols * config_.num_carriers * config_.bits_per_symbol);

        // Track per-carrier magnitudes for fading detection
        std::vector<float> carrier_mag_sum(config_.num_carriers, 0.0f);
        std::vector<float> carrier_mag_sq_sum(config_.num_carriers, 0.0f);  // For temporal variance

        // Per-symbol total magnitude for silence detection
        std::vector<float> sym_total_mag(num_symbols, 0.0f);

        // Cache differential phases for two-pass demodulation
        std::vector<float> cached_phases(num_symbols * config_.num_carriers);
        // Complex symbols per carrier, for the noise-corrected temporal fading index.
        std::vector<Complex> cached_syms(static_cast<size_t>(num_symbols) * config_.num_carriers);

        // Phase noise estimation accumulators
        float noise_sum = 0.0f;
        int noise_count = 0;

        // The noise the decoder sees, per symbol: the bins between the carriers
        // (INV-MCDPSK-NOISE-BINS-001, noiseBinPowers).
        const NoiseBinPlan& noise_plan = noiseBinPlan();
        const size_t n_bins = noise_plan.valid ? noise_plan.freqs_hz.size() : 0;
        std::vector<double> noise_bins(static_cast<size_t>(num_symbols) * n_bins, 0.0);

        // Pass 1: Demodulate all symbols, cache phases, estimate phase noise
        for (int sym = 0; sym < num_symbols; sym++) {
            const float* sym_data = data.data() + sym * config_.samples_per_symbol;
            if (n_bins > 0) {
                noiseBinPowers(sym_data, noise_plan,
                               noise_bins.data() + static_cast<size_t>(sym) * n_bins);
            }

            for (int c = 0; c < config_.num_carriers; c++) {
                Complex current = demodulateOneSymbol(sym_data, c);
                float mag = std::abs(current);
                cached_syms[static_cast<size_t>(sym) * config_.num_carriers + c] = current;

                sym_total_mag[sym] += mag;

                // Accumulate magnitude for fading detection
                carrier_mag_sum[c] += mag;
                carrier_mag_sq_sum[c] += mag * mag;  // For temporal variance

                Complex normalized = (mag > 0.0001f) ? current / mag : Complex(1.0f, 0.0f);
                Complex diff = normalized * std::conj(prev_symbols_[c]);
                prev_symbols_[c] = normalized;

                float phase = std::arg(diff);
                cached_phases[sym * config_.num_carriers + c] = phase;

                // Estimate phase noise: find nearest ideal constellation point
                if (config_.bits_per_symbol == 2) {
                    // DQPSK ideal phases: ±π/4, ±3π/4
                    // Quantize to nearest multiple of π/2, offset by π/4
                    float shifted = phase - (float)M_PI / 4.0f;
                    float nearest_idx = std::round(shifted / ((float)M_PI / 2.0f));
                    float ideal_phase = nearest_idx * (float)M_PI / 2.0f + (float)M_PI / 4.0f;
                    float phase_error = phase - ideal_phase;
                    // Wrap to [-π, π]
                    while (phase_error > (float)M_PI) phase_error -= 2.0f * (float)M_PI;
                    while (phase_error < -(float)M_PI) phase_error += 2.0f * (float)M_PI;
                    noise_sum += phase_error * phase_error;
                    noise_count++;
                } else {
                    // DBPSK ideal phases: 0, π
                    float nearest_idx = std::round(phase / (float)M_PI);
                    float ideal_phase = nearest_idx * (float)M_PI;
                    float phase_error = phase - ideal_phase;
                    while (phase_error > (float)M_PI) phase_error -= 2.0f * (float)M_PI;
                    while (phase_error < -(float)M_PI) phase_error += 2.0f * (float)M_PI;
                    noise_sum += phase_error * phase_error;
                    noise_count++;
                }
            }
        }

        // --- Sample-clock-offset + residual-CFO tracking (multi-carrier-native) ---
        // A transmit/receive sample-CLOCK mismatch (ppm) is physically distinct from a
        // dial/carrier-frequency offset. A clock offset eps rotates each carrier's
        // per-symbol differential phase by 2*pi*f_c*eps*T_sym -- PROPORTIONAL to the
        // carrier frequency f_c -- whereas a dial CFO rotates every carrier by the SAME
        // constant. The upstream single-band CFO correction removes only the constant
        // part, leaving a frequency-proportional residual that this fixed integer symbol
        // grid cannot otherwise track, so the tail of a multi-second frame decodes to
        // garbage on a real soundcard pair (the asymmetric handshake failure that never
        // appears in the shared-clock simulator, where both stations share one clock).
        //
        // Recover it with NO per-modulation magic constant: decision-direct each carrier's
        // mean residual differential phase (circular mean, wrap-robust), then do a
        // magnitude-weighted least-squares fit  residual(f) = a + b*f  across carriers.
        // Intercept a = residual dial-CFO term; slope b = clock offset. Subtract the FITTED
        // per-carrier rotation theta_c = a + b*f_c from every symbol -- removing both terms
        // by construction for DBPSK/DQPSK/D8PSK alike. Deadband-gated: when the fit is ~0
        // (the simulator, or a well-clocked pair) theta_c == 0 and this is a strict no-op,
        // so existing behavior and tests are unchanged.
        std::vector<float> theta_c(config_.num_carriers, 0.0f);
        bool clock_corr_active = false;
        if (config_.track_clock_offset && num_symbols >= 8 && config_.num_carriers >= 3) {
            const float two_pi = 2.0f * (float)M_PI;
            const float quad = (float)M_PI / 2.0f;
            std::vector<float> resid(config_.num_carriers, 0.0f);
            std::vector<float> wgt(config_.num_carriers, 0.0f);
            for (int c = 0; c < config_.num_carriers; c++) {
                Complex acc(0.0f, 0.0f);
                for (int sym = 0; sym < num_symbols; sym++) {
                    float phase = cached_phases[sym * config_.num_carriers + c];
                    float r;
                    if (config_.bits_per_symbol == 2) {
                        float shifted = phase - (float)M_PI / 4.0f;
                        float k = std::round(shifted / quad);
                        r = phase - (k * quad + (float)M_PI / 4.0f);
                    } else {
                        float k = std::round(phase / (float)M_PI);
                        r = phase - k * (float)M_PI;
                    }
                    while (r > (float)M_PI) r -= two_pi;
                    while (r < -(float)M_PI) r += two_pi;
                    acc += std::polar(1.0f, r);
                }
                resid[c] = std::arg(acc);
                // Weight by signal strength AND estimate concentration (|R|/N in [0,1]):
                // faded or noisy carriers (low concentration) contribute little to the fit.
                float conc = std::abs(acc) / (float)num_symbols;
                float mag = carrier_mag_sum[c] / (float)num_symbols;
                wgt[c] = mag * conc;
            }
            double Sw = 0, Sx = 0, Sy = 0, Sxx = 0, Sxy = 0;
            int used = 0;
            for (int c = 0; c < config_.num_carriers; c++) {
                if (wgt[c] <= 1e-6f) continue;
                double w = wgt[c], x = carrier_freqs_[c], y = resid[c];
                Sw += w; Sx += w * x; Sy += w * y; Sxx += w * x * x; Sxy += w * x * y;
                used++;
            }
            if (used >= 3 && Sw > 0.0) {
                double denom = Sw * Sxx - Sx * Sx;
                if (std::abs(denom) > 1e-9) {
                    double b = (Sw * Sxy - Sx * Sy) / denom;  // rad / Hz / symbol (clock)
                    double a = (Sy - b * Sx) / Sw;            // rad / symbol      (dial CFO)
                    float max_theta = 0.0f;
                    for (int c = 0; c < config_.num_carriers; c++) {
                        theta_c[c] = (float)(a + b * carrier_freqs_[c]);
                        max_theta = std::max(max_theta, std::abs(theta_c[c]));
                    }
                    // Deadband ~2 deg/symbol (~0.26 Hz CFO, ~100 ppm at the band edge):
                    // below this the fixed grid already tolerates the offset, so do nothing.
                    constexpr float kClockDeadbandRad = 0.035f;
                    if (max_theta >= kClockDeadbandRad) {
                        clock_corr_active = true;
                        float t_sym = (float)config_.samples_per_symbol / config_.sample_rate;
                        LOG_DEMOD(DEBUG,
                                  "MC-DPSK clock-track ACTIVE: dial=%.2f Hz, edge rotation=%.1f deg/sym",
                                  (double)((float)a / (two_pi * t_sym)),
                                  (double)(max_theta * 180.0f / (float)M_PI));
                    } else {
                        std::fill(theta_c.begin(), theta_c.end(), 0.0f);
                    }
                }
            }
        }

        // --- Per-symbol common-phase tracking (slow carrier jitter) ---
        // A cheap transmitter's oscillator/clock jitter wanders the carrier phase across
        // the frame (measured ~+-7 Hz on a real USB dongle). It is COMMON to all carriers
        // and time-varying, so the per-frame theta_c above cannot remove it; left in place
        // it pushes the DQPSK differential past its +-45 deg decision boundary on the slow
        // swings and corrupts the payload while the short chirp survives. Track the common
        // differential phase decision-directed per symbol with a full-gain first-order loop
        // (re-anchors each symbol => drift-free, low lag). Three independent, physically
        // grounded gates decide whether to APPLY the result -- so it can help but never hurt
        // a frame the untracked demod would have decoded:
        //   * coherence  (mean |sum|/sum_w across carriers): a true common jitter is coherent
        //     across carriers (~1); per-carrier FADING is incoherent (~0) -> require high
        //     coherence, so this tracks jitter without chasing a fading channel.
        //   * activity   (RMS of the tracked phase): real jitter swings; a clean channel's
        //     few-degree decision-noise wobble does not -> deadband => strict no-op on clean.
        //   * lock       (RMS of the per-symbol prediction residual): a slow jitter tracks
        //     (small residual); jitter near/above the symbol rate cannot be followed (large
        //     residual) -> discard, so near-aliasing fast jitter falls back to untracked.
        std::vector<float> psi_per_sym(num_symbols, 0.0f);
        bool jitter_corr_active = false;
        if (config_.track_clock_offset && num_symbols >= 8 && config_.num_carriers >= 3) {
            const float two_pi = 2.0f * (float)M_PI;
            // Decision-FREE M-th-power common-phase estimate: raising the differential to
            // the M-th power (M=4 for DQPSK, 2 for DBPSK) annihilates the data modulation,
            // leaving M*(common phase) + a known data constant -- no decisions, so no
            // decision-directed cycle slips. Then LOW-PASS the M-th-power phasor across
            // symbols (centered moving average) BEFORE unwrapping: a narrow window cuts the
            // M-th-power noise (~sqrt(W), so the slow swing unwraps cleanly without
            // noise-induced slips) AND attenuates jitter near/above the symbol rate so it
            // cannot be mis-tracked -- it simply falls below the activity deadband and
            // becomes a no-op. Unwrap toward the previous estimate (slow jitter moves < the
            // M-th-power ambiguity per symbol, so the unwrap is unambiguous).
            const int Mpow = (config_.bits_per_symbol == 2) ? 4 : 2;
            const float Mf = (float)Mpow;
            const float data_const = (config_.bits_per_symbol == 2) ? (float)M_PI : 0.0f;
            const float ambig = two_pi / Mf;        // unwrap ambiguity: pi/2 (DQPSK), pi (DBPSK)
            float wsum = 0.0f;
            for (int c = 0; c < config_.num_carriers; c++) wsum += carrier_mag_sum[c];
            std::vector<Complex> Z(num_symbols, Complex(0.0f, 0.0f));
            for (int sym = 0; sym < num_symbols; sym++) {
                Complex z(0.0f, 0.0f);
                for (int c = 0; c < config_.num_carriers; c++) {
                    float ang = Mf * (cached_phases[sym * config_.num_carriers + c] - theta_c[c]);
                    z += carrier_mag_sum[c] * std::polar(1.0f, ang);
                }
                Z[sym] = z;
            }
            constexpr int kSmoothHalf = 3;          // +-3 => 7-tap MA, first null ~ baud/7
            float psi = 0.0f;
            double conc_sum = 0.0, dpsi_sq = 0.0, psi_sq = 0.0;
            for (int sym = 0; sym < num_symbols; sym++) {
                Complex zs(0.0f, 0.0f);
                int cnt = 0;
                for (int j = -kSmoothHalf; j <= kSmoothHalf; j++) {
                    int s = sym + j;
                    if (s >= 0 && s < num_symbols) { zs += Z[s]; ++cnt; }
                }
                float conc = (wsum > 1e-9f) ? std::abs(zs) / ((float)cnt * wsum) : 0.0f;
                float raw = (std::abs(zs) > 1e-12f) ? (std::arg(zs) - data_const) / Mf : psi;
                float cand = raw, d = cand - psi;
                while (d > ambig * 0.5f) { cand -= ambig; d -= ambig; }
                while (d < -ambig * 0.5f) { cand += ambig; d += ambig; }
                float dpsi = cand - psi;
                psi = cand;
                psi_per_sym[sym] = psi;
                conc_sum += conc;
                dpsi_sq += (double)dpsi * dpsi;
                psi_sq += (double)psi * psi;
            }
            const float inv_n = 1.0f / (float)num_symbols;
            float mean_conc = (float)(conc_sum * inv_n);
            float rms_dpsi = (float)std::sqrt(dpsi_sq * inv_n);
            float rms_psi = (float)std::sqrt(psi_sq * inv_n);
            // Apply the correction only when the smoothed M-th-power estimate is trustworthy:
            //   * coherence (mean |sum|/sum_w): high for a true common jitter the loop is
            //     following; LOW for jitter the smoother attenuates / cannot resolve and for
            //     per-carrier fading -> discard => those fall back to untracked (no harm).
            //   * activity (RMS of psi): real swing present, else clean-channel no-op.
            //   * sanity (RMS of psi bounded): a true +-7 Hz jitter is <=~38 deg RMS; a much
            //     larger value means the unwrap slipped/diverged -> discard.
            //   * lock (RMS unwrap step small): per-symbol estimate is smooth.
            // Net: helps slow carrier jitter, provably never corrupts a frame the untracked
            // demod would have decoded.
            constexpr float kCoherenceMin    = 0.40f;  // trackable common jitter vs fading/aliased
            constexpr float kActivityRad     = 0.12f;  // ~7 deg RMS: a real swing is present
            constexpr float kMaxSanePsiRad   = 1.05f;  // ~60 deg RMS ceiling (>physical => diverged)
            constexpr float kLockResidualRad = 0.70f;  // small unwrap step => trackable/slow
            if (mean_conc >= kCoherenceMin && rms_psi >= kActivityRad &&
                rms_psi <= kMaxSanePsiRad && rms_dpsi <= kLockResidualRad) {
                jitter_corr_active = true;
                LOG_DEMOD(DEBUG,
                          "MC-DPSK jitter-track ACTIVE: phaseRMS=%.1f deg coh=%.2f lockResid=%.1f deg",
                          (double)(rms_psi * 180.0f / (float)M_PI), (double)mean_conc,
                          (double)(rms_dpsi * 180.0f / (float)M_PI));
            } else {
                std::fill(psi_per_sym.begin(), psi_per_sym.end(), 0.0f);
            }
        }

        // Pass-1 (uncorrected) noise statistics, kept for the UNTRACKED soft bits below.
        const float untracked_noise_sum = noise_sum;
        const int untracked_noise_count = noise_count;

        // When residual correction is active, recompute the phase-noise variance from the
        // CORRECTED residuals so the LLR scale stays calibrated (lower residual noise ->
        // higher confidence). When inactive this is skipped and pass-1's value is used.
        if (clock_corr_active || jitter_corr_active) {
            float corr_noise_sum = 0.0f;
            int corr_noise_count = 0;
            for (int sym = 0; sym < num_symbols; sym++) {
                for (int c = 0; c < config_.num_carriers; c++) {
                    float phase = cached_phases[sym * config_.num_carriers + c]
                                  - theta_c[c] - psi_per_sym[sym];
                    while (phase > (float)M_PI) phase -= 2.0f * (float)M_PI;
                    while (phase < -(float)M_PI) phase += 2.0f * (float)M_PI;
                    float phase_error;
                    if (config_.bits_per_symbol == 2) {
                        float shifted = phase - (float)M_PI / 4.0f;
                        float nearest_idx = std::round(shifted / ((float)M_PI / 2.0f));
                        float ideal = nearest_idx * (float)M_PI / 2.0f + (float)M_PI / 4.0f;
                        phase_error = phase - ideal;
                    } else {
                        float nearest_idx = std::round(phase / (float)M_PI);
                        phase_error = phase - nearest_idx * (float)M_PI;
                    }
                    while (phase_error > (float)M_PI) phase_error -= 2.0f * (float)M_PI;
                    while (phase_error < -(float)M_PI) phase_error += 2.0f * (float)M_PI;
                    corr_noise_sum += phase_error * phase_error;
                    corr_noise_count++;
                }
            }
            noise_sum = corr_noise_sum;
            noise_count = corr_noise_count;
        }

        // Compute SNR-proportional scale from phase noise variance
        float phase_noise_var = (noise_count > 0) ? noise_sum / noise_count : 0.5f;
        phase_noise_var = std::max(0.01f, phase_noise_var);   // Floor: prevents inf at high SNR
        float scale = 2.0f * std::sqrt(1.0f / phase_noise_var);
        scale = std::min(scale, 20.0f);                        // Cap: prevents overconfident LLRs


        // NO-HARM GUARANTEE. The gates above are heuristics: a tracker that
        // cycle-slips (per-symbol common-phase change beyond the M-th-power unwrap's +-pi/M
        // range, e.g. 5 Hz-peak jitter at 3 Hz) rotates every later symbol by 2 pi/M, which no
        // decision-directed metric can see — the slipped frame looks clean. Only the LDPC can
        // arbitrate, so when a correction is applied the UNTRACKED soft bits are kept too and
        // StreamingDecoder::decodeFrame decodes them if the tracked frame fails.
        // Each symbol's LLRs carry its own noise (INV-MCDPSK-NOISE-BINS-001): w_k is the inverse of
        // the differential observation's noise relative to the frame's mean (noiseLevelWeights).
        // The phase-noise variance is then measured PER UNIT NOISE LEVEL (errors weighted by w_k)
        // and symbol k's scale follows the frame scale's own law, scale ~ var^-1/2 with
        // var_k = var_unit / w_k. Steady noise gives w_k = 1: the former LLRs.
        const std::vector<double> noise_w = noiseLevelWeights(noise_bins, n_bins, num_symbols);
        auto weighted_scale = [&](bool tracked, float unweighted) {
            if (noise_w.empty()) return unweighted;
            double wsum = 0.0;
            long wcount = 0;
            for (int sym = 0; sym < num_symbols; sym++) {
                for (int c = 0; c < config_.num_carriers; c++) {
                    float phase = cached_phases[sym * config_.num_carriers + c];
                    if (tracked) phase -= theta_c[c] + psi_per_sym[sym];
                    const float e = dpskPhaseError(phase);
                    wsum += static_cast<double>(e) * e * noise_w[static_cast<size_t>(sym)];
                    ++wcount;
                }
            }
            const float var_unit = std::max(0.01f, static_cast<float>(wsum / std::max(wcount, 1L)));
            return 2.0f * std::sqrt(1.0f / var_unit);
        };
        auto symbol_scale = [&](float frame_scale, int sym) {
            const float w = noise_w.empty() ? 1.0f : static_cast<float>(noise_w[static_cast<size_t>(sym)]);
            return std::min(frame_scale * std::sqrt(w), 20.0f);
        };

        untracked_soft_bits_.clear();
        if (clock_corr_active || jitter_corr_active) {
            float var_u = (untracked_noise_count > 0)
                              ? untracked_noise_sum / untracked_noise_count : 0.5f;
            var_u = std::max(0.01f, var_u);
            const float frame_scale_u =
                weighted_scale(false, std::min(2.0f * std::sqrt(1.0f / var_u), 20.0f));
            untracked_soft_bits_.reserve(static_cast<size_t>(num_symbols) * config_.num_carriers *
                                         config_.bits_per_symbol);
            for (int sym = 0; sym < num_symbols; sym++) {
                const float scale_u = symbol_scale(frame_scale_u, sym);
                for (int c = 0; c < config_.num_carriers; c++) {
                    float phase = cached_phases[sym * config_.num_carriers + c];
                    while (phase > (float)M_PI) phase -= 2.0f * (float)M_PI;
                    while (phase < -(float)M_PI) phase += 2.0f * (float)M_PI;
                    if (config_.bits_per_symbol == 2) {
                        untracked_soft_bits_.push_back(std::max(-20.0f, std::min(20.0f, scale_u * std::sin(phase))));
                        untracked_soft_bits_.push_back(std::max(-20.0f, std::min(20.0f, scale_u * std::sin(2.0f * phase))));
                    } else {
                        untracked_soft_bits_.push_back(std::max(-20.0f, std::min(20.0f, scale_u * std::cos(phase))));
                    }
                }
            }
        }

        // Pass 2: Compute soft bits using calibrated scale. theta_c removes the fitted
        // dial+clock per-carrier rotation; psi_per_sym removes the tracked common-phase
        // jitter. Both are zero when their deadband says there is nothing to correct.
        const float frame_scale = weighted_scale(true, scale);
        for (int sym = 0; sym < num_symbols; sym++) {
            scale = symbol_scale(frame_scale, sym);
            for (int c = 0; c < config_.num_carriers; c++) {
                float phase = cached_phases[sym * config_.num_carriers + c]
                              - theta_c[c] - psi_per_sym[sym];
                while (phase > (float)M_PI) phase -= 2.0f * (float)M_PI;
                while (phase < -(float)M_PI) phase += 2.0f * (float)M_PI;

                if (config_.bits_per_symbol == 2) {
                    float sb0 = scale * std::sin(phase);
                    float sb1 = scale * std::sin(2.0f * phase);
                    soft_bits.push_back(std::max(-20.0f, std::min(20.0f, sb0)));
                    soft_bits.push_back(std::max(-20.0f, std::min(20.0f, sb1)));
                } else {
                    float sb = scale * std::cos(phase);
                    soft_bits.push_back(std::max(-20.0f, std::min(20.0f, sb)));
                }
            }
        }

        // Detect and exclude trailing silence symbols from fading measurement
        // Use first few symbols as reference energy, exclude symbols below 20% of reference
        int valid_symbols = num_symbols;
        if (num_symbols >= 4) {
            // Reference: average magnitude of first 4 symbols
            float ref_mag = 0.0f;
            for (int s = 0; s < 4; s++) ref_mag += sym_total_mag[s];
            ref_mag /= 4.0f;

            if (ref_mag > 0.001f) {
                float threshold = ref_mag * 0.2f;
                // Scan from end to find last valid symbol
                while (valid_symbols > 4 && sym_total_mag[valid_symbols - 1] < threshold) {
                    valid_symbols--;
                }
                if (valid_symbols < num_symbols) {
                    // Recompute carrier_mag_sum/sq_sum without silence symbols
                    std::fill(carrier_mag_sum.begin(), carrier_mag_sum.end(), 0.0f);
                    std::fill(carrier_mag_sq_sum.begin(), carrier_mag_sq_sum.end(), 0.0f);
                    for (int sym = 0; sym < valid_symbols; sym++) {
                        const float* sym_data = data.data() + sym * config_.samples_per_symbol;
                        for (int c = 0; c < config_.num_carriers; c++) {
                            float mag = std::abs(demodulateOneSymbol(sym_data, c));
                            carrier_mag_sum[c] += mag;
                            carrier_mag_sq_sum[c] += mag * mag;
                        }
                    }
                }
            }
        }

        // Store average per-carrier magnitudes for fading detection (using valid symbols only)
        carrier_magnitudes_.resize(config_.num_carriers);
        for (int c = 0; c < config_.num_carriers; c++) {
            carrier_magnitudes_[c] = (valid_symbols > 0) ? carrier_mag_sum[c] / valid_symbols : 0.0f;
        }

        // Compute temporal fading index from symbol-to-symbol magnitude variance
        // Uses E[x^2] - E[x]^2 formula per carrier, then averages CV across carriers
        // Noise-corrected. Per carrier the symbol power P = |a + n|^2, n ~ CN(0, s2): without
        // fading P has mean a^2 + s2 and variance 2 a^2 s2 + s2^2; only the variance beyond that is the
        // channel's, read as an amplitude CV (power CV / 2) as for 16-FSK. s2 from adjacent symbols:
        // x_k - x_{k-1} e^{j dphi_k} (the decided differential step) is n_k - n_{k-1} e^{j dphi_k} plus
        // the fade between two symbols (negligible at HF Doppler), |.|^2 exponential with mean 2 s2;
        // its median / (2 ln 2) ignores the odd wrong decision. The raw amplitude CV reads AWGN as
        // fading: 0.33 at 0 dB, 0.23 at 4, 0.17 at 8 (tools/lowsnr_floor --connect), over the 0.15
        // AWGN bound below ~10 dB, so a clean link would take the fading class's OFDM entry floor.
        last_noise_bin_snr_valid_ = false;
        bool noise_bins_used = false;
        if (valid_symbols >= 8 && n_bins > 0) {
            noise_bins_used = noiseBinFadingAndSnr(cached_syms, noise_bins, n_bins, valid_symbols,
                                                   carrier_mag_sum);
        }
        if (noise_bins_used) {
            // temporal_fading_index_ and the noise-bin SNR are set
        } else if (valid_symbols >= 8) {
            const int bps = config_.bits_per_symbol;
            const double step = 2.0 * M_PI / static_cast<double>(1 << bps);
            const double offset = (bps == 2) ? M_PI / 4.0 : 0.0;
            double temporal_cv_sum = 0.0;
            int valid_carriers = 0;
            std::vector<double> d2;
            d2.reserve(static_cast<size_t>(valid_symbols));
            for (int c = 0; c < config_.num_carriers; c++) {
                if (carrier_mag_sum[c] / valid_symbols < 0.001f) continue;  // dead carrier
                d2.clear();
                double p_sum = 0.0, p_sq = 0.0;
                for (int sym = 0; sym < valid_symbols; sym++) {
                    const std::complex<double> x(cached_syms[static_cast<size_t>(sym) * config_.num_carriers + c]);
                    const double p = std::norm(x);
                    p_sum += p;
                    p_sq += p * p;
                    if (sym == 0) continue;
                    const std::complex<double> xp(
                        cached_syms[static_cast<size_t>(sym - 1) * config_.num_carriers + c]);
                    const double dphi = std::arg(x * std::conj(xp));
                    const double dhat = std::round((dphi - offset) / step) * step + offset;
                    d2.push_back(std::norm(x - xp * std::polar(1.0, dhat)));
                }
                const auto mid = d2.begin() + static_cast<std::ptrdiff_t>(d2.size() / 2);
                std::nth_element(d2.begin(), mid, d2.end());
                const double s2 = std::max(*mid / (2.0 * std::log(2.0)), 1e-30);
                const double mean_p = p_sum / valid_symbols;
                const double a2 = std::max(mean_p - s2, 1e-3 * s2);
                const double var_p = std::max(0.0, p_sq / valid_symbols - mean_p * mean_p);
                const double fade_var = std::max(0.0, var_p - (2.0 * a2 * s2 + s2 * s2));
                temporal_cv_sum += 0.5 * std::sqrt(fade_var) / a2;
                valid_carriers++;
            }
            temporal_fading_index_ =
                (valid_carriers > 0) ? static_cast<float>(temporal_cv_sum / valid_carriers) : 0.0f;
        } else {
            temporal_fading_index_ = 0.0f;
        }

        updateDataAidedSNREstimate(cached_phases, theta_c, psi_per_sym, valid_symbols);

        return soft_bits;
    }

    std::vector<float> demodulateDataOnly(SampleSpan data) {
        // A data-only burst continuation is contiguous with what was consumed before it: the
        // same dial offset, the phase continuing where the previous block ended.
        corr_origin_ = data.data();
        corr_origin_phase_ = corr_next_phase_;
        auto bits = demodulateSoft(data);
        corr_next_phase_ += 2.0 * M_PI * static_cast<double>(corr_cfo_hz_) *
                            static_cast<double>(data.size()) /
                            static_cast<double>(config_.sample_rate);
        corr_origin_ = nullptr;
        updateDataSpanPhysicalSNR(data);
        return bits;
    }

    // PHYSICAL SNR of a burst continuation frame: the same payload-referenced power ratio as the
    // training span's (handoff §2 option (a): the data section carries the training's power, every
    // carrier at unit amplitude), over this frame's own data span against the burst-time noise
    // reference. A continuation has no training span; keeping the first frame's latch would
    // re-publish one ~85 ms snapshot for every frame of a burst, so the follow pick would count one
    // fade state several times and the decoder's distribution ring would hold duplicates.
    // Per-frame semantics: a frame that cannot measure publishes nothing.
    void updateDataSpanPhysicalSNR(SampleSpan data) {
        last_physical_snr_valid_ = false;
        last_physical_snr_db_ = 0.0f;
        constexpr size_t kTaps = 101;
        if (noise_ref_rms_ <= 0.0f || data.size() <= 2 * kTaps) {
            return;
        }
        FIRFilter rx_filter = FIRFilter::bandpass(kTaps, 50.0f, 2950.0f,
                                                  config_.sample_rate);
        for (size_t i = 0; i < kTaps; ++i) {
            rx_filter.process(data[i]);  // settle: the span's first samples have no history
        }
        double rx_power = 0.0;
        for (size_t i = kTaps; i < data.size(); ++i) {
            const float y = rx_filter.process(data[i]);
            rx_power += static_cast<double>(y) * static_cast<double>(y);
        }
        rx_power /= static_cast<double>(data.size() - kTaps);
        const double p_n =
            static_cast<double>(noise_ref_rms_) * static_cast<double>(noise_ref_rms_);
        // The training span's signal-presence gate (3 dB over the reference).
        if (p_n > 0.0 && rx_power > 2.0 * p_n) {
            // A 16-FSK payload (constant envelope at the peak) carries kMfskOverDbpskReadingDb more
            // average power than the DPSK span every consumer of the physical SNR was calibrated on
            // (the fading selection's physical cap, the follow's OFDM judgment): it is published on
            // the DPSK scale, as its reading is (BUG-MFSK-PHYSICAL-SNR-SCALE: published raw, a
            // 16-FSK-F burst at a fade crest capped the selection ~6 dB high and commanded OFDM at
            // ITU Good -2..-5 dB). The presence gate above stays on the raw power.
            const float scale_db = config_.isMfsk() ? kMfskOverDbpskReadingDb : 0.0f;
            last_physical_snr_db_ =
                static_cast<float>(10.0 * std::log10((rx_power - p_n) / p_n)) - scale_db;
            last_physical_snr_valid_ = true;
        }
    }

private:
    MfskObservation last_mfsk_observation_;  // the last demodulateMfskSoft frame (joint combining)
    // Process in IDLE state - look for chirp
    bool processIdle() {
        // Need enough samples to search for chirp
        // In connected mode, frames arrive predictably so we use a smaller window
        // chirp (24000) + training (4096) + ref (512) + some data margin
        size_t min_samples = chirp_samples_ + training_samples_ + ref_samples_ + 4000;
        if (sample_buffer_.size() < min_samples) {
            // Trim buffer if too large (keep 4x min_samples as search window)
            if (sample_buffer_.size() > 4 * min_samples) {
                size_t trim = sample_buffer_.size() - 2 * min_samples;
                sample_buffer_.erase(sample_buffer_.begin(), sample_buffer_.begin() + trim);
            }
            return false;
        }

        // Search for chirp using dual chirp detection for CFO estimation
        SampleSpan search_span(sample_buffer_.data(), sample_buffer_.size());
        auto chirp_result = chirp_sync_.detectDualChirp(search_span, config_.chirp_threshold);
        int chirp_start = chirp_result.success ? chirp_result.up_chirp_start : -1;
        float corr = std::max(chirp_result.up_correlation, chirp_result.down_correlation);

        if (chirp_start >= 0) {
            // Check if there's signal energy after chirp (not just PING)
            size_t chirp_end = chirp_start + chirp_samples_;
            if (chirp_end + training_samples_ + ref_samples_ + 1000 < sample_buffer_.size()) {
                float energy = 0.0f;
                for (size_t i = chirp_end; i < chirp_end + training_samples_; i++) {
                    energy += sample_buffer_[i] * sample_buffer_[i];
                }
                float rms = std::sqrt(energy / training_samples_);

                if (rms > 0.05f) {
                    // Found DPSK frame - save CFO estimate from dual chirp
                    chirp_position_ = chirp_start;
                    last_chirp_corr_ = corr;
                    cfo_hz_ = chirp_result.cfo_hz;  // Use dual chirp CFO estimate
                    state_ = State::GOT_CHIRP;

                    // Remove samples before chirp
                    if (chirp_start > 0) {
                        sample_buffer_.erase(sample_buffer_.begin(),
                                            sample_buffer_.begin() + chirp_start);
                        chirp_position_ = 0;
                    }
                    return processGotChirp();
                }
            }
        }

        // No chirp found - trim old samples
        if (sample_buffer_.size() > min_samples) {
            size_t trim = sample_buffer_.size() - min_samples / 2;
            sample_buffer_.erase(sample_buffer_.begin(), sample_buffer_.begin() + trim);
        }
        return false;
    }

    // Process in GOT_CHIRP state - wait for complete frame
    bool processGotChirp() {
        // When external chirp detection is used, buffer contains training+ref+data
        // (chirp is NOT in buffer). Otherwise buffer contains chirp+training+ref+data.
        size_t chirp_offset = external_chirp_detected_ ? 0 : chirp_samples_;
        size_t local_preamble = training_samples_ + ref_samples_;  // Training + ref (no chirp)
        size_t full_preamble = chirp_offset + local_preamble;

        // Calculate how many samples we need
        size_t data_samples = 0;
        if (expected_data_bytes_ > 0) {
            int bits_per_symbol = config_.bitsPerSymbolTime();
            int num_symbols = (expected_data_bytes_ * 8 + bits_per_symbol - 1) / bits_per_symbol;
            data_samples = num_symbols * config_.samples_per_symbol;
        } else {
            // Default: demodulate all remaining samples after preamble
            // The header decoder will determine how many codewords are present
            if (sample_buffer_.size() > full_preamble) {
                data_samples = sample_buffer_.size() - full_preamble;
            } else {
                // Need at least 1 LDPC codeword (648 bits) minimum
                int bits_per_symbol = config_.bitsPerSymbolTime();
                int num_symbols = (648 + bits_per_symbol - 1) / bits_per_symbol;
                data_samples = num_symbols * config_.samples_per_symbol;
            }
        }

        size_t total_needed = full_preamble + data_samples;

        if (sample_buffer_.size() < total_needed) {
            return false;  // Wait for more samples
        }

        // CFO is removed INSIDE the per-carrier correlator (demodulateOneSymbol), exactly, with a
        // phase continuous from this frame origin through every burst continuation, so data-only
        // burst continuations keep the CFO correction. (A pre-shift filter instead costs its
        // group delay on every symbol window and an image on the low carriers.)
        corr_cfo_hz_ = cfo_hz_;
        corr_origin_ = sample_buffer_.data();
        corr_origin_phase_ = cfo_initial_phase_;
        LOG_DEMOD(DEBUG, "MC-DPSK: CFO %.2f Hz removed in the correlator (%zu samples)",
                  cfo_hz_, sample_buffer_.size());

        // Save dual chirp CFO estimate before training processing
        float dual_chirp_cfo = cfo_hz_;
        LOG_DEMOD(DEBUG, "MC-DPSK: processGotChirp: external=%d, cfo_before=%.1f",
                  external_chirp_detected_, cfo_hz_);

        // Process training sequence to refine CFO estimate
        // Always run processTraining for now - it may help with timing/phase alignment
        // even when we have good CFO from chirp detection
        {
            size_t training_start = chirp_offset;  // 0 if external chirp, chirp_samples_ otherwise
            SampleSpan train_span(sample_buffer_.data() + training_start, training_samples_);
            updateTrainingSNREstimate(train_span);

            // If external chirp detection was used, ALWAYS trust the chirp CFO
            // (processTraining's CFO estimate is unreliable - it can give spurious values
            // even when processing correct training samples, especially at low SNR)
            // The dual chirp CFO measurement is more robust.
            float saved_cfo = cfo_hz_;

            processTraining(train_span);
            LOG_DEMOD(DEBUG, "MC-DPSK: after processTraining: cfo=%.1f (was %.1f)", cfo_hz_, saved_cfo);

            if (external_chirp_detected_) {
                // Restore chirp CFO - it's more accurate than training estimate
                // even when chirp CFO is ~0 Hz
                cfo_hz_ = saved_cfo;
                LOG_DEMOD(DEBUG, "MC-DPSK: restored chirp CFO=%.1f (external chirp detected)", cfo_hz_);
            }

            // CFO sanity check: only reject if NO dual chirp CFO but high training CFO
            // Skip this check when external chirp detection was used - the chirp detector
            // already validated with good correlation, so trust it even with zero CFO
            if (!external_chirp_detected_ &&
                std::abs(dual_chirp_cfo) < 0.1f && std::abs(cfo_hz_) > 5.0f) {
                // False positive - reset and keep searching
                size_t consume = chirp_samples_;  // Internal detection only
                sample_buffer_.erase(sample_buffer_.begin(),
                                    sample_buffer_.begin() + consume);
                state_ = State::IDLE;
                return false;
            }
        }

        // Process reference symbol
        size_t ref_start = chirp_offset + training_samples_;
        SampleSpan ref_span(sample_buffer_.data() + ref_start, ref_samples_);
        setReference(ref_span);

        // Demodulate data
        size_t data_start = full_preamble;
        SampleSpan data_span(sample_buffer_.data() + data_start, data_samples);
        soft_bits_ = demodulateSoft(data_span);
        if (config_.isMfsk()) {
            // A 16-FSK frame's payload is constant-envelope at the full peak while its training is
            // the 8-carrier DPSK pattern (several dB lower in average power on a peak-normalized
            // burst): the payload-referenced physical SNR (handoff §2 option (a)) is its data span's.
            // On the training it read ~6 dB low and failed the 3 dB presence gate at a 7 dB channel,
            // so a 16-FSK-F fallback frame carried no physical evidence for the up-crossing
            // (DualListenEngine).
            updateDataSpanPhysicalSNR(data_span);
        }

        // Consume processed samples. The CFO phase continues at the next sample (a data-only
        // burst continuation starts exactly there).
        corr_next_phase_ = corr_origin_phase_ + 2.0 * M_PI * static_cast<double>(corr_cfo_hz_) *
                                                    static_cast<double>(total_needed) /
                                                    static_cast<double>(config_.sample_rate);
        corr_origin_ = nullptr;  // the buffer is about to move
        sample_buffer_.erase(sample_buffer_.begin(),
                            sample_buffer_.begin() + total_needed);

        state_ = State::FRAME_READY;
        external_chirp_detected_ = false;  // Reset for next frame
        return true;
    }

    void updateTrainingSNREstimate(SampleSpan training) {
        last_snr_valid_ = false;
        last_snr_db_ = 0.0f;
        // Per-frame semantics: the
        // physical latch is valid ONLY for the frame that measured it — an
        // abstaining later frame (signal-presence gate refused) must not
        // republish the previous frame's value into the distribution ring
        // and the SNR-SANITY comparison.
        last_physical_snr_valid_ = false;
        last_physical_snr_db_ = 0.0f;
        if (training.size() < training_samples_ ||
            config_.training_symbols <= 0 ||
            config_.num_carriers <= 0) {
            return;
        }

        std::vector<Complex> channel(static_cast<size_t>(config_.num_carriers),
                                     Complex(0.0f, 0.0f));
        for (int c = 0; c < config_.num_carriers; ++c) {
            Complex sum(0.0f, 0.0f);
            for (int sym = 0; sym < config_.training_symbols; ++sym) {
                const float phase = static_cast<float>(c * sym) *
                                    static_cast<float>(M_PI) / 2.0f;
                const Complex expected = std::polar(1.0f, phase);
                const Complex observed = demodulateOneSymbol(
                    training.data() + sym * config_.samples_per_symbol, c);
                sum += observed * std::conj(expected);
            }
            channel[static_cast<size_t>(c)] =
                sum / static_cast<float>(config_.training_symbols);
        }

        double signal_power = 0.0;
        double residual_power = 0.0;
        double rx_power = 0.0;  // raw received in-band power (physical SNR)
        size_t sample_count = 0;
        FIRFilter signal_filter = FIRFilter::bandpass(101, 50.0f, 2950.0f,
                                                       config_.sample_rate);
        FIRFilter residual_filter = FIRFilter::bandpass(101, 50.0f, 2950.0f,
                                                         config_.sample_rate);
        FIRFilter rx_filter = FIRFilter::bandpass(101, 50.0f, 2950.0f,
                                                   config_.sample_rate);
        // The channel estimates come from demodulateOneSymbol, which removes the dial offset with a
        // phase continuous from the frame origin; the samples still carry it. The model must put
        // it back, or a 7 Hz offset (1 rad per 1024-sample symbol) leaves the fit with the right
        // power and almost none of the right phase: the residual is then ~2x the signal, a -2.4 dB
        // ceiling at any SNR (BUG-MCDPSK-TRAINING-SNR-CFO).
        const bool remove_cfo = corr_cfo_hz_ != 0.0f && corr_origin_ != nullptr;
        const double cfo_step = 2.0 * M_PI * static_cast<double>(corr_cfo_hz_) /
                                static_cast<double>(config_.sample_rate);
        for (int sym = 0; sym < config_.training_symbols; ++sym) {
            for (int i = 0; i < config_.samples_per_symbol; ++i) {
                Complex fitted_complex(0.0f, 0.0f);
                for (int c = 0; c < config_.num_carriers; ++c) {
                    const float train_phase = static_cast<float>(c * sym) *
                                              static_cast<float>(M_PI) / 2.0f;
                    const Complex training_symbol = std::polar(1.0f, train_phase);
                    const float carrier_phase =
                        2.0f * static_cast<float>(M_PI) * carrier_freqs_[static_cast<size_t>(c)] *
                        static_cast<float>(i) / config_.sample_rate;
                    const Complex carrier = std::polar(1.0f, carrier_phase);
                    fitted_complex += channel[static_cast<size_t>(c)] *
                                      training_symbol * carrier;
                }
                if (remove_cfo) {
                    const float* at =
                        training.data() + static_cast<size_t>(sym * config_.samples_per_symbol + i);
                    const double cfo_phase =
                        corr_origin_phase_ +
                        cfo_step * static_cast<double>(at - corr_origin_);
                    fitted_complex *= std::polar(1.0f, static_cast<float>(
                                                           std::fmod(cfo_phase, 2.0 * M_PI)));
                }

                const float fitted = 2.0f * fitted_complex.real();
                const float sample =
                    training[static_cast<size_t>(sym * config_.samples_per_symbol + i)];
                const float residual = sample - fitted;
                const float signal_in_band = signal_filter.process(fitted);
                const float residual_in_band = residual_filter.process(residual);
                const float rx_in_band = rx_filter.process(sample);
                signal_power += static_cast<double>(signal_in_band) * signal_in_band;
                residual_power += static_cast<double>(residual_in_band) * residual_in_band;
                rx_power += static_cast<double>(rx_in_band) * rx_in_band;
                ++sample_count;
            }
        }

        if (sample_count == 0) {
            return;
        }
        signal_power /= static_cast<double>(sample_count);
        residual_power /= static_cast<double>(sample_count);
        rx_power /= static_cast<double>(sample_count);

        // PHYSICAL channel SNR (handoff §2): (P_rx − N)/N over the exact
        // training span, N = the burst-time noise reference the decoder set
        // from THIS frame's inter-chirp gap. Signal-presence gate ≥3 dB above
        // the reference: a noise-only PING "training" span must never latch
        // (a latched noise span poisons the readout for the whole session).
        // Definition: PAYLOAD-REFERENCED channel SNR (handoff §2 option (a)):
        // the training/data-section signal power over in-band noise — the SNR
        // the payload actually experiences. Measured at sim awgn@10: reads
        // 9.2-9.6 (−0.4..−0.8 vs dial; the residual is the noise-ref's known
        // −0.66 dB, filed). NOTE: a +1.72 dB dial-equivalent constant
        // OVERSHOOTS on the live CONNECT profile (measured
        // +1.0..+1.3 at truth) — it was derived for a different geometry. A
        // dial-equivalent display needs the per-profile derivation test
        // (generate PING + training at equal drive, measure both in-band
        // powers) before any constant is added here. Never tune it by eye.
        if (noise_ref_rms_ > 0.0f) {
            const double p_n = static_cast<double>(noise_ref_rms_) *
                               static_cast<double>(noise_ref_rms_);
            if (p_n > 0.0 && rx_power > 2.0 * p_n) {
                last_physical_snr_db_ = static_cast<float>(
                    10.0 * std::log10((rx_power - p_n) / p_n));
                last_physical_snr_valid_ = true;
            }
        }
        if (signal_power <= 0.0 || residual_power <= std::numeric_limits<double>::min()) {
            return;
        }

        const float snr_db = static_cast<float>(
            10.0 * std::log10(signal_power / residual_power));
        if (!std::isfinite(snr_db)) {
            return;
        }
        last_snr_db_ = std::clamp(snr_db, -20.0f, 60.0f);
        last_snr_valid_ = true;
    }

    // Data-aided fade-averaged SNR over the demodulated DATA span (#58 /
    // BUG-CONNECT-SNR-VARIANCE). updateTrainingSNREstimate above measures ONLY
    // the ~170 ms training preamble = ONE fade state (Tc ~ 4.2 s on Good), so
    // connect-time snapshots spread ~10 dB pick-to-pick on a fading rig. A
    // CONNECT frame's 4 CWs span seconds (> Tc), so a per-symbol estimate
    // averaged LINEARLY over the whole frame is fade-averaged by construction,
    // with zero handshake latency (decode-then-measure).
    //
    // Differential-level design (immune to channel drift across the frame — no
    // static channel reconstruction): per (symbol, carrier) the differential
    // product d = curr * conj(prev) is already reduced to a UNIT phasor
    // (pass 1 normalizes carrier outputs), so the error to the nearest
    // constellation point (hard decision on d's phase; DBPSK 2 points, DQPSK 4
    // points, from config_.bits_per_symbol) is the chord
    //   |e|^2 = |exp(j*phi) - exp(j*phi_hat)|^2 = 4 sin^2(phi_err/2) ~ phi_err^2,
    // a PHASE-only residual. Calibration from first principles: with
    // per-carrier post-correlator SNR rho, each coherent phase has variance
    // 1/(2*rho) (only the tangential noise half moves the phase); the
    // differential doubles it -> E[phi_err^2] ~ 1/rho. So
    //   SNR_diff(sym) = signal/error = num_carriers / sum_c |e_c|^2
    // estimates rho DIRECTLY: the magnitude normalization discards the radial
    // noise half, which exactly cancels the differential +3.01 dB doubling (the
    // naive "SNR = 2 x SNR_diff" applies only to a non-normalized error vector).
    // Three analytic corrections, all derived from parameters in scope (no
    // per-modulation constants — CLAUDE.md adaptivity rule):
    //   * deterministic ICI: the carriers are NOT orthogonal on the symbol grid
    //     (spacing is not a multiple of the symbol rate), so each carrier's
    //     correlator leaks neighbor power |G(df)|^2 = (sin(pi*df*T) /
    //     (Nsps*sin(pi*df/fs)))^2 — a geometry-computable error floor
    //     (~-29 dB/carrier for the 8x1024 CONNECT geometry, CONFIRMED: the
    //     measured high-SNR excess error 1.1-1.4e-3 matches the computed
    //     1.25e-3). It enters the phase-error metric exactly like noise
    //     (tangential half, doubled by the differential), so subtract the
    //     computed sum from the measured error power.
    //   * block averaging: per-symbol inversion has only num_carriers
    //     chi-square dof -> heavy-tailed 1/x bias and an unstable ICI
    //     subtraction. Average the error over ~0.2 s blocks first: >= 8x
    //     symbols the dof, still << Tc of every supported channel (Good ~4.2 s,
    //     Moderate ~1 s), so the linear block-SNR average stays fade-averaged
    //     by construction. Remaining inverse-chi-square bias k/(k-2) (k = block
    //     dof) is corrected analytically.
    //   * in-band basis: each carrier's symbol correlator has noise bandwidth
    //     = symbol_rate and the TX power splits across num_carriers, so
    //     SNR_inband = rho * num_carriers * symbol_rate / B (B = inBandNoiseBandwidthHz, same 50-2950 Hz
    //     passband convention as updateTrainingSNREstimate / the AWGN truth).
    // Hard-decision bias: see tests/test_mcdpsk_snr_calibration.cpp.
    void updateDataAidedSNREstimate(const std::vector<float>& cached_phases,
                                    const std::vector<float>& theta_c,
                                    const std::vector<float>& psi_per_sym,
                                    int valid_symbols) {
        last_data_aided_snr_valid_ = false;
        last_data_aided_snr_db_ = 0.0f;

        const int nc = config_.num_carriers;
        // Need >2 carriers and enough symbols for a meaningful average
        // (mirrors the fading-index gate).
        if (valid_symbols < 4 || nc < 3) {
            return;
        }

        // Deterministic ICI floor of this carrier/symbol geometry (see header
        // comment): sum over carrier pairs of the correlator leakage power,
        // per symbol (relative to the unit-normalized per-carrier signal).
        const double nsps = static_cast<double>(config_.samples_per_symbol);
        const double fs = static_cast<double>(config_.sample_rate);
        double ici_sum = 0.0;
        for (int c = 0; c < nc; ++c) {
            for (int o = 0; o < nc; ++o) {
                if (o == c) continue;
                const double df = static_cast<double>(carrier_freqs_[static_cast<size_t>(o)]) -
                                  static_cast<double>(carrier_freqs_[static_cast<size_t>(c)]);
                const double den = nsps * std::sin(M_PI * df / fs);
                if (std::abs(den) < 1e-12) continue;
                const double g = std::sin(M_PI * df * nsps / fs) / den;
                ici_sum += g * g;
            }
        }

        // Block length: ~0.2 s of symbols (min 8) — small vs every supported
        // channel's coherence time, large enough for stable statistics.
        const float symbol_rate = config_.getSymbolRate();
        const int block_syms = std::max(
            8, static_cast<int>(std::lround(0.2f * symbol_rate)));

        const float two_pi = 2.0f * static_cast<float>(M_PI);
        const float quad = static_cast<float>(M_PI) / 2.0f;
        double snr_sum = 0.0;
        int block_count = 0;
        int sym = 0;
        while (sym < valid_symbols) {
            // Fold a short trailing remainder into the final block.
            int len = std::min(block_syms, valid_symbols - sym);
            if (valid_symbols - (sym + len) < block_syms / 2) {
                len = valid_symbols - sym;
            }
            double err_power = 0.0;
            for (int s = sym; s < sym + len; ++s) {
                for (int c = 0; c < nc; ++c) {
                    float phase = cached_phases[static_cast<size_t>(s) * nc + c]
                                  - theta_c[static_cast<size_t>(c)]
                                  - psi_per_sym[static_cast<size_t>(s)];
                    while (phase > static_cast<float>(M_PI)) phase -= two_pi;
                    while (phase < -static_cast<float>(M_PI)) phase += two_pi;
                    float phase_error;
                    if (config_.bits_per_symbol == 2) {
                        // DQPSK differential constellation: +-pi/4, +-3pi/4
                        const float shifted = phase - static_cast<float>(M_PI) / 4.0f;
                        const float k = std::round(shifted / quad);
                        phase_error = phase - (k * quad + static_cast<float>(M_PI) / 4.0f);
                    } else {
                        // DBPSK differential constellation: 0, pi
                        const float k = std::round(phase / static_cast<float>(M_PI));
                        phase_error = phase - k * static_cast<float>(M_PI);
                    }
                    while (phase_error > static_cast<float>(M_PI)) phase_error -= two_pi;
                    while (phase_error < -static_cast<float>(M_PI)) phase_error += two_pi;
                    const float half_sin = std::sin(0.5f * phase_error);
                    err_power += 4.0 * static_cast<double>(half_sin) * half_sin;
                }
            }
            // Subtract the deterministic ICI floor. Keep >= 20% of the raw
            // measurement so a lucky block cannot go negative/explode: this
            // bounds the correction at +7 dB, i.e. the estimator saturates
            // ~7 dB above the raw ICI ceiling instead of recovering unbounded
            // SNR from an ICI-dominated residual (honest saturation).
            const double err_noise =
                std::max(err_power - ici_sum * len, 0.2 * err_power);
            // Signal power per (symbol, carrier) is 1 by construction (unit
            // phasor). Inverse-chi-square correction (k-2)/k, k = block dof
            // (1 phase dof per carrier per symbol).
            const double dof = static_cast<double>(len) * nc;
            const double signal_power = static_cast<double>(len) * nc;
            snr_sum += (signal_power / std::max(err_noise, signal_power * 1e-6)) *
                       ((dof - 2.0) / dof);
            ++block_count;
            sym += len;
        }
        if (block_count == 0) {
            return;
        }

        const double mean_rho = snr_sum / block_count;
        // Over the reference FIR's noise bandwidth (inBandNoiseBandwidthHz, 2606 Hz), the passband
        // the training estimator and the AWGN truth ratio over. (Until 2026-12-01: a nominal 2900 Hz
        // plus a flat "+0.5 dB residual calibration" - the 0.46 dB between the two, measured.)
        const double snr_inband =
            mean_rho * static_cast<double>(nc) *
            static_cast<double>(symbol_rate) / inBandNoiseBandwidthHz(config_.sample_rate);
        if (snr_inband <= 0.0) {
            return;
        }
        const float snr_db = static_cast<float>(10.0 * std::log10(snr_inband));
        if (!std::isfinite(snr_db)) {
            return;
        }
        last_data_aided_snr_db_ = std::clamp(snr_db, -20.0f, 60.0f);
        last_data_aided_snr_valid_ = true;
    }

    // ── The noise the decoder sees (INV-MCDPSK-NOISE-BINS-001) ──
    // The 8 DPSK carriers occupy 8 of the ~60 symbol-rate bins of the band; the bins between them
    // hold only noise. One bin sits m symbol-rate bins above each carrier (and one m below the
    // lowest): an integer number of bins from that carrier, where a Hann window's spectrum is zero
    // (orthogonal over a symbol), and at least kNoiseBinMinOffsetBins from the next one (Hann
    // sidelobes -49 dB at 3.1 bins). Their power, symbol by symbol, is the noise every cell of that
    // symbol carries - an atmospheric crash included, at its real power - with no decision in it.
    // Measuring the noise anywhere else misses what the decoder sees: the inter-chirp gap is one
    // ~60 ms snapshot (on an 80 m QRN recording at a true 0 dB it read the CONNECT 5-8 dB high),
    // and the median of the decided-step residuals is the noise BETWEEN crashes, so the crashes'
    // power fluctuation read as fading (0.26-0.39, a Good class at 0 dB: the connect pick then
    // lifted the reading 6.6 dB into OFDM).
    static constexpr double kNoiseBinMinOffsetBins = 2.0;  // the Hann main lobe's half width
    struct NoiseBinPlan {
        bool valid = false;
        std::vector<double> freqs_hz;
        std::vector<double> window;
        double window_sum = 1.0;
        double rect_equiv = 1.0;  // |X|^2 x this = noise power on the carrier correlator's scale
    };

    const NoiseBinPlan& noiseBinPlan() {
        if (noise_plan_built_) return noise_plan_;
        noise_plan_built_ = true;
        noise_plan_ = NoiseBinPlan{};
        const int nc = config_.num_carriers;
        const int n = config_.samples_per_symbol;
        if (config_.isMfsk() || nc < 2 || n < 16 || carrier_freqs_.size() < 2) return noise_plan_;
        const double bin_hz = static_cast<double>(config_.sample_rate) / n;
        const double spacing_bins =
            (static_cast<double>(carrier_freqs_[1]) - static_cast<double>(carrier_freqs_[0])) / bin_hz;
        const double m = std::floor(spacing_bins / 2.0);
        if (m < kNoiseBinMinOffsetBins || spacing_bins - m < kNoiseBinMinOffsetBins) {
            return noise_plan_;
        }
        if (static_cast<double>(carrier_freqs_[0]) - m * bin_hz <= bin_hz) return noise_plan_;
        noise_plan_.freqs_hz.push_back(static_cast<double>(carrier_freqs_[0]) - m * bin_hz);
        for (int c = 0; c < nc; ++c) {
            noise_plan_.freqs_hz.push_back(static_cast<double>(carrier_freqs_[c]) + m * bin_hz);
        }
        noise_plan_.window.resize(static_cast<size_t>(n));
        double sw = 0.0, sw2 = 0.0;
        for (int i = 0; i < n; ++i) {
            const double w = 0.5 - 0.5 * std::cos(2.0 * M_PI * i / n);  // periodic Hann
            noise_plan_.window[static_cast<size_t>(i)] = w;
            sw += w;
            sw2 += w * w;
        }
        noise_plan_.window_sum = sw;
        // White noise of variance v per sample: the rectangular carrier correlator (sum / n) has
        // power v / n, the Hann one (sum w x / sum w) v sum w^2 / (sum w)^2.
        noise_plan_.rect_equiv = (sw * sw) / (static_cast<double>(n) * sw2);
        noise_plan_.valid = true;
        return noise_plan_;
    }

    void noiseBinPowers(const float* samples, const NoiseBinPlan& plan, double* out) const {
        const double fs = static_cast<double>(config_.sample_rate);
        const int n = config_.samples_per_symbol;
        for (size_t j = 0; j < plan.freqs_hz.size(); ++j) {
            const double w0 = -2.0 * M_PI * (plan.freqs_hz[j] + static_cast<double>(corr_cfo_hz_)) / fs;
            const std::complex<double> rot(std::cos(w0), std::sin(w0));
            std::complex<double> z(1.0, 0.0), acc(0.0, 0.0);
            for (int i = 0; i < n; ++i) {
                acc += (plan.window[static_cast<size_t>(i)] * static_cast<double>(samples[i])) * z;
                z *= rot;
            }
            out[j] = std::norm(acc / plan.window_sum) * plan.rect_equiv;
        }
    }

    // The decided-constellation phase error of a differential phase (DBPSK / DQPSK), in (-pi, pi].
    float dpskPhaseError(float phase) const {
        while (phase > static_cast<float>(M_PI)) phase -= 2.0f * static_cast<float>(M_PI);
        while (phase < -static_cast<float>(M_PI)) phase += 2.0f * static_cast<float>(M_PI);
        float e;
        if (config_.bits_per_symbol == 2) {
            const float q = static_cast<float>(M_PI) / 2.0f;
            const float shifted = phase - static_cast<float>(M_PI) / 4.0f;
            e = phase - (std::round(shifted / q) * q + static_cast<float>(M_PI) / 4.0f);
        } else {
            e = phase - std::round(phase / static_cast<float>(M_PI)) * static_cast<float>(M_PI);
        }
        while (e > static_cast<float>(M_PI)) e -= 2.0f * static_cast<float>(M_PI);
        while (e < -static_cast<float>(M_PI)) e += 2.0f * static_cast<float>(M_PI);
        return e;
    }

    // ── A frame's per-symbol noise level (INV-MCDPSK-NOISE-BINS-001) ──
    // Input: n_k, an unbiased estimate of symbol k's noise power s_k with relative estimation variance
    // r (Var(n_k | s_k) = r s_k^2; r = 1/J for the mean of J independent exponential bins). Then
    //   E[n^2] = E[s^2] (1 + r),   Var_k(n) = Var(s) + r E[s^2],
    // which separate the noise's own swing (crashes: Var(s)) from the estimation spread. Each n_k is
    // shrunk toward the frame mean by the share of its spread that is real (empirical Bayes):
    //   s^_k = mean + beta (n_k - mean),  beta = Var(s) / (Var(s) + r E[s^2]).
    // Steady noise (Gaussian, fading) has Var(s) ~ 0: s^_k ~ the mean, every consumer behaves as with a
    // frame-wide noise. Crashes vary far beyond the estimation spread and are followed in full.
    struct NoiseLevelProfile {
        bool valid = false;
        double mean = 0.0;           // the frame's mean noise power (the ratio-of-means reference)
        double true_var = 0.0;       // Var(s): the noise's own swing
        double true_sq = 0.0;        // E[s^2]
        std::vector<double> shrunk;  // s^_k
        // A cell whose noise is g x s_k and whose signal power averages a2: the part of the cells'
        // power variance the NOISE explains, Var(s) + E[s^2] + 2 a2 s_mean, on that cell's scale.
        double noiseVarianceOfPower(double g, double a2) const {
            return g * g * (true_var + true_sq) + 2.0 * a2 * g * mean;
        }
        double levelCv() const { return mean > 0.0 ? std::sqrt(true_var) / mean : 0.0; }
        // The capacity-equivalent SNR of cells whose MEAN SNR is gamma_mean (signal over the frame's
        // mean noise) when the noise follows this profile: 2^(mean_k log2(1 + gamma_mean m / s^_k)) - 1.
        // A decoder that knows each symbol's noise (the LLRs above) extracts this much: the quiet
        // between crashes carries what the mean noise hides. Equal to gamma_mean on steady noise (s^ ~
        // m), above it under crashes, never above the mean of the per-symbol ratios; a fade does not
        // enter (the signal is the frame's mean - the channel class carries fading).
        double effectiveSnr(double gamma_mean) const {
            if (!valid || shrunk.empty() || !(gamma_mean > 0.0)) return gamma_mean;
            double mi = 0.0;
            for (double s : shrunk) mi += std::log2(1.0 + gamma_mean * mean / std::max(s, 1e-6 * mean));
            return std::exp2(mi / static_cast<double>(shrunk.size())) - 1.0;
        }
    };

    static NoiseLevelProfile noiseLevelProfile(const std::vector<double>& n, size_t count, double r) {
        NoiseLevelProfile p;
        if (count < 8 || n.size() < count || !(r >= 0.0)) return p;
        double sum = 0.0, sq = 0.0;
        for (size_t k = 0; k < count; ++k) {
            sum += n[k];
            sq += n[k] * n[k];
        }
        p.mean = sum / static_cast<double>(count);
        if (!(p.mean > 0.0)) return p;
        const double sq_hat = sq / static_cast<double>(count);
        const double var_hat = std::max(0.0, sq_hat - p.mean * p.mean);
        p.true_sq = sq_hat / (1.0 + r);
        const double est_var = r * p.true_sq;
        p.true_var = std::max(0.0, var_hat - est_var);
        const double beta = p.true_var / (p.true_var + est_var);
        p.shrunk.resize(n.size());
        for (size_t k = 0; k < n.size(); ++k) p.shrunk[k] = p.mean + beta * (n[k] - p.mean);
        p.valid = true;
        return p;
    }

    // A 16-FSK frame's per-symbol noise: of the M tones one carries the signal, so the r-th smallest
    // of the other n = M - 1 (r = ceil(n/2), their median) is order statistic r of n exponentials:
    // mean s sum_{i<r} 1/(n-i), variance s^2 sum_{i<r} 1/(n-i)^2 (Renyi). Divided by that mean it
    // is unbiased, relative variance sum 1/(n-i)^2 / (sum 1/(n-i))^2 (0.132 for M = 16, ~7.6
    // effective bins); the median ignores the signal tone when a weak symbol's strongest tone is noise.
    static NoiseLevelProfile mfskNoiseProfile(const std::vector<double>& E, size_t nsym, size_t m_sz) {
        if (m_sz < 3 || nsym < 8 || E.size() < nsym * m_sz) return NoiseLevelProfile{};
        const size_t n = m_sz - 1;
        const size_t r = (n + 1) / 2;
        double c = 0.0, v = 0.0;
        for (size_t i = 0; i < r; ++i) {
            const double t = 1.0 / static_cast<double>(n - i);
            c += t;
            v += t * t;
        }
        std::vector<double> est(nsym), rest(n);
        for (size_t s = 0; s < nsym; ++s) {
            const auto b = E.begin() + static_cast<std::ptrdiff_t>(s * m_sz);
            const size_t mx = static_cast<size_t>(std::max_element(b, b + static_cast<std::ptrdiff_t>(m_sz)) - b);
            size_t j = 0;
            for (size_t m = 0; m < m_sz; ++m) if (m != mx) rest[j++] = E[s * m_sz + m];
            std::nth_element(rest.begin(), rest.begin() + static_cast<std::ptrdiff_t>(r - 1), rest.end());
            est[s] = rest[r - 1] / c;
        }
        return noiseLevelProfile(est, nsym, v / (c * c));
    }

    // The DPSK frame's per-symbol noise from its bins: n_k = the mean of the nc + 1 bins at symbol k,
    // relative variance sum B_j^2 / (sum B_j)^2 for bins of mean powers B_j (independent exponentials;
    // = 1/(nc+1) on white noise). The bins' frame means B_j give the band's fixed shape.
    NoiseLevelProfile dpskNoiseProfile(const std::vector<double>& bins, size_t n_bins, int num_symbols,
                                       int count, std::vector<double>* bin_mean_out) const {
        NoiseLevelProfile none;
        if (n_bins == 0 || num_symbols < 8 || count < 8) return none;
        const size_t K = static_cast<size_t>(num_symbols);
        std::vector<double> n(K, 0.0), bin_mean(n_bins, 0.0);
        for (size_t k = 0; k < K; ++k) {
            for (size_t j = 0; j < n_bins; ++j) {
                n[k] += bins[k * n_bins + j];
                if (k < static_cast<size_t>(count)) bin_mean[j] += bins[k * n_bins + j];
            }
            n[k] /= static_cast<double>(n_bins);
        }
        double bt = 0.0, bq = 0.0;
        for (auto& b : bin_mean) {
            b /= static_cast<double>(count);
            bt += b;
            bq += b * b;
        }
        if (!(bt > 0.0)) return none;
        if (bin_mean_out) *bin_mean_out = bin_mean;
        return noiseLevelProfile(n, static_cast<size_t>(count), bq / (bt * bt));
    }

    // Per-symbol LLR weights: w_k = 2 s_mean / (s^_k + s^_{k-1}), the inverse of the differential
    // observation's noise (symbols k and k-1) relative to the frame mean. Empty without noise bins.
    std::vector<double> noiseLevelWeights(const std::vector<double>& bins, size_t n_bins,
                                          int num_symbols) const {
        std::vector<double> w;
        const NoiseLevelProfile p = dpskNoiseProfile(bins, n_bins, num_symbols, num_symbols, nullptr);
        if (!p.valid) return w;
        w.resize(p.shrunk.size());
        for (size_t k = 0; k < w.size(); ++k) {
            const double lk = p.shrunk[k];
            const double lp = k > 0 ? p.shrunk[k - 1] : lk;
            w[k] = 2.0 * p.mean / std::max(lk + lp, 1e-3 * p.mean);
        }
        return w;
    }

    // From the noise bins: the temporal fading index and the frame's noise-referenced in-band SNR.
    // Per carrier c and symbol k, P = |a + n|^2 with n ~ CN(0, g_c s_k): the cells' power varies with
    // the signal (fading) AND with the noise (crashes). g_c = the mean of carrier c's two neighbouring
    // bins over the bins' mean (the band's fixed shape: a radio's filter, QRM); s_k the profile.
    //   Var_k(P) = Var(a^2) + [g^2 (Var(s) + E[s^2]) + 2 a2 g s_mean]   (NoiseLevelProfile),
    // so the fade's own variance is what remains. On stationary Gaussian noise this is the former
    // correction Var(P) - 2 a2 s - s^2 exactly. The SNR is the RATIO OF THE MEANS (mean signal power
    // over mean noise power, the dial convention): a crash counts at its power, a fade at its depth.
    bool noiseBinFadingAndSnr(const std::vector<Complex>& cached_syms,
                              const std::vector<double>& bins, size_t n_bins, int valid_symbols,
                              const std::vector<float>& carrier_mag_sum) {
        const int nc = config_.num_carriers;
        if (static_cast<int>(n_bins) != nc + 1 || valid_symbols < 8) return false;
        const size_t K = static_cast<size_t>(valid_symbols);
        std::vector<double> bin_mean;
        const NoiseLevelProfile prof =
            dpskNoiseProfile(bins, n_bins, valid_symbols, valid_symbols, &bin_mean);
        if (!prof.valid) return false;
        double temporal_cv_sum = 0.0, signal_sum = 0.0, noise_sum = 0.0;
        int valid_carriers = 0;
        for (int c = 0; c < nc; ++c) {
            if (carrier_mag_sum[c] / valid_symbols < 0.001f) continue;  // dead carrier
            const double g = 0.5 * (bin_mean[static_cast<size_t>(c)] + bin_mean[static_cast<size_t>(c) + 1]) /
                             prof.mean;
            double p_sum = 0.0, p_sq = 0.0;
            for (size_t k = 0; k < K; ++k) {
                const double p = std::norm(std::complex<double>(cached_syms[k * nc + c]));
                p_sum += p;
                p_sq += p * p;
            }
            const double mean_p = p_sum / static_cast<double>(K);
            const double var_p = std::max(0.0, p_sq / static_cast<double>(K) - mean_p * mean_p);
            const double s_mean = g * prof.mean;
            const double a2 = std::max(mean_p - s_mean, 1e-3 * s_mean);
            const double fade_var = std::max(0.0, var_p - prof.noiseVarianceOfPower(g, a2));
            temporal_cv_sum += 0.5 * std::sqrt(fade_var) / a2;
            signal_sum += std::max(mean_p - s_mean, 0.0);
            noise_sum += s_mean;
            ++valid_carriers;
        }
        if (valid_carriers == 0 || !(noise_sum > 0.0)) return false;
        temporal_fading_index_ = static_cast<float>(temporal_cv_sum / valid_carriers);
        // The carrier correlator (sum / n) of white noise of variance v per sample has power v / n.
        last_noise_var_per_sample_ =
            (noise_sum / valid_carriers) * static_cast<double>(config_.samples_per_symbol);
        last_noise_levels_.resize(prof.shrunk.size());
        for (size_t k = 0; k < prof.shrunk.size(); ++k) last_noise_levels_[k] = prof.shrunk[k] / prof.mean;
        noise_bin_level_cv_ = static_cast<float>(prof.levelCv());
        // In-band SNR: nc cells of the symbol rate against the band's noise density, over the
        // reference FIR's noise bandwidth (inBandNoiseBandwidthHz); each cell at the noise-effective
        // SNR of its mean one (NoiseLevelProfile::effectiveSnr; = the ratio of the means on steady
        // noise). The profile's levels span every symbol of the frame; the mean over the valid ones.
        NoiseLevelProfile frame_prof = prof;
        frame_prof.shrunk.resize(K);
        const double gamma_mean = signal_sum / noise_sum;
        const double gamma_eff = frame_prof.effectiveSnr(gamma_mean);
        const double snr_inband = static_cast<double>(valid_carriers) * gamma_eff *
                                  static_cast<double>(config_.getSymbolRate()) /
                                  inBandNoiseBandwidthHz(config_.sample_rate);
        noise_bin_mean_snr_db_ = static_cast<float>(
            10.0 * std::log10(std::max(1e-12, static_cast<double>(valid_carriers) * gamma_mean *
                                                  static_cast<double>(config_.getSymbolRate()) /
                                                  inBandNoiseBandwidthHz(config_.sample_rate))));
        if (snr_inband > 0.0 && std::isfinite(snr_inband)) {
            last_noise_bin_snr_db_ = static_cast<float>(10.0 * std::log10(snr_inband));
            last_noise_bin_snr_valid_ = true;
        }
        LOG_DEMOD(DEBUG, "MC-DPSK noise bins: SNR %.1f dB in-band (noise-effective; ratio of means %.1f), "
                  "noise level CV %.2f (%zu symbols), temporal fading %.3f",
                  last_noise_bin_snr_valid_ ? last_noise_bin_snr_db_ : -99.0f, noise_bin_mean_snr_db_,
                  noise_bin_level_cv_, K, temporal_fading_index_);
        return true;
    }

    // Demodulate one symbol period for one carrier
    // CFO correction: mix at carrier frequency, but the samples have already been
    // (the CFO is removed inside demodulateOneSymbol; see corr_cfo_hz_)
    Complex demodulateOneSymbol(const float* samples, int carrier_idx) {
        // The carrier term restarts at 0 every symbol (the modulator's convention); the CFO term
        // is CONTINUOUS from the frame origin (corr_origin_), so a dial offset corr_cfo_hz_ is
        // removed exactly — mixing a REAL signal with a complex exponential needs no Hilbert.
        const double fs = static_cast<double>(config_.sample_rate);
        double cfo_phase0 = 0.0;
        if (corr_cfo_hz_ != 0.0f && corr_origin_ != nullptr) {
            cfo_phase0 = corr_origin_phase_ + 2.0 * M_PI * static_cast<double>(corr_cfo_hz_) *
                                                  static_cast<double>(samples - corr_origin_) / fs;
        }
        const float phase_inc = static_cast<float>(
            2.0 * M_PI * (static_cast<double>(carrier_freqs_[carrier_idx]) +
                          static_cast<double>(corr_cfo_hz_)) / fs);

        Complex sum(0.0f, 0.0f);
        float phase = static_cast<float>(std::fmod(cfo_phase0, 2.0 * M_PI));

        for (int i = 0; i < config_.samples_per_symbol; i++) {
            Complex mixer = std::polar(1.0f, -phase);
            sum += samples[i] * mixer;
            phase += phase_inc;
        }

        return sum / (float)config_.samples_per_symbol;
    }

    MultiCarrierDPSKConfig config_;
    std::vector<float> carrier_freqs_;
    std::vector<Complex> prev_symbols_;
    sync::ChirpSync chirp_sync_;

    // State machine
    State state_;
    Samples sample_buffer_;
    std::vector<float> soft_bits_;
    float cfo_hz_;
    float cfo_initial_phase_ = 0.0f;  // Initial phase for CFO correction (accumulated at frame start)
    // CFO removed inside demodulateOneSymbol: value, the sample that carries phase
    // corr_origin_phase_, and the phase at the first sample after the last consumed block.
    float corr_cfo_hz_ = 0.0f;
    std::vector<float> untracked_soft_bits_;
    const float* corr_origin_ = nullptr;
    double corr_origin_phase_ = 0.0;
    double corr_next_phase_ = 0.0;
    int chirp_position_;
    float last_chirp_corr_;
    size_t expected_data_bytes_ = 0;
    bool external_chirp_detected_ = false;  // True when chirp detected via external detectSync()

    // Per-carrier signal magnitudes (for fading detection)
    std::vector<float> carrier_magnitudes_;

    // Temporal fading index (Doppler-related magnitude variation over symbols)
    float temporal_fading_index_ = 0.0f;
    bool last_snr_valid_ = false;
    float last_snr_db_ = 0.0f;
    float noise_ref_rms_ = 0.0f;         // burst-time N (set per frame by the decoder)
    bool last_physical_snr_valid_ = false;
    float last_physical_snr_db_ = 0.0f;  // physical channel SNR (dial convention)
    // #58: data-aided fade-averaged SNR over the last demodulated data span.
    bool last_data_aided_snr_valid_ = false;
    float last_data_aided_snr_db_ = 0.0f;
    NoiseBinPlan noise_plan_;
    bool noise_plan_built_ = false;
    bool last_noise_bin_snr_valid_ = false;
    float last_noise_bin_snr_db_ = 0.0f;
    float noise_bin_level_cv_ = 0.0f;
    float noise_bin_mean_snr_db_ = 0.0f;  // the ratio of the means (diagnostic, beside the effective)
    std::vector<double> last_noise_levels_;
    double last_noise_var_per_sample_ = 0.0;

    // Precomputed sizes
    size_t chirp_samples_;
    size_t training_samples_;
    size_t ref_samples_;
    size_t preamble_samples_;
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

// Level 5 equivalent: 3 carriers, ~270 bps raw
inline MultiCarrierDPSKConfig level5() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 3;
    cfg.samples_per_symbol = 512;  // 93.75 baud
    cfg.bits_per_symbol = 2;       // DQPSK
    return cfg;
}

// Level 6 equivalent: 4 carriers, ~363 bps raw
inline MultiCarrierDPSKConfig level6() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 4;
    cfg.samples_per_symbol = 512;
    cfg.bits_per_symbol = 2;
    return cfg;
}

// Level 7 equivalent: 6 carriers, ~549 bps raw
inline MultiCarrierDPSKConfig level7() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 6;
    cfg.samples_per_symbol = 512;
    cfg.bits_per_symbol = 2;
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

// Level 9 equivalent: 10 carriers, ~922 bps raw
inline MultiCarrierDPSKConfig level9() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 10;
    cfg.samples_per_symbol = 512;
    cfg.bits_per_symbol = 2;
    return cfg;
}

// Level 10 equivalent: 13 carriers, ~1203 bps raw
inline MultiCarrierDPSKConfig level10() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 13;
    cfg.samples_per_symbol = 512;
    cfg.bits_per_symbol = 2;
    return cfg;
}

// Ultra levels: More carriers for higher throughput
// These are ProjectUltra-specific, tested on HF fading channels

// Level 11 (Ultra): 20 carriers, ~3750 bps raw
// TESTED: 100% success on moderate/poor fading @ 10-20 dB
// Sweet spot for fading channels - ~105 Hz carrier spacing
inline MultiCarrierDPSKConfig level11_ultra() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 20;
    cfg.samples_per_symbol = 512;
    cfg.bits_per_symbol = 2;
    return cfg;
}

// Level 12 (Ultra): 30 carriers, ~5625 bps raw
// TESTED: 100% success on GOOD channels @ 25 dB only
// Carrier spacing too tight (~68 Hz) for fading
inline MultiCarrierDPSKConfig level12_ultra() {
    MultiCarrierDPSKConfig cfg;
    cfg.num_carriers = 30;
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
    cfg.chirp_f_start = 1250.0f;
    cfg.chirp_f_end = 1750.0f;
    cfg.chirp_duration_ms = 1000.0f;
    return cfg;
}

} // namespace mc_dpsk_presets

} // namespace ultra
