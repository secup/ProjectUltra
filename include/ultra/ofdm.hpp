#pragma once

#include "types.hpp"
#include <memory>

namespace ultra {
namespace cpe_cfo { struct FrameMeasurement; }  // src/ofdm/cpe_cfo.hpp
namespace ofdm { namespace fading_index { struct LtsPowers; } }  // src/ofdm/fading_index.hpp


/**
 * OFDM Modulator
 *
 * Converts data bits into OFDM audio waveform.
 *
 * Design for HF:
 * - Narrow subcarrier spacing (~47 Hz) for Doppler tolerance
 * - Long symbols with cyclic prefix for multipath
 * - Scattered pilots for channel tracking
 * - Supports BPSK through QAM64
 */
class OFDMModulator {
public:
    explicit OFDMModulator(const ModemConfig& config);
    ~OFDMModulator();

    // Modulate data bytes into audio samples.
    // With carrier_mask_enabled, every carrier (data or pilot) whose logical bit in
    // active_carrier_mask is clear is sent as zero. Only OFDMChirpWaveform enables it, for an
    // explicit carrier mask under the carrier interleaver (wire name CarrierLDPC V1).
    Samples modulate(ByteSpan data, Modulation mod,
                     uint64_t active_carrier_mask = UINT64_MAX,
                     bool carrier_mask_enabled = false);

    // Generate training symbols for chirp-based acquisition
    // Call AFTER generating chirp, BEFORE modulate()
    // Resets mixer so training + data are phase-coherent
    Samples generateTrainingSymbols(int count = 2);

    // Get samples per symbol (including CP)
    size_t samplesPerSymbol() const;

    // Get data bits per symbol at given modulation
    size_t bitsPerSymbol(Modulation mod) const;

    // Test/debug: flattened data-carrier symbols from the last modulate() call,
    // after carrier masking and before IFFT.
    Symbol getLastDataCarrierSymbolsForTesting() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/**
 * OFDM Demodulator
 *
 * Converts received audio back to data bits.
 * Includes channel estimation and equalization.
 */
class OFDMDemodulator {
public:
    explicit OFDMDemodulator(const ModemConfig& config);
    ~OFDMDemodulator();

    // Take the next air block of LLRs (getAirBlockBits() of them, fewer only for a short tail).
    std::vector<float> getSoftBits();

    // The demodulator's internal channel-quality SNR (dB): the LTS pair's SNR on the decode-path
    // noise scale (the noise of the two-symbol average, so 3.01 dB above the single-symbol SNR;
    // clamped to 5-40 dB). Its per-symbol pilot smoothing never runs with scattered pilots (every
    // coherent OFDM config; updatePilotSnrEstimate). Not on the calibrated in-band scale, and no
    // LLR input.
    float getEstimatedSNR() const;

    // The LTS meter's in-band SNR (dB) of the last frame (the repeated-LTS difference noise; LTS
    // only, no pilot residual). "Broadband" in the name is historical (the SNRSource tag is
    // OFDM_BROADBAND); the reading is in-band. Not an LLR input either.
    bool hasLastOFDMBroadbandSNREstimate() const;
    float getLastOFDMBroadbandSNREstimate() const;
    // The LTS meter's reading (in-band SNR of the LTS span) of the last processPresynced pass only,
    // and its sampling error (dB); false when that pass published none.
    bool frameLtsSnrDb(float& db, float& sd_db) const;
    // The same pass's LTS span power through the in-band filter (in_band::spanPower) and the outputs
    // it was read over: the numerator of the frame's power-ratio channel SNR (snr_scale::ofdmChannel).
    bool frameLtsSpanPower(double& power, size_t& outputs) const;

    // Radio-agnostic decision-directed EVM SNR (dB): measured from the scatter of the
    // equalized data constellation around its own hard decisions — no reference power,
    // no noise-shape assumption, no per-bench offset.
    // Move the just-completed frame's finalized observation to the caller.
    // One-shot by design: a later erasure/no-process path cannot reuse it.
    bool takeEvmSnr(float& evm_snr_db, size_t& carrier_count);
    // This pass's carriers as measured (each carrier's decision-directed reading and usable-cell
    // fraction, ofdm/effective_snr.hpp); one-shot like takeEvmSnr. False when not measured.
    bool takeFrameCarriers(FrameCarrierReadings& out);

    // The CFO (Hz) the last frame was demodulated at: the preset value (setFrequencyOffset*)
    // plus the LTS residual correction applied to it, if any. No per-symbol pilot tracking moves it.
    float getFrequencyOffset() const;

    // Get the last LTS-derived timing offset in samples.
    // Positive means the FFT window should start later.
    float getLastTimingOffsetSamples() const;

    // Set frequency offset for CFO correction (call before processPresynced)
    // Use when CFO is estimated externally (e.g., from chirp preamble)
    void setFrequencyOffset(float cfo_hz);

    // Standard deviation (Hz) of the prior CFO error for the next frame(s): drives the LTS-pair
    // MMSE frame correction K = P / (P + R) (src/ofdm/lts_cfo_update.hpp). 0 = certified prior
    // (no LTS frame correction); +inf (the default) = no prior information.
    void setCfoPriorSigmaHz(double sigma_hz);

    // Set frequency offset with initial phase (for continuous CFO tracking)
    // initial_phase_rad: the accumulated CFO phase at the start of samples
    // This is needed when processing starts at a known position in the audio stream
    // where CFO has already accumulated phase = 2π × CFO × elapsed_samples / sample_rate
    void setFrequencyOffsetWithPhase(float cfo_hz, float initial_phase_rad);

    // Get equalized symbols for constellation display
    Symbol getConstellationSymbols() const;

    // Modulation of the symbols returned by getConstellationSymbols() (the buffer
    // is reset on modulation change, so this is the modulation of the whole set).
    Modulation getConstellationModulation() const;

    // Check if demodulator is currently synchronized (processing a frame)
    bool isSynced() const;

    // True while the last processPresynced pass's soft bits remain to be taken with getSoftBits().
    bool hasPendingData() const;

    // The air block in bits (648): the unit a frame's air bits are counted in (cw x 648, turbo
    // data and LDPC control alike). getSoftBits() hands LLRs out one block at a time, and
    // processPresynced() reports ready from one block.
    size_t getAirBlockBits() const;

    // Process pre-synced samples: the demodulator does not search for frames.
    // The caller's acquisition (OFDMChirpWaveform: chirp, warm LTS, frame
    // structure) supplies the timing and, through setFrequencyOffset*, the CFO.
    //
    // ROBUST ACQUISITION:
    // - samples start at the frame's first training (LTS) symbol
    // - training_symbols: number of LTS training symbols at start (default: 2)
    //   These are used for channel estimation (not decoded as data)
    // - Remaining symbols are demodulated as data
    //
    // Returns true when the pass produced at least one air block of soft bits (it then publishes
    // the frame's EVM reading).
    bool processPresynced(SampleSpan samples, int training_symbols = 2);

    // Reset state (e.g., after sync loss)
    void reset();

    // The last LTS's single-frame fading index (INV-OFDM-FADING-INDEX-001, src/ofdm/fading_index.hpp:
    // lag-1 across-carrier autocovariance of the carrier powers, amplitude-equivalent scale). The
    // receiver publishes the session value (StreamingDecoder::sessionFadingIndex), which also removes
    // the link's static response.
    float getFadingIndex() const;
    // The last LTS's carrier powers by logical carrier and estimate variance; returns its serial
    // (process-wide, increasing), 0 when this demodulator has measured no LTS since its last frame start.
    uint64_t getLastLtsPowers(ofdm::fading_index::LtsPowers& out) const;
    float getLastPilotFrequencyCV() const;
    float getLastPilotTemporalCV() const;
    // Normalized lag-1 autocovariance of each carrier's pilot magnitudes, power-weighted (-1 unmeasured):
    // the 500 Hz steadiness statistic only.
    float getLastPilotTemporalAutocov() const;
    float getLastPilotSymbolMeanCV() const;

    // Last LTS channel-estimation metrics from processPresynced().
    float getLastLTSSignalPower() const;
    float getLastLTSChannelMagnitude() const;
    float getLastLTSResidualCFOHz() const;
    // What the last frame measured about its own CFO error (src/ofdm/cpe_cfo.hpp): the CPE
    // trajectory's slope and the LTS pair's standard error.
    cpe_cfo::FrameMeasurement getFrameCfoMeasurement() const;
    // LTS-pair structure statistic of the last frame (see demodulator_impl.hpp).
    float getLastLTSPairChi() const;

    // Override the Wiener correlation-model parameters (Doppler Hz / delay spread s) from a
    // measured channel-class verdict (ADAPTIVITY_AUDIT Case #2): the StreamingDecoder pushes
    // 0.1 Hz / 1 ms on a confident Good Doppler-coherence verdict. Until set, each frame uses its
    // own priors (Doppler from its pilots, delay spread from its LTS), else the robust 1 Hz / 2 ms.
    void setWienerChannelParams(float doppler_hz, float delay_spread_s);

    // RX-local carrier erasure: equalize() flags the carriers whose |H|^2 / sigma^2 is below
    // RX_ERASURE_GAMMA_FLOOR_LINEAR (-6 dB) and demodulateSymbol() writes zero LLRs for them.
    // Meant for frames of two or more air blocks; callers decoding a one-codeword control frame
    // leave it disabled.
    void setRXCarrierErasureEnabled(bool enabled);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    // processPresynced's steps, in the order it runs them (ofdm_stream_processor.cpp).
    void resetFrameState();
    void selectCoarseCfo(const float* ptr, int training_symbols);
    bool estimateChannelFromTraining(const float*& ptr, size_t& remaining, int training_symbols);
    void publishPresyncedPassContext(SampleSpan samples, int training_symbols, size_t remaining);
    void demodulateDataSymbols(const float* ptr, size_t remaining);
    void logFirstAirBlockLlrStats() const;
};

} // namespace ultra
