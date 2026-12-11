#pragma once

// OFDMChirpWaveform - coherent OFDM with chirp synchronization
//
// The OFDM band (wideband OFDM_CHIRP, 500 Hz OFDM_NARROW) above the MC-DPSK floor. Coherent only:
// pilot-aided BPSK, QPSK, 8PSK and 16/32/64QAM; differential modulation lives in MC-DPSK, and any
// other configured modulation falls back to QPSK.
//
// Features:
// - Dual-chirp preamble for cold sync (connect, first groups, resends); connected data frames are
//   found on their light LTS pair or by the frame-structure search (no chirp)
// - Scattered pilots with two-sided Wiener interpolation for fading channels
// - Frequency diversity across carriers; the carrier interleaver (wire name CarrierLDPC V1) on
//   the wideband geometry
// - CFO-tolerant via complex correlation chirp detection

#include "waveform_interface.hpp"
#include "ultra/dsp.hpp"
#include "ultra/ofdm.hpp"
#include "sync/chirp_sync.hpp"
#include <memory>
#include <utility>
#include <vector>

namespace ultra {

class OFDMChirpWaveform : public IWaveform {
public:
    // Create with default configuration (wideband OFDM_CHIRP)
    OFDMChirpWaveform();

    // Create with specific config (defaults to OFDM_CHIRP mode)
    explicit OFDMChirpWaveform(const ModemConfig& config);

    // Create with specific config and explicit waveform mode
    // Use OFDM_NARROW for narrowband operation
    OFDMChirpWaveform(const ModemConfig& config, protocol::WaveformMode mode);

    ~OFDMChirpWaveform() override = default;

    // ========================================================================
    // IWaveform - Identity
    // ========================================================================

    WaveformCapabilities getCapabilities() const override;

    // ========================================================================
    // IWaveform - Configuration
    // ========================================================================

    void configure(Modulation mod, CodeRate rate) override;
    void setFrequencyOffset(float cfo_hz) override;
    void setTxFrequencyOffset(float cfo_hz) override;
    // The CFO phase a frame's demodulation starts from at absolute stream sample n:
    // -2*pi*frac(cfo*n/fs) in [-pi, pi]. n counts every sample since the decoder started, so it
    // grows for as long as the station runs; formed in double with no loop, the phase stays exact and
    // its cost constant (BUG-CFO-PHASE-WRAP-HANG: a float wrap loop that never ended past 2^27 rad).
    static float cfoPhaseAtSample(float cfo_hz, uint64_t n, float sample_rate);
    Modulation getModulation() const override { return config_.modulation; }
    CodeRate getCodeRate() const override { return config_.code_rate; }

    // ========================================================================
    // IWaveform - TX
    // ========================================================================

    Samples generatePreamble() override;
    Samples generateDataPreamble() override;  // Training only, no chirp
    Samples generateSettlingSymbols(size_t count) override;
    Samples modulate(const Bytes& encoded_data) override;
    void setCarrierMask(uint64_t active_mask) override;
    void setCarrierInterleaverEnabled(bool enabled) override;

    // ========================================================================
    // IWaveform - RX
    // ========================================================================

    bool detectSync(SampleSpan samples, SyncResult& result, float threshold = 0.15f) override;
    bool detectDataSync(SampleSpan samples, SyncResult& result,
                        float known_cfo_hz = 0.0f, float threshold = 0.3f) override;
    bool supportsDataPreamble() const override { return true; }
    void setCfoPriorCertified(bool certified) override;
    void setCfoPriorUninformed() override;
    size_t frameStructureSpanSamples() const override;
    bool detectFrameStructure(SampleSpan samples, SyncResult& result, float known_cfo_hz,
                              double false_alarm_budget) override;
    void setStructurePriorPilotSpacing(int pilot_spacing) override {
        structure_prior_pilot_spacing_ = pilot_spacing;
    }
    void setStructureLadderPilotSpacings(const std::vector<int>& spacings) override {
        structure_ladder_pilot_spacings_ = spacings;
    }
    void setAbsoluteTrainingPosition(size_t pos) override;
    bool process(SampleSpan samples) override;
    std::vector<float> getSoftBits() override;
    void setRXCarrierErasureEnabled(bool enabled) override;
    void reset() override;

    // ========================================================================
    // IWaveform - Status
    // ========================================================================

    bool isSynced() const override;
    float estimatedSNR() const override;
    bool hasLastOFDMBroadbandSNREstimate() const override;
    bool frameLtsSnrDb(float& db, float& sd_db) const override;
    bool frameLtsSpanPower(double& power, size_t& outputs) const override;
    float getLastOFDMBroadbandSNREstimate() const override;
    bool takeEvmSnrEstimate(float& evm_snr_db, size_t& carrier_count) override;
    bool takeFrameCarriers(FrameCarrierReadings& out) override;
    float estimatedCFO() const override;
    float getFadingIndex() const override;  // the last LTS's single-frame fading index
    uint64_t getLastLtsPowers(ofdm::fading_index::LtsPowers& out) const override;
    float getLastPilotFrequencyCV() const override;
    float getLastPilotTemporalCV() const override;
    float getLastPilotTemporalAutocov() const override;
    float getLastPilotSymbolMeanCV() const override;
    float getLastLTSSignalPower() const override;
    float getLastLTSChannelMagnitude() const override;
    float getLastLTSResidualCFOHz() const override;
    cpe_cfo::FrameMeasurement getFrameCfoMeasurement() const override;
    float getLastLTSPairChi() const override;
    void setWienerChannelParams(float doppler_hz, float delay_spread_s) override;
    std::vector<std::complex<float>> getConstellationSymbols() const override;
    Modulation getConstellationModulation() const override;

    // ========================================================================
    // IWaveform - Frame geometry and sizing
    // ========================================================================

    int getCarrierCount() const override { return static_cast<int>(config_.num_carriers); }
    int getSamplesPerSymbol() const override;
    int getPreambleSamples() const override;
    int getDataPreambleSamples() const override;  // Training only
    int getMinSamplesForFrame() const override;
    int getMinSamplesForControlFrame() const override;
    int getMinSamplesForCWCount(int num_cw) const override;

    // ========================================================================
    // OFDM-Chirp Specific
    // ========================================================================

    // Burst group-start marker: true if last detectDataSync() found negated LTS1
    bool groupStartMarkerLatched() const override { return group_start_marker_latched_; }
    float groupStartMarkerNoiseThreshold(double budget) const override;
    void releaseGroupStartMarkerLatch() override { group_start_marker_latched_ = false; }
    // detectDataSync's search region past the signal start: kDataSyncSearchSymbols symbols
    // (kDataSyncQuietSearchSymbols when the window opens on quiet audio).
    static constexpr int kDataSyncSearchSymbols = 8;
    static constexpr int kDataSyncQuietSearchSymbols = 4;
    float getLastTimingOffsetSamples() const override;

    // The data pilot grid in use (the encoder's and decoder's data-carrier count)
    int getPilotSpacing() const override { return config_.pilot_spacing; }

    // Get internal config
    const ModemConfig& getConfig() const { return config_; }

    // Get chirp sync for direct access
    sync::ChirpSync* getChirpSync() { return chirp_sync_.get(); }

    Symbol getLastDataCarrierSymbolsForTesting() const;

    // The dual chirp an OFDM geometry sends (the airtime model reads it, INV-AIRTIME-001).
    static sync::ChirpConfig chirpConfigFor(const ModemConfig& config);

private:
    void initComponents();
    sync::ChirpConfig getChirpConfig() const;
    void configurePilotsForCodeRate(CodeRate rate);
    bool carrierInterleaverGeometryEligible() const;
    bool carrierInterleaverBlockCountSupported(size_t air_blocks) const;
    void invalidateDataSyncTemplate();
    bool ensureDataSyncTemplate(int symbol_samples);

    protocol::WaveformMode mode_ = protocol::WaveformMode::OFDM_CHIRP;
    ModemConfig config_;
    std::unique_ptr<OFDMModulator> modulator_;
    std::unique_ptr<OFDMDemodulator> demodulator_;
    std::unique_ptr<sync::ChirpSync> chirp_sync_;
    HilbertTransform data_sync_hilbert_{65};
    std::vector<Complex> data_sync_analytic_scratch_;
    // detectDataSync: (offset, matched-filter score) of every coarse point of one scan.
    std::vector<std::pair<int, float>> data_sync_coarse_mf_scratch_;
    // Preamble-less structure acquisition (the connected group-start search): see
    // detectFrameStructure() in the .cpp for the statistic and its noise law.
    std::unique_ptr<FFT> structure_fft_;
    std::vector<Complex> structure_fft_in_, structure_fft_out_;
    // The commanded rung's pilot grid while it is in doubt (setStructurePriorPilotSpacing, 0 = none).
    int structure_prior_pilot_spacing_ = 0;
    // Monitor only: the session ladder's grids while the rung is unknown (setStructureLadderPilotSpacings).
    std::vector<int> structure_ladder_pilot_spacings_;
    std::vector<Complex> data_sync_template_analytic_;
    float data_sync_template_energy_ = 0.0f;
    int data_sync_template_symbol_samples_ = 0;

    // State
    float cfo_hz_ = 0.0f;
    float last_cfo_ = 0.0f;
    // Set with last_cfo_ (a sync or a demodulated frame measured it); never cleared, as last_cfo_
    // is not (the CFO is kept across reset() for continuous tracking).
    bool has_last_cfo_ = false;
    uint64_t carrier_mask_ = UINT64_MAX;
    bool carrier_interleaver_enabled_ = false;
    bool rx_carrier_erasure_enabled_ = false;
    bool synced_ = false;
    std::vector<float> soft_bits_;

    // Sample position where training starts (from detectSync)
    // Used to calculate initial CFO phase for correct phase tracking
    size_t training_start_sample_ = 0;
    size_t absolute_training_start_sample_ = 0;
    bool has_absolute_training_start_sample_ = false;

    // Burst group-start marker detection (negated LTS1)
    // Two-flag design:
    //   group_start_marker_detected_: consumed by process() to undo LTS negation (one-shot)
    //   group_start_marker_latched_: readable by streaming_decoder after process() returns
    bool group_start_marker_detected_ = false;
    bool group_start_marker_latched_ = false;
};

} // namespace ultra
