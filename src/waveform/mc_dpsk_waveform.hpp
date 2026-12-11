#pragma once

// MCDPSKWaveform - Multi-Carrier DPSK waveform implementation
//
// Wraps MultiCarrierDPSKModulator, MultiCarrierDPSKDemodulator, and ChirpSync
// to provide the IWaveform interface.
//
// Features:
// - Chirp preamble for robust sync at low SNR (-3 to +10 dB)
// - Multi-carrier DQPSK with frequency diversity
// - CFO-tolerant via complex correlation chirp detection
// - Used for connection establishment (CONNECT/DISCONNECT)

#include "waveform_interface.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include "sync/chirp_sync.hpp"
#include <memory>

namespace ultra {

class MCDPSKWaveform : public IWaveform {
public:
    // Create with default configuration (8 carriers)
    MCDPSKWaveform();

    // Create with specific carrier count
    explicit MCDPSKWaveform(int num_carriers);

    // Create with full configuration
    explicit MCDPSKWaveform(const MultiCarrierDPSKConfig& config);

    ~MCDPSKWaveform() override = default;

    // ========================================================================
    // IWaveform - Identity
    // ========================================================================

    std::string getName() const override { return "MC-DPSK"; }
    WaveformCapabilities getCapabilities() const override;

    // ========================================================================
    // IWaveform - Configuration
    // ========================================================================

    void configure(Modulation mod, CodeRate rate) override;
    void setFrequencyOffset(float cfo_hz) override;
    void setTxFrequencyOffset(float cfo_hz) override;
    Modulation getModulation() const override { return modulation_; }
    CodeRate getCodeRate() const override { return code_rate_; }
    float getFrequencyOffset() const override { return cfo_hz_; }

    // ========================================================================
    // IWaveform - TX
    // ========================================================================

    Samples generatePreamble() override;
    Samples modulate(const Bytes& encoded_data) override;

    // ========================================================================
    // IWaveform - RX
    // ========================================================================

    bool detectSync(SampleSpan samples, SyncResult& result, float threshold = 0.15f) override;
    bool process(SampleSpan samples) override;
    std::vector<float> getSoftBits() override;
    // Untracked soft bits of the last demodulated frame when the residual tracker applied a
    // correction (else empty); see MultiCarrierDPSKDemodulator::takeUntrackedSoftBits.
    std::vector<float> takeUntrackedSoftBits();

    // M-FSK re-demodulation of the last frame process() saw (same chirp timing and CFO): the
    // receiver does not know a handshake frame's payload modulation until one decode passes its
    // CRC, so a failed DPSK CONNECT is read again as M-FSK (protocol/frame_v2.hpp
    // kHandshakeMfsk*). The reading of that demodulation is held until the caller confirms the
    // decode (adoptPendingMfskReading), so a failed attempt leaves the frame's readings alone.
    // data_symbols > 0: demodulate only the training, reference and that many data symbols.
    std::vector<float> mfskSoftBitsOfLastFrame(int tones, size_t data_symbols = 0);
    // The observation behind the last mfskSoftBitsOfLastFrame (for joint combining of copies).
    const MultiCarrierDPSKDemodulator::MfskObservation& lastMfskObservation() const {
        return last_mfsk_observation_;
    }
    // The observation behind the last frame process() / processDataOnly() demodulated at a 16-FSK
    // rung (a session DATA frame; INV-MCDPSK-DATA-COMBINE-001). nullptr before any demodulator.
    const MultiCarrierDPSKDemodulator::MfskObservation* lastDataMfskObservation() const {
        return demodulator_ ? &demodulator_->lastMfskObservation() : nullptr;
    }
    void adoptPendingMfskReading(float reading_offset_db = 0.0f);
    void reset() override;

    // Demodulate MC-DPSK continuation samples that follow an already-processed
    // training/reference symbol. Keeps the differential phase cursor intact.
    bool processDataOnly(SampleSpan samples);

    // ========================================================================
    // IWaveform - Status
    // ========================================================================

    bool isSynced() const override;
    bool hasData() const override;
    bool hasEstimatedSNR() const { return last_snr_valid_; }
    float estimatedSNR() const override;
    // #58 data-aided fade-averaged SNR over the last demodulated frame's whole
    // data span (vs the ~170 ms training snapshot in estimatedSNR()). The
    // consumer must gate on the frame's LDPC decode success before routing it.
    bool hasDataAidedSNR() const { return last_data_aided_snr_valid_; }
    float getDataAidedSNRdB() const { return last_data_aided_snr_; }
    // Physical channel SNR plumbing (handoff §2): the decoder supplies the
    // burst-time noise reference before decode; the demodulator computes the
    // power-ratio SNR over the exact training span it processes.
    void setNoiseReferenceRMS(float rms, double rel_sd) override {
        if (demodulator_) demodulator_->setNoiseReferenceRMS(rms, rel_sd);
    }
    PhysicalSnr physicalSnr(PhysicalSpan span) const override {
        return demodulator_ ? demodulator_->physicalSnr(span) : PhysicalSnr{};
    }
    // The last frame's measured noise (INV-MCDPSK-NOISE-BINS-001): per-data-symbol levels over the
    // frame mean, the mean as a per-sample variance, and where the data starts in a frame span.
    const std::vector<double>* lastNoiseLevels() const {
        return demodulator_ ? &demodulator_->lastNoiseLevels() : nullptr;
    }
    double lastNoiseVariancePerSample() const {
        return demodulator_ ? demodulator_->lastNoiseVariancePerSample() : 0.0;
    }
    size_t framePreambleSamples() const { return demodulator_ ? demodulator_->preambleSamples() : 0; }
    // Measure the payload span's physical SNR over exactly `data` (a frame's own data symbols; the
    // first frame's decode window also holds the other hypotheses' spans and the next frames).
    void measurePayloadSpan(SampleSpan data) {
        if (demodulator_) demodulator_->updateDataSpanPhysicalSNR(data);
    }
    float estimatedCFO() const override;
    std::vector<std::complex<float>> getConstellationSymbols() const override;

    // ========================================================================
    // IWaveform - GUI Display
    // ========================================================================

    int getCarrierCount() const override { return config_.num_carriers; }
    int getSamplesPerSymbol() const override { return config_.samples_per_symbol; }
    int getPreambleSamples() const override;
    int getMinSamplesForFrame() const override;
    int getMinSamplesForCWCount(int num_cw) const override;
    int getDataOnlySamplesForCWCount(int num_cw) const;
    // COMPACT SESSION DATA FRAMES (INV-MCDPSK-FRAME-001): a frame of num_cw session codewords at
    // rung `mod` occupies protocol::mcdpsk_frame::airBitsFor(num_cw, mod) air bits - num_cw x 648
    // except MFSK16_FAST (half). Control frames and v2 chains keep getMinSamplesForCWCount.
    // Training + reference + data, at `mod` on this profile (another rung: the look-ahead for what
    // the sender may have dropped to, a peek covering every rung the peer may send at).
    int getCompactFrameSamplesAt(Modulation mod, int num_cw) const;
    int getCompactDataSamplesAt(Modulation mod, int num_cw) const;
    // The same at the configured rung.
    int getMinSamplesForCompactFrame(int num_cw) const {
        return getCompactFrameSamplesAt(modulation_, num_cw);
    }
    int getDataOnlySamplesForCompactFrame(int num_cw) const {
        return getCompactDataSamplesAt(modulation_, num_cw);
    }

    // ========================================================================
    // MC-DPSK Specific
    // ========================================================================

    // A data-only continuation's carried state (MultiCarrierDPSKDemodulator::ContinuationState):
    // saved before a block, restored to demodulate the same block again at another CFO.
    MultiCarrierDPSKDemodulator::ContinuationState continuationState() const {
        return demodulator_ ? demodulator_->continuationState()
                            : MultiCarrierDPSKDemodulator::ContinuationState{};
    }
    void restoreContinuation(const MultiCarrierDPSKDemodulator::ContinuationState& state,
                             float cfo_hz) {
        cfo_hz_ = cfo_hz;
        if (demodulator_) demodulator_->restoreContinuation(state, cfo_hz);
    }

    // Get configuration
    const MultiCarrierDPSKConfig& getConfig() const { return config_; }

    // ========================================================================
    // Channel Quality / Fading Detection (IWaveform override)
    // ========================================================================

    // Get fading index (0-1, higher = more fading)
    // Based on per-carrier signal magnitude variance
    float getFadingIndex() const override;
    bool getFadingComponents(float& frequency, float& temporal) const override;


private:
    void initComponents();

    MultiCarrierDPSKConfig config_;
    std::unique_ptr<MultiCarrierDPSKModulator> modulator_;
    std::unique_ptr<MultiCarrierDPSKDemodulator> demodulator_;
    std::unique_ptr<sync::ChirpSync> chirp_sync_;

    // State
    Modulation modulation_ = Modulation::DQPSK;
    CodeRate code_rate_ = CodeRate::R1_4;
    float cfo_hz_ = 0.0f;
    bool synced_ = false;
    std::vector<float> soft_bits_;
    float last_snr_ = 0.0f;
    bool last_snr_valid_ = false;
    // #58: whole-frame data-aided fade-averaged SNR (sibling of last_snr_).
    float last_data_aided_snr_ = 0.0f;
    std::vector<float> last_frame_samples_;
    bool pending_mfsk_snr_valid_ = false;
    MultiCarrierDPSKDemodulator::MfskObservation last_mfsk_observation_;
    float pending_mfsk_snr_db_ = 0.0f;
    float pending_mfsk_fading_index_ = 0.0f;
    float pending_mfsk_fading_frequency_ = 0.0f;
    float pending_mfsk_fading_temporal_ = 0.0f;
    bool mfsk_fading_override_valid_ = false;
    float mfsk_fading_override_ = 0.0f;
    float mfsk_fading_override_frequency_ = 0.0f;
    float mfsk_fading_override_temporal_ = 0.0f;
    bool last_data_aided_snr_valid_ = false;
    float last_cfo_ = 0.0f;
};

} // namespace ultra
