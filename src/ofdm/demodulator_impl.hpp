#pragma once

// OFDMDemodulator::Impl - Private implementation struct
// Split across multiple .cpp files for maintainability

#include "carrier_motion.hpp"
#include "ultra/ofdm.hpp"
#include "ultra/dsp.hpp"
#include <limits>
#include <atomic>
#include <mutex>
#include <vector>
#include "ofdm/fading_index.hpp"
#include <algorithm>
#include "ofdm/frequency_selectivity.hpp"

namespace ultra {

struct OFDMDemodulator::Impl {
    ModemConfig config;
    FFT fft;
    NCO mixer;

    // Carrier indices (must match modulator)
    std::vector<int> data_carrier_indices;
    std::vector<int> pilot_carrier_indices;
    std::vector<size_t> data_logical_carrier_indices;
    std::vector<size_t> pilot_logical_carrier_indices;
    std::vector<Complex> pilot_sequence;

    // Synchronization state (atomic for thread-safe UI access)
    enum class State { SEARCHING, SYNCED };
    std::atomic<State> state{State::SEARCHING};
    std::atomic<int> synced_symbol_count{0};

    size_t symbol_samples;

    // Reused OFDM hot-path scratch. These buffers are single-thread owned by
    // the demodulator instance and avoid heap churn in per-symbol processing.
    std::vector<Complex> baseband_scratch;
    std::vector<Complex> symbol_scratch;
    std::vector<Complex> freq_domain_scratch;
    std::vector<Complex> equalized_scratch;
    std::vector<Complex> constellation_update_scratch;

    // Channel estimate (per carrier)
    std::vector<Complex> channel_estimate;
    // Per-carrier NORMALIZED channel-estimate error variance (the
    // Wiener interpolator's MMSE residual in [0,1], or the 0.04 non-Wiener fallback),
    // populated in updateChannelEstimate, consumed in equalize() as the eps_H LLR term
    // (kHerrLlrK). Indexed by fft carrier, parallel to channel_estimate.
    std::vector<float> per_carrier_h_error_var_;
    float noise_variance = 0.1f;

    // Internal channel-quality SNR (getEstimatedSNR): set from the LTS pair on the decode-path noise
    // scale; updatePilotSnrEstimate's per-symbol smoothing never runs with scattered pilots (every
    // coherent OFDM config). No LLR input. snr_symbol_count is read only by a debug log.
    float estimated_snr_linear = 1.0f;
    float snr_alpha = 0.3f;
    int snr_symbol_count = 0;

    // The LTS meter's in-band SNR of the last frame (updateLastSNREstimate; the LTS pair only, no
    // pilot residual), read through getLastOFDMBroadbandSNREstimate. Never an LLR input.
    bool last_snr_db_estimate_valid = false;
    float last_snr_db_estimate = 0.0f;
    // The LTS meter's reading of THIS physical frame (processPresynced pass), not carried over from
    // an earlier frame: the frame's channel SNR is derived from it (phy/core/snr_scale.hpp). A pass
    // whose LTS published nothing has none (BUG-OFDM-FAILED-MEMBER-READING's stale reading).
    bool lts_frame_reading_valid = false;
    float lts_frame_reading_db = 0.0f;
    float lts_frame_reading_sd_db = 0.0f;  // its sampling error (updateLastSNREstimate)
    // The LTS span's in-band power (estimateChannelFromLTS), for the power-ratio channel SNR.
    bool lts_span_power_valid = false;
    double lts_span_power = 0.0;
    size_t lts_span_outputs = 0;

    // ── Radio-agnostic decision-directed EVM SNR ──
    // Measured from the scatter of the equalized DATA constellation around its own
    // hard decisions: SNR = Sum|hardDecision|^2 / Sum|equalized - hardDecision|^2 over
    // non-erased data carriers, accumulated across a burst's data symbols. This is the
    // demod's OWN error vector — it needs NO reference power, NO noise-shape assumption
    // and NO per-bench offset (the +8.70 dB kOfdmLegacyAnchorScaleOffsetDb some consumers of
    // last_snr_db_estimate once added was deleted 2026-12-06). It measures signal power
    // empirically (Sum|decision|^2)
    // so it is constant-free regardless of constellation normalization. Exactly what
    // MC-DPSK's data-aided estimator does in the differential domain (multi_carrier_dpsk.hpp).
    // Consumed by the EVM rate selector (protocol/evm_rate_selector.hpp).
    // GAIN-CORRECTED EVM: the MMSE equalizer leaves a scalar gain-shrinkage on the
    // constellation, so a raw |eq - decision|^2 counts that gain error as "noise" and
    // saturates the SNR at high true-SNR. Remove it by the least-squares fit g = S_de/S_ee
    // (the best scalar matching eq to the decisions), leaving pure noise:
    //   S_dd = Sum|decision|^2 ; S_ee = Sum|eq|^2 ; S_de = Sum Re(decision*conj(eq))
    //   noise = S_dd - S_de^2/S_ee ;  SNR = S_dd / noise.
    // A pure gain error (eq = a*ideal) yields noise=0 (not counted); only genuine scatter
    // survives. Constant-free and radio-agnostic.
    double evm_dd_accum_ = 0.0;   // S_dd = Sum |hard decision|^2 (signal power)
    double evm_ee_accum_ = 0.0;   // S_ee = Sum |equalized|^2
    double evm_de_accum_ = 0.0;   // S_de = Sum Re(decision * conj(equalized))
    size_t evm_carrier_count_ = 0;
    bool last_evm_snr_valid_ = false;
    float last_evm_snr_db_ = 0.0f;
    size_t last_evm_carrier_count_ = 0;
    // The same sums per carrier (keyed by FFT bin), for the multi-carrier effective SNR
    // (effective_snr.hpp): a code sees the mutual information of each carrier, not the pooled
    // error. evm_pc_cells_ counts every data cell of the carrier, erased ones included (an erased
    // cell carries nothing); evm_pc_used_ the cells that entered the sums.
    std::vector<double> evm_pc_dd_, evm_pc_ee_, evm_pc_de_;
    std::vector<uint32_t> evm_pc_used_, evm_pc_cells_;
    Modulation evm_frame_mod_ = Modulation::AUTO;
    // The last finalized frame's carriers (effective_snr.hpp); one-shot via takeFrameCarriers.
    FrameCarrierReadings last_frame_carriers_;
    // EVM SNR (dB) from the live accumulation.  This helper is private to the
    // frame finalizer: public readers only see last_evm_snr_db_ after the pass
    // that produced it has reached its own completion boundary.
    float currentEvmSnrDb() const {
        if (evm_carrier_count_ > 0 && evm_ee_accum_ > 0.0) {
            const double noise = evm_dd_accum_ - (evm_de_accum_ * evm_de_accum_) / evm_ee_accum_;
            if (noise <= 0.0) return 60.0f;
            const double lin = evm_dd_accum_ / noise;
            return 10.0f * static_cast<float>(std::log10(std::max(lin, 1.0e-9)));
        }
        return last_evm_snr_db_;
    }
    // Start/finalize one demodulation pass.  A new pass invalidates the previous
    // one-shot observation immediately; only a complete pass publishes a value.
    // This keeps a failed/erased frame from borrowing its predecessor's EVM.
    void beginEvmSnrFrame();
    void finalizeAndResetEvmSnr();

    // Last LTS estimate quality. False training locks on silence/noise have
    // near-zero values here even when the clipped LLR stream looks plausible.
    float last_lts_signal_power = 1.0f;
    float last_lts_channel_magnitude = 1.0f;
    float last_lts_residual_cfo_hz = 0.0f;
    // LTS-pair structure statistic chi = |sum_k unit(H1_k conj(H0_k))|^2 / N_k. ~Exp(1) on
    // noise or a misaligned window; large on ANY aligned real frame, faded or not (unit
    // normalization ignores amplitude). FEC-independent "a peer frame is here" evidence.
    float last_lts_pair_chi = 0.0f;
    double last_lts_residual_sigma_hz = std::numeric_limits<double>::infinity();

    // The LTS single-frame fading index (channel_equalizer_lts.cpp, ofdm/fading_index.hpp), then
    // overwritten per data symbol by the raw pilot magnitude CV (channel_equalizer_pilot.cpp), which
    // only the pilot statistics' fallback and the logs read. No demodulator decision reads either.
    float last_fading_index = 0.0f;
    // The last LTS's carrier powers by logical carrier and its estimate variance, the input of the
    // decoder's session fading index (INV-OFDM-FADING-INDEX-001), and a process-wide serial so the
    // decoder takes each LTS once although the demodulator is rebuilt on every reconfiguration.
    ofdm::fading_index::LtsPowers last_lts_powers;
    uint64_t last_lts_powers_serial = 0;
    static uint64_t nextLtsPowersSerial() {
        static std::atomic<uint64_t> serial{0};
        return serial.fetch_add(1, std::memory_order_relaxed) + 1;
    }
    // This frame's frequency-correlation prior (Wiener), set at its LTS (channel_equalizer_lts.cpp):
    // 1 ms (ITU Good's two 0.5 ms-apart paths, sqrt(3)-equivalent uniform profile) when the LTS reads
    // no Moderate/Poor ripple (FLAT_OR_GOOD / GOOD), the robust 2 ms otherwise (no reading, or a
    // selective channel). <= 0: the robust default.
    float frame_delay_prior_s_ = -1.0f;
    // This frame's Doppler prior from its own pilots (prefillWienerPilots, wiener_smoothing.hpp);
    // <= 0: the robust default.
    float frame_doppler_prior_hz_ = -1.0f;
    // Public channel-quality fading index (getFadingIndex): the LTS single-frame index
    // (channel_equalizer_lts.cpp). updatePilotFadingStats overwrites it with a pilot-magnitude index,
    // and updatePilotFadingIndex restores the LTS value after it: a coherent payload ripples the
    // pilot magnitudes, the payload-independent LTS does not.
    float public_fading_index = 0.0f;
    // RMS delay spread (ms) from the LTS channel impulse response (IFFT of H(f)), per frame.
    // Read only by measureLtsDelaySpread's log; no decision uses it.
    float last_delay_spread_ms = 0.0f;
    // Pilot |H| statistics over the frame for the pilot fading index, per LOGICAL carrier (scattered
    // pilots rotate, so a pilot slot visits a different carrier each symbol; keyed by slot, the band's
    // frequency ripple read as time variation, BUG-PILOT-TEMPORAL-CV-PER-SLOT).
    std::vector<float> pilot_mag_sum_;
    std::vector<float> pilot_mag_sq_sum_;
    std::vector<int> pilot_mag_count_;
    // The 500 Hz steadiness statistic over the frame, per LOGICAL carrier (ofdm/carrier_motion.hpp).
    ofdm::CarrierMotionAccumulator carrier_motion_;
    float pilot_symbol_mean_sum_ = 0.0f;
    float pilot_symbol_mean_sq_sum_ = 0.0f;
    size_t pilot_fading_symbol_count_ = 0;
    mutable float last_pilot_frequency_cv = 0.0f;
    mutable float last_pilot_temporal_cv = 0.0f;
    mutable float last_pilot_temporal_autocov = -1.0f;  // steadiness: normalized lag-1 autocov of |H|
    mutable float last_pilot_symbol_mean_cv = 0.0f;
    // NOTE: the Doppler-coherence (Good/Moderate) estimator is hosted in the StreamingDecoder,
    // NOT here — burst transport rebuilds this demodulator every group, which would wipe the
    // pool. The decoder feeds it one per-frame |H|^2 snapshot from getLastLTSChannelMagnitude().
    // See docs/CHANNEL_DISCRIMINATOR_DESIGN_2026_06_15.md.

    // Wiener correlation-model override. When the decoder has a confident Good Doppler-coherence
    // verdict it pushes 0.1 Hz / 1 ms here (less forgetting; ADAPTIVITY_AUDIT Case #2).
    // override_active_ false => each frame's own priors (frame_doppler_prior_hz_,
    // frame_delay_prior_s_), else the ROBUST prior (kRobustDopplerHz / kRobustDelaySpreadS: ITU
    // Poor, 1 Hz / 2 ms).
    bool wiener_params_override_active_ = false;
    float wiener_doppler_hz_override_ = 0.5f;
    float wiener_delay_spread_s_override_ = 1.0e-3f;

    // The air block in bits: 648, the unit a frame's air bits are counted in (cw x 648, turbo data
    // and LDPC control alike; never changed). getSoftBits hands soft bits out in blocks of it and
    // processPresynced reports ready from one block.
    size_t air_block_bits = 648;

    // Output data
    std::vector<float> soft_bits;

    // Constellation display (latest equalized symbols)
    std::vector<Complex> constellation_symbols;
    mutable std::mutex constellation_mutex;
    // Modulation of the symbols currently in constellation_symbols. The buffer is
    // reset whenever the modulation changes so the GUI never overlays, e.g., a
    // 16QAM data frame and a QPSK control/ACK frame into one smeared cloud.
    Modulation constellation_mod_ = Modulation::QPSK;
    // Air-bit span of the current OFDM frame, for the display and the cells that carry code
    // (cellCarriesCode). The modulator pads the last OFDM symbol with zero carriers when the
    // frame's cw x 648 air bits do not fill the final symbol; those carriers are not data and
    // must not be rendered as constellation points. Decode still receives the unchanged soft
    // bits and ignores the incomplete trailing chunk as before.
    size_t constellation_air_bit_index_ = 0;
    size_t constellation_valid_air_bits_ = static_cast<size_t>(-1);
    size_t constellation_capacity_air_bits_ = 0;

    // The LTS reference: one cell per LOGICAL carrier, pilot positions included (lts_sequence.hpp,
    // INV-OFDM-LTS-CREST-001; must match the modulator)
    std::vector<Complex> lts_cells;

    // Pre-computed interpolation lookup
    struct InterpInfo {
        int fft_idx;
        int lower_pilot;
        int upper_pilot;
        float alpha;
    };
    std::vector<InterpInfo> interp_table;

    // All carrier FFT indices in logical order (for DFT interpolation)
    // Indices 0..N_carriers-1, mapping logical carrier to FFT bin
    std::vector<int> all_carrier_fft_indices;
    // Which logical indices are pilots (bitmask-style: pilot_logical_indices[i] = true)
    std::vector<bool> is_pilot_logical;

    // Frequency offset estimation and correction
    float freq_offset_hz = 0.0f;
    bool cfo_preset = false;  // True once setFrequencyOffset* set the CFO (every OFDMChirpWaveform frame)
    // Prior sigma (Hz) of the CFO this frame starts from (lts_cfo_update.hpp): 0 = certified
    // by a decoded frame (no LTS frame correction), +inf = no information (LTS takes over),
    // otherwise the uncertified dual-chirp phantom sigma. Set per frame by the decoder.
    double cfo_prior_sigma_hz = std::numeric_limits<double>::infinity();
    // The last LTS pair's CFO-step hypothesis: the TOTAL CFO it read (the CFO the frame ran at
    // plus lts_cfo::stepHypothesisHz); NaN when none. The decoder demodulates a frame that failed
    // its CRC once more at it.
    double last_lts_step_cfo_hz = std::numeric_limits<double>::quiet_NaN();
    // Cumulative CPE phase per data symbol since this frame's LTS (cpe_cfo.hpp): the frame-level
    // residual CFO measurement. Cleared with the LTS residual at each frame's LTS estimate.
    std::vector<float> cpe_trajectory;
    std::vector<Complex> cpe_lts_reference;  // full-band LTS channel estimate of this frame
    // The previous data symbol's pilot LS channel estimates by pilot slot (complex H, not phases:
    // the name is historical), and the logical carriers they were on. Only the temporal noise
    // proxy reads them (smoothPilotsAndMeasureTemporalNoise), and it pairs a slot only on the same
    // carrier: with scattered pilots (every coherent OFDM config) it never does.
    std::vector<Complex> prev_pilot_phases;
    std::vector<size_t> prev_pilot_logical_indices;
    float freq_correction_phase = 0.0f;

    // The LTS timing offset in samples, from its phase slope (getLastTimingOffsetSamples)
    float timing_offset_samples = 0.0f;

    // Carrier phase correction: always the identity. Coherent OFDM does no carrier phase recovery
    // (the LTS H carries the channel phase); carrier_phase_initialized only gates a debug log.
    Complex carrier_phase_correction = Complex(1, 0);
    bool carrier_phase_initialized = false;

    // Per-carrier phase slope from timing offset (radians per carrier index)
    // Estimated from LTS, used to de-slope pilot H before complex interpolation
    float lts_phase_slope = 0.0f;

    // Separable 2-D Wiener pilot interpolation.
    // History is keyed by logical carrier so scattered pilots can be combined
    // across time before frequency-domain MMSE interpolation.
    struct WienerPilotHistorySample {
        int64_t symbol_index = 0;
        Complex h = Complex(0, 0);
        float noise_norm = 0.0f;
    };
    std::vector<std::vector<WienerPilotHistorySample>> wiener_pilot_history_;
    std::vector<Complex> wiener_time_estimate_;
    std::vector<float> wiener_time_error_var_;
    std::vector<uint8_t> wiener_time_valid_;
    int64_t wiener_time_symbol_index_ = -999999;

    // Index of the data symbol being demodulated (it selects the symbol's scattered-pilot
    // pattern), frame-relative; reset to 0 with the per-frame state. It is also the Wiener
    // history's time axis: the frame's LTS seeds it at -1 and the history is reset per frame.
    size_t current_data_symbol_index_ = 0;

    // Per-carrier noise variance after equalization
    std::vector<float> carrier_noise_var;

    // Measured total-error LLR noise model (end of equalize(),
    // math in measured_llr_noise.hpp). Running per-pass sums, reset with the
    // other per-frame equalizer state (ofdm_stream_processor.cpp):
    //   residual: received-domain decision residual |Y_k - H_k * xhat_k|^2
    //   u       : standardized residual (cell residual / its expected variance)
    double measured_residual_sum_ = 0.0;
    double measured_residual_cells_ = 0.0;
    double measured_u_sum_ = 0.0;
    double measured_u2_sum_ = 0.0;
    double measured_u_cells_ = 0.0;
    std::vector<float> measured_cell_r2_;  // this symbol's residual per data carrier (-1 = n/a)
    void resetMeasuredResidual() {
        measured_residual_sum_ = 0.0;
        measured_residual_cells_ = 0.0;
        measured_u_sum_ = 0.0;
        measured_u2_sum_ = 0.0;
        measured_u_cells_ = 0.0;
    }

    // RX-local hard-erasure decisions for the current data symbol.
    // Set by equalize() from gamma_k = |H_k|^2 / sigma^2, consumed by
    // demodulateSymbol() to write exact zero LLRs.
    bool rx_carrier_erasure_enabled_ = false;
    std::vector<uint8_t> carrier_erasure_flags_;

    // Per-carrier adaptive LLR scaling: track |equalized| stability over symbols
    // Stable carriers keep full LLR confidence; fading carriers get inflated noise
    std::vector<float> carrier_eq_mag_ema_;   // EMA of |equalized[i]| per carrier
    std::vector<float> carrier_eq_mag_var_;   // EMA of (|eq| - ema)² per carrier

    // ==========================================================================
    // CONSTRUCTOR
    // ==========================================================================
    Impl(const ModemConfig& cfg);

    // ==========================================================================
    // INITIALIZATION (ofdm_demodulator_setup.cpp)
    // ==========================================================================
    void setupCarriers();
    void activateCarrierPattern(size_t symbol_index);
    void generateSequences();
    void buildInterpTable();

    // ==========================================================================
    // TRAINING CFO (ofdm_sync.cpp) - processPresynced() without a preset CFO (no production
    // caller: OFDMChirpWaveform always presets one)
    // ==========================================================================
    float estimateCFOFromTraining(const float* samples, size_t num_symbols, float coarse_cfo_hz = 0.0f);

    // ==========================================================================
    // CHANNEL ESTIMATION & EQUALIZATION (channel_equalizer_baseband/_lts/_pilot/_equalize.cpp)
    // ==========================================================================
    const std::vector<Complex>& toBaseband(SampleSpan samples);
    const std::vector<Complex>& extractSymbol(const std::vector<Complex>& baseband, size_t offset);
    // Removes the real input's mirror image from a symbol FFT (channel_equalizer_baseband.cpp,
    // BUG-OFDM-RX-MIRROR-IMAGE): its leak into the carriers is a known function of their values.
    void cancelMirrorImage(std::vector<Complex>& freq, Complex phasor_at_start);
    // toBaseband's mix-down: the phasor applied to each sample of baseband_scratch, and its frequency.
    std::vector<Complex> baseband_phasor_;
    double baseband_mix_hz_ = 0.0;
    // cancelMirrorImage's state: the carriers' signed bins, and for the mix-down nu it was computed
    // at, G = (I - Km conj(Km))^-1 and G Km (row-major, nc x nc), plus scratch.
    std::vector<int> mirror_bins_;
    double mirror_nu_ = 0.0;
    bool mirror_active_ = false;
    std::vector<Complex> mirror_g_, mirror_gk_, mirror_b_;
    void updateChannelEstimate(const std::vector<Complex>& freq_domain);
    void estimateChannelFromLTS(const float* training_samples, size_t num_symbols);
    void updateLastSNREstimate(float signal_power, float noise_power, size_t carriers);
    // The LTS meter's per-carrier -> in-band conversion for this geometry (cached on it).
    double ltsMeterInBandGainDb() const;
    // Each data carrier's reference-filter power response |H_ref(f_c)|^2, in data_carrier_indices
    // order: the meter's signal is the response-weighted mean of the carriers' powers.
    const std::vector<float>& ltsMeterDataCarrierWeights() const;
    mutable std::vector<float> lts_meter_weights_;
    mutable uint32_t lts_meter_weights_key_fft_ = 0;
    mutable uint32_t lts_meter_weights_key_fc_ = 0;
    mutable std::vector<int> lts_meter_weights_key_idx_;
    mutable double lts_meter_gain_db_ = 0.0;
    mutable uint32_t lts_meter_gain_key_fft_ = 0;
    mutable uint32_t lts_meter_gain_key_nc_ = 0;
    mutable uint32_t lts_meter_gain_key_fc_ = 0;
    void resetPilotFadingStats();
    void updatePilotFadingStats(const std::vector<Complex>& h_ls_all);
    float computePilotFadingIndexFromStats() const;
    void resetWienerPilotHistory();
    // Two-sided Wiener smoothing (wiener_smoothing.hpp): before a frame's data symbols are equalized, put
    // EVERY pilot of the frame into the Wiener history, so each cell's time estimate draws on pilots
    // on both sides of it (interpolation) instead of the past ones only (prediction). A frame is
    // decoded only once it is whole, so the future pilots are already in hand.
    void prefillWienerPilots(const float* data, size_t n_symbols);
    void seedWienerPilotHistoryFromCurrentChannel(int64_t symbol_index);
    void addWienerPilotObservation(size_t logical_carrier,
                                   int64_t symbol_index,
                                   Complex h,
                                   float noise_norm);
    // Signed FFT bin k of a logical carrier (the LTS timing ramp is lts_phase_slope * k).
    int signedBinForLogicalCarrier(size_t logical_carrier) const;
    Complex estimateWienerChannel(size_t logical_carrier,
                                  int64_t symbol_index,
                                  float noise_norm,
                                  Complex fallback,
                                  float* out_error_var);
    Complex hardDecision(Complex sym, Modulation mod) const;
    const std::vector<Complex>& equalize(const std::vector<Complex>& freq_domain, Modulation mod);
    const std::vector<Complex>& equalize(const std::vector<Complex>& freq_domain);

    // Stages of estimateChannelFromLTS (channel_equalizer_lts.cpp). LtsTraining holds the
    // training symbols and their per-symbol LS estimates; defined in that file.
    struct LtsTraining;
    size_t accumulateLtsSymbols(LtsTraining& lts, bool log_first_symbol);
    void estimateLtsResidualCfo(LtsTraining& lts);
    void estimateLtsTimingPhaseSlope();
    void captureGenieTrueHFromLts();
    void estimateLtsSignalAndNoise(const LtsTraining& lts);
    void logLtsSymbolPhases(const LtsTraining& lts) const;
    void measureLtsFrequencySelectivity(const LtsTraining& lts);
    void measureLtsFadingIndex(const LtsTraining& lts);
    void measureLtsDelaySpread(const LtsTraining& lts);

    // Stages of updateChannelEstimate (channel_equalizer_pilot.cpp).
    void recordFrameCpeTrajectory(const std::vector<Complex>& h_ls_all);
    void applyPilotCommonPhaseCorrection(const std::vector<Complex>& h_ls_all);
    void logFirstDataSymbolPilots(const std::vector<Complex>& freq_domain,
                                  const std::vector<Complex>& h_ls_all,
                                  Complex h_sum) const;
    void updatePilotFadingIndex(const std::vector<Complex>& h_ls_all);
    void smoothPilotsAndMeasureTemporalNoise(const std::vector<Complex>& h_ls_all,
                                             float alpha, float signal_power,
                                             float& noise_power_sum, size_t& noise_count);
    void interpolateDataCarrierChannel(float wiener_noise_norm);
    void injectGenieTrueH();
    void updatePilotSnrEstimate(float signal_power, float noise_power_sum, size_t noise_count);

    // Stages of equalize (channel_equalizer_equalize.cpp).
    void traceEqualizeCall(Modulation mod) const;
    void applyGenieDataAidedChannel(const std::vector<Complex>& freq_domain);
    void mmseEqualizeDataCarriers(const std::vector<Complex>& freq_domain);
    void accumulateDecisionDirectedEvm(Modulation mod);
    bool cellCarriesCode(size_t data_cell, Modulation mod) const;
    void applyMeasuredLlrNoise(const std::vector<Complex>& freq_domain, Modulation mod);

    // ==========================================================================
    // DEMODULATION (ofdm_symbol_demap.cpp)
    // ==========================================================================
    void demodulateSymbol(const std::vector<Complex>& equalized, Modulation mod);
    // Append symbols to the constellation buffer, resetting it (and recording the
    // new modulation) whenever `mod` differs from the last batch — keeps the GUI
    // constellation homogeneous per modulation instead of a mixed cloud.
    void appendConstellationSymbols(const std::vector<Complex>& update, Modulation mod);
};

} // namespace ultra
