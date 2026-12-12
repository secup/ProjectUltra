#pragma once

// multi_carrier_dpsk_demodulator.hpp - the MC-DPSK / M-FSK demodulator (large bodies in the .cpp).

#include "multi_carrier_dpsk_config.hpp"
#include "ultra/physical_snr.hpp"
#include "ultra/types.hpp"
#include "sync/chirp_sync.hpp"
#include <cstdlib>
#include <vector>
#include <complex>
#include <cmath>
#include <algorithm>
#include <limits>

namespace ultra {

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
        , state_(State::IDLE)
        , cfo_hz_(0.0f)
    {
        training_samples_ = cfg.training_symbols * cfg.samples_per_symbol;
        ref_samples_ = cfg.samples_per_symbol;
    }

    // Process incoming samples (like OFDM demodulator)
    // Returns true when a frame is ready (soft bits available)
    bool process(SampleSpan samples);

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
    // rel_sd: the reference's relative sampling error (in_band::meanPowerRelativeSd over the outputs
    // it was read on), which the physical readings' standard deviations carry.
    void setNoiseReferenceRMS(float rms, double rel_sd = 0.0) {
        noise_ref_rms_ = rms;
        noise_ref_rel_sd_ = rel_sd;
    }
    float noiseReferenceRMS() const { return noise_ref_rms_; }
    double noiseReferenceRelSd() const { return noise_ref_rel_sd_; }
    // The last frame's physical SNR over each of its spans (ultra/physical_snr.hpp): the training
    // (none on a burst continuation) and the payload. Which one speaks for the frame is the
    // decoder's rule (StreamingDecoder::populateDecodeMetrics).
    const PhysicalSnr& physicalSnr(PhysicalSpan span) const {
        return span == PhysicalSpan::Training ? physical_training_ : physical_payload_;
    }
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
    // The last DPSK frame's per-carrier LLR factors (INV-MCDPSK-CARRIER-LLR-001): each carrier's
    // scale over the frame's, 1 for every carrier on a flat channel.
    const std::vector<float>& lastCarrierFactors() const { return last_carrier_factors_; }
    // Samples from the start of a frame span (training) to its first data symbol.
    size_t preambleSamples() const { return training_samples_ + ref_samples_; }

    // Set CFO (from external estimation like dual chirp)
    void setCFO(float cfo_hz) { cfo_hz_ = cfo_hz; }

    // What a data-only burst continuation carries from the block before it: the differential
    // reference per carrier and the CFO mix's frequency and phase at the next sample. Saved before a
    // block, it lets the block be demodulated again from the same point at another CFO (a CFO-step
    // hypothesis, INV-CFO-007); the mix stays phase-continuous, only its slope changes there.
    struct ContinuationState {
        std::vector<Complex> prev_symbols;
        double next_phase = 0.0;
        float cfo_hz = 0.0f;
        bool reference_silent = false;  // the block before ended in digital silence
    };
    ContinuationState continuationState() const {
        return ContinuationState{prev_symbols_, corr_next_phase_, corr_cfo_hz_, reference_silent_};
    }
    void restoreContinuation(const ContinuationState& s, float cfo_hz) {
        prev_symbols_ = s.prev_symbols;
        reference_silent_ = s.reference_silent;
        corr_next_phase_ = s.next_phase;
        corr_cfo_hz_ = cfo_hz;
        cfo_hz_ = cfo_hz;
    }

    // Set chirp detected externally (bypass internal chirp detection)
    // Call this when using external detectSync() and passing training+ref+data samples
    // (not data-only - the demodulator needs training and ref for CFO refinement and reference)
    void setChirpDetected(float cfo_hz = 0.0f) {
        cfo_hz_ = cfo_hz;
        state_ = State::GOT_CHIRP;
        sample_buffer_.clear();  // Clear any stale samples
    }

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
    float getFrequencyFadingIndex() const;

    // Get temporal fading index only (Doppler-related magnitude variation over time)
    float getTemporalFadingIndex() const { return temporal_fading_index_; }

    // The temporal term's significance (INV-MCDPSK-TEMPORAL-Z-001): the frame's lagged power products
    // over their own standard error (see lagZ). ~N(0, 1) on a non-fading channel at any SNR, filter,
    // frame length or modulation; NaN when unmeasured.
    float getTemporalFadingZ() const { return temporal_fading_z_; }
    // What this frame's z would read on the design fading channel (ITU-R F.1487 Good: two equal
    // Rayleigh paths 0.5 ms apart, 2 sigma = 0.1 Hz Doppler), and its spread over the channel's
    // realisations: a parametric bootstrap of THIS frame's cells through 200 fixed draws (cached per
    // symbol count and period; the draws' own error ~5 % is common to a session). The channel class's
    // AWGN side (fading_cfar::classify) rules fading out only below this reading's 0.13 % point.
    // NaN: unmeasured.
    float getTemporalFadingZDesign() const { return temporal_fading_z_design_; }
    float getTemporalFadingZDesignSd() const { return temporal_fading_z_design_sd_; }
    // The draws' skewness (third standardised moment): a Rayleigh frame can sit on a near-steady
    // stretch, so z's lower tail is heavy (Good: -0.8 to -1.35); the class's AWGN bound moves by it
    // (Cornish-Fisher) - without it 2 % of Good frames fell 3 sd below their design mean.
    float getTemporalFadingZDesignSkew() const { return temporal_fading_z_design_skew_; }

    // Reset state
    void reset();

    const MultiCarrierDPSKConfig& getConfig() const { return config_; }

    // --- Training / reference stages (processGotChirp runs them; tests call setReference directly) ---

    void processTraining(SampleSpan training);

    void setReference(SampleSpan ref_symbol);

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
        // Each tone's own levels (INV-MFSK-TONE-LLR-001; empty: every tone at the frame's): a
        // receive filter narrower than the tone band, a notch or a transmitter's cut leaves the tones
        // unlike. tone_g[m] scales the symbol's noise, tone_a2[m] is the tone's signal energy.
        std::vector<double> tone_g;
        std::vector<double> tone_a2;
        // Per symbol, 1 where the receiver heard digital silence (INV-RX-SILENCE-001: its own
        // key-down): no evidence, E and mag 0 there. Empty: every symbol heard.
        std::vector<uint8_t> silent;
        bool silentAt(size_t s) const { return s < silent.size() && silent[s] != 0; }
        double noiseAt(size_t s) const { return s < s2_sym.size() ? s2_sym[s] : s2; }
        double noiseAt(size_t s, size_t m) const {
            return noiseAt(s) * (m < tone_g.size() ? tone_g[m] : 1.0);
        }
        double toneA2(size_t m) const { return m < tone_a2.size() ? tone_a2[m] : a2; }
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
        const std::vector<const std::vector<uint8_t>*>* tone_masks = nullptr);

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
    //
    // Digital silence (INV-RX-SILENCE-001): a symbol time the receiver heard as digital silence (its
    // own key-down: a keyed receiver is fed zeros, INV-RX-KEYED-001) carries no evidence. Its bits
    // come out as erasures (LLR 0), and a trailing run of them is cut before demodulation, so no
    // noise, amplitude, fading or SNR statistic reads it; the observation marks it (silent). Before
    // 2026-12-12 silence read as maximally confident coin flips (|LLR| 20) and a frame cut 15 % short
    // by the receiver's own key-down decoded 0 of 40 times on DBPSK/DQPSK (40 of 40 as erasures).
    std::vector<float> demodulateMfskSoft(SampleSpan data);

    // demodulateMfskSoft for M-FSK; DBPSK/DQPSK otherwise, with the same digital-silence rule. A
    // differential symbol whose reference symbol was silent (in this span, at the end of the span
    // before it, or the reference symbol itself) is an erasure too.
    std::vector<float> demodulateSoft(SampleSpan data);

    std::vector<float> demodulateDataOnly(SampleSpan data);

    // PHYSICAL SNR of a burst continuation frame: the same payload-referenced power ratio as the
    // training span's (handoff §2 option (a): the data section carries the training's power, every
    // carrier at unit amplitude), over this frame's own data span against the burst-time noise
    // reference. A continuation has no training span; keeping the first frame's latch would
    // re-publish one ~85 ms snapshot for every frame of a burst, so the follow pick would count one
    // fade state several times and the decoder's distribution ring would hold duplicates.
    // Per-frame semantics: a frame that cannot measure publishes nothing.
    void updateDataSpanPhysicalSNR(SampleSpan data);

private:
    MfskObservation last_mfsk_observation_;  // the last demodulateMfskSoft frame (joint combining)
    // Process in GOT_CHIRP state - wait for complete frame
    bool processGotChirp();

    void updateTrainingSNREstimate(SampleSpan training);

    // demodulateSoft's DPSK steps, in the order it runs them.
    struct DpskFrame;  // one frame's per-symbol observations and fitted residual rotation
    void demodulateDifferentialPhases(SampleSpan data, DpskFrame& f);
    bool fitClockOffsetRotation(DpskFrame& f) const;
    bool trackCommonPhaseJitter(DpskFrame& f) const;
    void remeasureCorrectedPhaseNoise(DpskFrame& f) const;
    std::vector<float> computeSoftBits(const DpskFrame& f, bool corrected, float untracked_noise_sum,
                                       int untracked_noise_count);
    int excludeTrailingSilence(DpskFrame& f);
    void updateFadingIndices(const DpskFrame& f, int valid_symbols);

    // Data-aided fade-averaged SNR over the demodulated DATA span (#58 /
    // BUG-CONNECT-SNR-VARIANCE). updateTrainingSNREstimate above measures ONLY
    // the ~170 ms training preamble = ONE fade state (Tc ~ 4.2 s on Good), so
    // connect-time snapshots spread ~10 dB pick-to-pick on a fading rig. A
    // CONNECT frame spans seconds (> Tc), so a per-symbol estimate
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
    //     SNR_inband = rho * num_carriers * symbol_rate / B (B = in_band::noiseBandwidthHz, same 50-2950 Hz
    //     passband convention as updateTrainingSNREstimate / the AWGN truth).
    // Hard-decision bias: see tests/test_mcdpsk_snr_calibration.cpp.
    void updateDataAidedSNREstimate(const std::vector<float>& cached_phases,
                                    const std::vector<float>& theta_c,
                                    const std::vector<float>& psi_per_sym,
                                    int valid_symbols);

    // ── The noise the decoder sees (INV-MCDPSK-NOISE-BINS-001) ──
    // The 8 DPSK carriers occupy 8 of the ~60 symbol-rate bins of the band; the bins between them
    // hold only noise. One bin sits m symbol-rate bins above each carrier (and one m below the
    // lowest): an integer number of bins from that carrier, where a Hann window's spectrum is zero
    // (orthogonal over a symbol), and at least kNoiseBinMinOffsetBins from the next one (Hann
    // sidelobes -49 dB at 3.1 bins). Their power, symbol by symbol, is the noise every cell of that
    // symbol carries - an atmospheric crash included, at its real power - with no decision in it.
    // Measuring the noise anywhere else misses what the decoder sees: the inter-chirp gap is one
    // ~60 ms snapshot (on an 80 m QRN recording at a true 0 dB it reads the CONNECT 5-8 dB high),
    // and the median of the decided-step residuals is the noise BETWEEN crashes, so the crashes'
    // power fluctuation reads as fading (0.26-0.39, a Good class at 0 dB: the connect pick then
    // lifts the reading 6.6 dB into OFDM).
    static constexpr double kNoiseBinMinOffsetBins = 2.0;  // the Hann main lobe's half width
    struct NoiseBinPlan {
        bool valid = false;
        std::vector<double> freqs_hz;
        std::vector<double> window;
        double window_sum = 1.0;
        double rect_equiv = 1.0;  // |X|^2 x this = noise power on the carrier correlator's scale
    };

    const NoiseBinPlan& noiseBinPlan();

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

    static NoiseLevelProfile noiseLevelProfile(const std::vector<double>& n, size_t count, double r);

    // INV-MCDPSK-TEMPORAL-MEASURED-001: a carrier's signal power estimate a2 = mean(P) - noise is
    // MEASURED when it clears zero by kSignalMeasuredSigmas standard errors of the K-symbol mean
    // under no signal (the noise's own power variance v0, NoiseLevelProfile::noiseVarianceOfPower at
    // a2 = 0): a2 > 3 sqrt(v0 / K). One-sided Gaussian false-pass 0.13 %, the same 3-sigma rule as
    // the LTS significance tests. Below it the carrier's temporal CV, 0.5 sqrt(fade_var) / a2, has a
    // pole at a2 = 0 and is not a reading; a frame with no measured carrier reports NaN (unmeasured).
    static constexpr double kSignalMeasuredSigmas = 3.0;

    // INV-MCDPSK-TEMPORAL-Z-001: the temporal term's significance from LAGGED products. Each cell's
    // power deviation d (from its carrier's or tone's mean, its noise level's drift removed) times its
    // group's next cell at least kZLag symbols later: a fade is smooth over seconds (Good's coherence
    // ~3 s), so it correlates them; noise, QRN crashes and the TX's peak control / clipping are white
    // in time (the TX scales whole symbols to 0.6-0.7: a variance test read z 114 at 30 dB AWGN), so
    // they do not. Products of one time step sum over carriers before squaring (the TX's common-mode
    // clip gain stays inside a term); z = (sum + centering) / sqrt(sum of squared terms), self-
    // normalised, ~N(0, 1) with no noise model; saturates near sqrt(#terms) on a strong fade.
    // centering: deviations from a group's own mean of n cells correlate -sigma^2 / n per pair, so each
    // pair adds SS_g / (n (n - 1)) (16-FSK's ~10 cells per tone read z -1.6 without it).
    // Known gap: a radio's ALC releases over 100 ms - seconds, a smooth amplitude this reads as fading.
    struct ZCell {
        size_t sym;    // symbol index in the frame
        double p;      // the cell's power
        double noise;  // its noise level (mean noise power)
    };
    struct ZGroup {     // a carrier's cells (DPSK) or a tone's decided cells (16-FSK)
        double freq_hz = 0.0;
        std::vector<ZCell> cells;  // in symbol order
    };
    // Each cell paired with its group's next cell at least kZLag symbols later; products keyed by the
    // earlier cell's symbol (a time step's products over carriers sum before squaring).
    static float lagZ(const std::vector<ZGroup>& groups, size_t nsym);
    // select_edge: the groups hold only cells a confidence test kept (16-FSK: posterior >= 0.9), the
    // lowest kept cell's signal-to-noise (P - noise) / noise; a faded cell below it would not have been
    // kept, so the design bootstrap drops it too (a fade removes its own deepest cells). NaN: every
    // cell is kept whatever its level (DPSK). PROTOTYPE: replaced by z over every cell of a CRC-passed
    // frame with its known tones (the decoder's known-symbol seam); Good 16-FSK DATA R1/4 -8 dB false
    // AWGN 2/10 -> 0 with it.
    void setTemporalZ(const std::vector<ZGroup>& groups, size_t nsym,
                      double select_edge = std::numeric_limits<double>::quiet_NaN());
    // Cells paired at least this many symbols apart: a symbol's power carries its predecessor's
    // transition (16-FSK repeated tones alternate +-2-3 % at 30 dB AWGN: adjacent pairs read z -3),
    // so only cells two symbols apart are independent under no fading. Good's coherence is seconds.
    static constexpr size_t kZLag = 2;

    static bool signalMeasured(double a2, double noise_power_var, size_t K) {
        return K > 0 && a2 > kSignalMeasuredSigmas * std::sqrt(noise_power_var / static_cast<double>(K));
    }

    // A 16-FSK frame's per-symbol noise: of the M tones one carries the signal, so the r-th smallest
    // of the other n = M - 1 (r = ceil(n/2), their median) is order statistic r of n exponentials:
    // mean s sum_{i<r} 1/(n-i), variance s^2 sum_{i<r} 1/(n-i)^2 (Renyi). Divided by that mean it
    // is unbiased, relative variance sum 1/(n-i)^2 / (sum 1/(n-i))^2 (0.132 for M = 16, ~7.6
    // effective bins); the median ignores the signal tone when a weak symbol's strongest tone is noise.
    // The heard spans' demodulations (demodulateMfskSoft / demodulateSoft without the silence rule).
    std::vector<float> demodulateMfskSpan(SampleSpan data);
    std::vector<float> demodulateDpskSpan(SampleSpan data);
    static NoiseLevelProfile mfskNoiseProfile(const std::vector<double>& E, size_t nsym, size_t m_sz);

    // demodulateMfskSoft's steps, in the order it runs them.
    struct MfskFrame;  // one frame's tone correlations, noise and signal levels, EM state
    void correlateMfskTones(SampleSpan data, MfskFrame& f) const;
    static void estimateMfskNoiseAndSignal(MfskFrame& f);
    static void estimateMfskToneLevels(MfskFrame& f);
    // The amplitude EM's per-tone cell weights and its prior's weight (INV-MFSK-TONE-LLR-001).
    struct MfskToneWeights {
        std::vector<double> c;  // a cell of tone m: weight c[m] on its excess energy
        double prior = 0.0;     // one typical cell at the tone's own level
    };
    static MfskToneWeights mfskToneWeights(const std::vector<double>& tone_g,
                                           const std::vector<double>& tone_a2, double s2, double a2,
                                           size_t m_sz);
    void publishMfskObservation(const MfskFrame& f);
    static void estimateMfskToneAmplitudes(MfskFrame& f);
    static std::vector<float> computeMfskSoftBits(MfskFrame& f, int bps);
    void updateMfskFadingIndices(const MfskFrame& f);
    void updateMfskDataAidedSNR(const MfskFrame& f);

    // The DPSK frame's per-symbol noise from its bins: n_k = the mean of the nc + 1 bins at symbol k,
    // relative variance sum B_j^2 / (sum B_j)^2 for bins of mean powers B_j (independent exponentials;
    // = 1/(nc+1) on white noise). The bins' frame means B_j give the band's fixed shape.
    NoiseLevelProfile dpskNoiseProfile(const std::vector<double>& bins, size_t n_bins, int num_symbols,
                                       int count, std::vector<double>* bin_mean_out) const;

    // Per-symbol LLR weights: w_k = 2 s_mean / (s^_k + s^_{k-1}), the inverse of the differential
    // observation's noise (symbols k and k-1) relative to the frame mean. Empty without noise bins.
    std::vector<double> noiseLevelWeights(const std::vector<double>& bins, size_t n_bins,
                                          int num_symbols) const;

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
                              const std::vector<float>& carrier_mag_sum);

    // Demodulate one symbol period for one carrier. The samples still carry the dial offset:
    // it is removed here, in the mix (see corr_cfo_hz_)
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

    // State machine
    State state_;
    Samples sample_buffer_;
    std::vector<float> soft_bits_;
    float cfo_hz_;
    // CFO removed inside demodulateOneSymbol: value, the sample that carries phase
    // corr_origin_phase_, and the phase at the first sample after the last consumed block.
    float corr_cfo_hz_ = 0.0f;
    std::vector<float> untracked_soft_bits_;
    const float* corr_origin_ = nullptr;
    double corr_origin_phase_ = 0.0;
    double corr_next_phase_ = 0.0;
    // The differential reference (prev_symbols_) was digital silence: the next symbol is an erasure
    // (INV-RX-SILENCE-001).
    bool reference_silent_ = false;

    // Per-carrier signal magnitudes (for fading detection)
    std::vector<float> carrier_magnitudes_;

    // Temporal fading index (Doppler-related magnitude variation over symbols)
    float temporal_fading_index_ = 0.0f;
    float temporal_fading_z_ = std::numeric_limits<float>::quiet_NaN();
    float temporal_fading_z_design_ = std::numeric_limits<float>::quiet_NaN();
    float temporal_fading_z_design_sd_ = std::numeric_limits<float>::quiet_NaN();
    float temporal_fading_z_design_skew_ = std::numeric_limits<float>::quiet_NaN();
    bool last_snr_valid_ = false;
    float last_snr_db_ = 0.0f;
    float noise_ref_rms_ = 0.0f;         // burst-time N (set per frame by the decoder)
    double noise_ref_rel_sd_ = 0.0;      // its relative sampling error
    PhysicalSnr physical_training_{};  // this frame's training span (none on a continuation)
    PhysicalSnr physical_payload_{};   // this frame's data span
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
    std::vector<float> last_carrier_factors_;

    // Precomputed sizes
    size_t training_samples_;
    size_t ref_samples_;
};

} // namespace ultra
