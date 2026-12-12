#pragma once

// ChirpSync - Linear FM chirp for robust HF presence detection
//
// Why chirp instead of Barker-13:
// - Spreads energy across entire bandwidth (300-2700 Hz)
// - Frequency-selective fades only affect part of the chirp
// - Matched filter integrates across time-frequency for robust detection
// - Proven technique used by industry-leading commercial HF modems
//
// Design:
// - An up-chirp f_start -> f_end, then a down-chirp f_end -> f_start, each followed by a gap:
//   [up][gap][down][gap] (wideband 300 -> 2700 Hz in 500 ms with 100 ms gaps: 1.2 s; the 500 Hz
//   plan's chirps: include/ultra/band_plan.hpp)
// - Detection via FFT-based matched filter correlation

#include "ultra/band_plan.hpp"
#include "ultra/types.hpp"
#include "ultra/dsp.hpp"
#include "ultra/logging.hpp"
#include "sync/cfo_acquisition.hpp"
#include <atomic>
#include <vector>
#include <algorithm>
#include <cmath>
#include <complex>
#include <memory>
#include <mutex>

namespace ultra {
namespace sync {

struct ChirpConfig {
    float sample_rate = 48000.0f;
    float f_start = band_plan::kWideChirp.low_hz;      // Start frequency (Hz)
    float f_end = band_plan::kWideChirp.high_hz;       // End frequency (Hz)
    float duration_ms = band_plan::kWideChirpDurationMs;  // Chirp duration (ms)
    float gap_ms = 100.0f;       // Gap between up and down chirps (ms)
    // Raised-cosine ramp at each end of every chirp (ms; 0 = hard gating). A hard on/off at full
    // amplitude is a broadband click in any spectrogram row that contains it: -25..-29 dB of
    // splatter beyond +-300 Hz of the chirp in a 2048-sample waterfall row, the full-width
    // lines on the waterfall. 10 ms takes that to -51 dB for 0.11 dB of chirp energy (5 ms -49,
    // 2 ms does nothing: under one cycle at 300 Hz); the ramp's main lobe (2/ramp = 200 Hz)
    // stays inside the band that row is judged on. The matched-filter templates carry the same
    // envelope, so detection stays matched.
    float edge_ramp_ms = 10.0f;
    float amplitude = 0.5f;      // Output amplitude
    float tx_cfo_hz = 0.0f;      // TX simulation: frequency offset in Hz
};

class ChirpSync {
public:
    explicit ChirpSync(const ChirpConfig& config = ChirpConfig())
        : config_(config)
    {
        generateTemplate();
    }

    // Generate the chirp sequence for transmission:
    //   [UP-CHIRP: 300→2700 Hz] [GAP] [DOWN-CHIRP: 2700→300 Hz] [GAP]
    // The pair separates CFO from timing (an up-chirp alone couples them).
    Samples generate() const {
        size_t chirp_samples = getChirpSamples();
        size_t gap_samples = static_cast<size_t>(config_.sample_rate * config_.gap_ms / 1000.0f);

        Samples output(getTotalSamples(), 0.0f);

        float T = config_.duration_ms / 1000.0f;
        float k = (config_.f_end - config_.f_start) / T;  // Chirp rate (Hz/s), 4800 wideband

        // Apply CFO offset (for testing - simulates radio frequency error)
        float cfo = config_.tx_cfo_hz;
        if (std::abs(cfo) > 0.001f) {
            LOG_SYNC(INFO, "ChirpSync: Generating chirp with CFO=%.1f Hz (f_start=%.0f+%.0f, f_end=%.0f+%.0f)",
                     cfo, config_.f_start, cfo, config_.f_end, cfo);
        }

        // ===== Generate UP-CHIRP (f_start → f_end) =====
        float f_start_up = config_.f_start + cfo;
        for (size_t i = 0; i < chirp_samples; i++) {
            float t = static_cast<float>(i) / config_.sample_rate;
            float phase = 2.0f * M_PI * (f_start_up * t + 0.5f * k * t * t);
            output[i] = config_.amplitude * edgeGain(i, chirp_samples) * std::sin(phase);
        }

        // ===== Generate DOWN-CHIRP (f_end → f_start) =====
        size_t down_start = chirp_samples + gap_samples;
        float f_start_down = config_.f_end + cfo;
        for (size_t i = 0; i < chirp_samples; i++) {
            float t = static_cast<float>(i) / config_.sample_rate;
            // Down-chirp: starts at f_end, decreases by k*t
            float phase = 2.0f * M_PI * (f_start_down * t - 0.5f * k * t * t);
            output[down_start + i] = config_.amplitude * edgeGain(i, chirp_samples) * std::sin(phase);
        }

        return output;
    }

    // ========================================================================
    // DUAL CHIRP CFO ESTIMATION (Radar Technique)
    // ========================================================================
    //
    // Uses up-chirp + down-chirp pair for robust CFO and timing recovery.
    //
    // How it works:
    //   - UP chirp correlation peak shifts by: Δn_up = -CFO × Fs / k
    //   - DOWN chirp correlation peak shifts by: Δn_down = +CFO × Fs / k
    //   - CFO = (Δn_down - Δn_up) / (2 × Fs / k)
    //   - True position = average (shifts cancel out)
    //
    // Returns: true if both chirps detected, false otherwise
    // Out parameters: cfo_hz, up_chirp_start (true position after CFO correction)

    struct DualChirpResult {
        bool success = false;
        float cfo_hz = 0.0f;           // Estimated CFO
        int up_chirp_start = -1;       // True up-chirp start (CFO-corrected)
        int down_chirp_start = -1;     // True down-chirp start (CFO-corrected)
        // Raw strongest UP peak considered by this detector pass.  Unlike
        // up_chirp_start, this is populated even when the matching DOWN chirp is
        // not yet present (or the pair fails the CFO sanity gate).  It lets the
        // chronological wrapper below exclude an incomplete, later anchor and
        // retry the already-complete prefix instead of advancing past it.
        int strongest_up_candidate_start = -1;
        float up_correlation = 0.0f;   // Up-chirp correlation value
        float down_correlation = 0.0f; // Down-chirp correlation value
        float gap_error_samples = 0.0f; // actual_gap - expected_gap, before CFO correction
    };

    // detectDualChirp() deliberately returns the strongest global UP peak,
    // which is useful for an isolated signal but is unsafe when one 2.5 s
    // streaming window contains both:
    //
    //   [weaker complete BURST_HEADER anchor] ... [stronger next-group anchor]
    //
    // If the later DOWN chirp is incomplete, the strongest-only detector reports
    // a miss and the search cursor advances beyond the descriptor.  If it is
    // complete but its announced training start is beyond the copied window, it
    // defers the wrong anchor.  Only in those unusable-strongest cases, peel
    // successively earlier prefixes and recover the first complete, CFO-sane
    // pair whose training start is readable.  A normal usable detection returns
    // immediately with zero extra FFT passes; that both preserves strongest-peak
    // semantics and prevents a marginal earlier false pair outranking it.
    DualChirpResult detectDualChirpWithEarlierRecovery(
        SampleSpan samples, float threshold = 0.15f) const {
        const DualChirpResult strongest_window_result =
            detectDualChirp(samples, threshold);

        const size_t chirp_len = up_chirp_template_.size();
        const size_t gap_samples = static_cast<size_t>(
            config_.sample_rate * config_.gap_ms / 1000.0f);
        const size_t minimum_pair_span = 2 * chirp_len + gap_samples;
        const auto training_start_is_readable =
            [chirp_len, gap_samples](const DualChirpResult& candidate,
                                    size_t readable_samples) {
                if (!candidate.success || candidate.down_chirp_start < 0) {
                    return false;
                }
                const size_t down_start =
                    static_cast<size_t>(candidate.down_chirp_start);
                return down_start <= readable_samples &&
                       chirp_len + gap_samples <= readable_samples - down_start;
            };

        if (training_start_is_readable(strongest_window_result, samples.size())) {
            return strongest_window_result;
        }

        int prefix_end = strongest_window_result.strongest_up_candidate_start;
        // A 120k full-anchor window can physically contain at most a handful of
        // non-overlapping dual chirps.  Keep a hard ceiling anyway so malformed
        // audio cannot turn candidate peeling into unbounded FFT work.
        constexpr int kMaxEarlierCandidatePasses = 4;
        for (int pass = 0;
             pass < kMaxEarlierCandidatePasses &&
             prefix_end >= 0 &&
             static_cast<size_t>(prefix_end) >= minimum_pair_span;
             ++pass) {
            const size_t prefix_size = static_cast<size_t>(prefix_end);
            const DualChirpResult earlier = detectDualChirp(
                samples.first(prefix_size), threshold);
            if (training_start_is_readable(earlier, samples.size())) {
                LOG_SYNC(INFO,
                         "ChirpSync: earlier-anchor recovery accepted "
                         "up=%d before unusable strongest_up=%d (pass=%d)",
                         earlier.up_chirp_start,
                         strongest_window_result.strongest_up_candidate_start,
                         pass + 1);
                return earlier;
            }

            const int next_prefix_end = earlier.strongest_up_candidate_start;
            if (next_prefix_end < 0 || next_prefix_end >= prefix_end) {
                break;
            }
            prefix_end = next_prefix_end;
        }

        // Preserve the strongest-window candidate and diagnostics when no
        // earlier usable pair exists.  A successful-but-future result continues
        // into the decoder's exact-window deferral path; a genuine miss still
        // exposes up_correlation for threshold diagnostics.
        return strongest_window_result;
    }

    DualChirpResult detectDualChirp(SampleSpan samples, float threshold = 0.15f) const {
        DualChirpResult result;

        const size_t chirp_len = up_chirp_template_.size();
        const size_t gap_samples = static_cast<size_t>(config_.sample_rate * config_.gap_ms / 1000.0f);

        if (samples.size() < 2 * chirp_len + gap_samples) {
            LOG_SYNC(DEBUG, "ChirpSync: Not enough samples: %zu < %zu",
                     samples.size(), 2 * chirp_len + gap_samples);
            return result;  // Not enough samples
        }

        // Detect UP chirp using COMPLEX correlation (CFO-tolerant!)
        auto [up_pos, up_corr] = detectChirpTemplateFFT(samples, up_template_fft_, template_energy_,
                                                         threshold);
        result.up_correlation = up_corr;  // Always store for debugging
        if (up_pos < 0) {
            return result;  // Up chirp not found
        }
        result.strongest_up_candidate_start = up_pos;

        // Detect DOWN chirp (search in limited window after UP chirp)
        // Expected down chirp is at: up_pos + chirp_len + gap_samples
        // With ±100 Hz CFO, position shifts by up to ±1000 samples (100 Hz * 10 samples/Hz)
        size_t down_search_start = up_pos + chirp_len / 2;
        size_t expected_down_pos = up_pos + chirp_len + gap_samples;
        // The search window ends at the later of 10000 samples past the expected down-chirp's end
        // and two chirp lengths + 1000 samples (49000 wideband) past its start, within the buffer.
        size_t min_search_len = 2 * chirp_len + 1000;
        size_t down_search_end = std::min(samples.size(),
            std::max(expected_down_pos + 10000 + chirp_len, down_search_start + min_search_len));

        if (down_search_start >= samples.size()) {
            return result;
        }
        // Ensure we have enough samples to search
        if (down_search_end <= down_search_start + chirp_len) {
            down_search_end = std::min(samples.size(), down_search_start + 2 * chirp_len);
        }

        size_t down_search_len = down_search_end - down_search_start;
        SampleSpan down_search(samples.data() + down_search_start, down_search_len);
        // Detect DOWN chirp using COMPLEX correlation (CFO-tolerant!)
        auto [down_pos_rel, down_corr] = detectChirpTemplateFFT(down_search, down_template_fft_,
                                                                 down_template_energy_, threshold);

        if (down_pos_rel < 0) {
            LOG_SYNC(INFO, "ChirpSync: Down chirp NOT found (up was at %d, corr=%.3f)",
                     up_pos, up_corr);
            return result;  // Down chirp not found
        }

        int down_pos = down_pos_rel + static_cast<int>(down_search_start);
        result.down_correlation = down_corr;

        // Calculate CFO from position difference
        // CFO sensitivity: Fs / chirp_rate samples per Hz
        float T = config_.duration_ms / 1000.0f;
        float chirp_rate = (config_.f_end - config_.f_start) / T;
        float cfo_to_samples = config_.sample_rate / chirp_rate;

        // Expected positions without CFO
        // Gap is between end of up-chirp and start of down-chirp
        int expected_gap = static_cast<int>(chirp_len + gap_samples);

        // Actual gap from detected positions
        int actual_gap = down_pos - up_pos;

        // Position errors from expected
        // up_pos should be at true_start, but shifts by -CFO * cfo_to_samples
        // down_pos should be at true_start + chirp_len + gap, but shifts by +CFO * cfo_to_samples
        // So: actual_gap - expected_gap = 2 * CFO * cfo_to_samples
        float gap_error = static_cast<float>(actual_gap - expected_gap);
        result.gap_error_samples = gap_error;
        result.cfo_hz = gap_error / (2.0f * cfo_to_samples);

        LOG_SYNC(INFO, "ChirpSync: Dual chirp: up_pos=%d, down_pos=%d, gap=%d (expected=%d), gap_error=%.1f",
                 up_pos, down_pos, actual_gap, expected_gap, gap_error);
        LOG_SYNC(INFO, "ChirpSync: CFO estimate: %.2f Hz (cfo_to_samples=%.1f, correction=%.1f samples)",
                 result.cfo_hz, cfo_to_samples, result.cfo_hz * cfo_to_samples);

        // Sanity check: an offset beyond the acquisition range of this chirp (cfo_acquisition.hpp:
        // +-100 Hz wideband, +-50 Hz narrowband) is not a pair of this chirp.
        const float MAX_REASONABLE_CFO_HZ =
            cfoAcquisitionRangeHzForChirp(config_.f_start, config_.f_end);
        if (std::abs(result.cfo_hz) > MAX_REASONABLE_CFO_HZ) {
            LOG_SYNC(WARN, "ChirpSync: Rejecting detection: CFO=%.1f Hz exceeds max reasonable (+/-%.0f Hz)",
                     result.cfo_hz, MAX_REASONABLE_CFO_HZ);
            return result;  // success = false
        }


        // Apply position correction for CFO-induced chirp peak shift.
        //
        // The complex correlation is CFO-tolerant in amplitude but the peak
        // position shifts with CFO. The raw shift is approximately:
        //   up_chirp: shifts by -CFO × cfo_to_samples
        //   down_chirp: shifts by +CFO × cfo_to_samples
        // where cfo_to_samples = sample_rate / chirp_rate ≈ 10 samples/Hz (wideband).

        float up_correction = result.cfo_hz * cfo_to_samples;
        float down_correction = -result.cfo_hz * cfo_to_samples;

        result.up_chirp_start = static_cast<int>(std::round(up_pos + up_correction));
        result.down_chirp_start = static_cast<int>(std::round(down_pos + down_correction));

        LOG_SYNC(INFO, "ChirpSync: Position correction: up=%d (raw=%d, corr=%+.0f), down=%d",
                 result.up_chirp_start, up_pos, up_correction, result.down_chirp_start);

        result.success = true;
        return result;
    }

    // Get expected chirp duration in samples
    size_t getChirpSamples() const { return chirpSamplesFor(config_); }

    // One sweep, and the whole dual chirp [up][gap][down][gap] as generate() emits it, for any
    // config (the airtime model prices anchors with these, INV-AIRTIME-001).
    static size_t chirpSamplesFor(const ChirpConfig& c) {
        return static_cast<size_t>(c.sample_rate * c.duration_ms / 1000.0f);
    }
    static size_t totalSamplesFor(const ChirpConfig& c) {
        const size_t gap_samples = static_cast<size_t>(c.sample_rate * c.gap_ms / 1000.0f);
        return 2 * chirpSamplesFor(c) + 2 * gap_samples;
    }
    size_t getTotalSamples() const { return totalSamplesFor(config_); }

    const ChirpConfig& getConfig() const { return config_; }

    // The matched filter's up-chirp template (with its edge ramps): sin and cos, the analytic chirp's
    // imaginary and real parts. The phantom bound is computed from it (sync/chirp_phantom.hpp).
    const Samples& upTemplateSin() const { return up_chirp_template_; }
    const Samples& upTemplateCos() const { return up_chirp_template_cos_; }

private:
    ChirpConfig config_;
    Samples up_chirp_template_;        // Up-chirp sin (f_start → f_end)
    Samples up_chirp_template_cos_;    // Up-chirp cos (for complex correlation)
    Samples down_chirp_template_;      // Down-chirp sin (f_end → f_start)
    Samples down_chirp_template_cos_;  // Down-chirp cos (for complex correlation)
    float template_energy_ = 0.0f;
    float down_template_energy_ = 0.0f;

    // FFT-based correlation (fast!)
    // Pre-computed template spectra for O(N log N) correlation instead of O(N*M)
    static constexpr size_t FFT_SIZE = 131072;  // 128K samples (~2.7s at 48kHz)
    mutable std::unique_ptr<FFT> fft_;          // Lazy-initialized
    mutable std::vector<Complex> up_template_fft_;    // FFT of complex up-chirp template
    mutable std::vector<Complex> down_template_fft_;  // FFT of complex down-chirp template
    // Double-checked lazy init: the flag is published with release after the templates are
    // written and read with acquire, so a thread that sees it set sees them too. A plain bool
    // let a weakly ordered CPU (ARM) observe the flag before the template data and read a null
    // vector (a decode-thread SIGSEGV at address 0 in detectChirpTemplateFFT).
    mutable std::atomic<bool> fft_initialized_{false};
    mutable std::mutex fft_init_mutex_;  // Protects FFT initialization

    // Detection scratch, reused by every detectChirpTemplateFFT call of THIS instance (each call
    // writes every element it reads first), so a correlation no longer allocates ~5 MB (four 128k
    // complex vectors and the running sum). Held for the instance's life: 2 x 1 MB complex + up to
    // 1 MB double, after the first search. ONE THREAD AT A TIME per instance (the detectDualChirp*
    // methods are const but not reentrant; INV-CHIRP-SCRATCH-001): each ChirpSync belongs to one
    // waveform (OFDMChirpWaveform / MCDPSKWaveform::chirp_sync_), and a waveform's detectSync runs
    // only on the decode thread of the StreamingDecoder that owns it (INV-DECODER-OWNER-001) - the
    // session decoder's waveform_, its dual-listen wide_listen_waveform_ / narrow_waveform_ and every
    // other decoder (the listener, the idle receiver) each hold their own instance. Never static.
    mutable std::vector<Complex> scratch_time_;    // zero-padded input, then the correlation
    mutable std::vector<Complex> scratch_freq_;    // the input's spectrum, then x conj(template)
    mutable std::vector<double> scratch_energy_;   // running sum of the input's energy
    mutable std::vector<float> scratch_cells_;     // noise-reference cells, one per noise stride
    mutable std::vector<float> scratch_side_;      // one side's cells around the peak

    // Initialize FFT for fast correlation (lazy, thread-safe)
    void initFFT() const {
        if (fft_initialized_.load(std::memory_order_acquire)) return;  // Fast path

        std::lock_guard<std::mutex> lock(fft_init_mutex_);
        if (fft_initialized_.load(std::memory_order_relaxed)) return;  // Double-check

        fft_ = std::make_unique<FFT>(FFT_SIZE);

        // Create complex chirp templates (analytic signal: cos + j*sin)
        // For cross-correlation via FFT: R = IFFT(FFT(signal) * conj(FFT(template)))
        // We store conj(FFT(template)) directly for efficiency
        const size_t chirp_len = up_chirp_template_.size();

        // Up-chirp: create complex template and compute conj(FFT)
        std::vector<Complex> up_complex(FFT_SIZE, Complex(0, 0));
        for (size_t i = 0; i < chirp_len; i++) {
            // Complex template: cos + j*sin (analytic signal)
            up_complex[i] = Complex(up_chirp_template_cos_[i], up_chirp_template_[i]);
        }
        std::vector<Complex> up_fft(FFT_SIZE);
        fft_->forward(up_complex.data(), up_fft.data());
        // Store conjugate for correlation
        up_template_fft_.resize(FFT_SIZE);
        for (size_t i = 0; i < FFT_SIZE; i++) {
            up_template_fft_[i] = std::conj(up_fft[i]);
        }

        // Down-chirp: same treatment
        std::vector<Complex> down_complex(FFT_SIZE, Complex(0, 0));
        for (size_t i = 0; i < chirp_len; i++) {
            down_complex[i] = Complex(down_chirp_template_cos_[i], down_chirp_template_[i]);
        }
        std::vector<Complex> down_fft(FFT_SIZE);
        fft_->forward(down_complex.data(), down_fft.data());
        // Store conjugate for correlation
        down_template_fft_.resize(FFT_SIZE);
        for (size_t i = 0; i < FFT_SIZE; i++) {
            down_template_fft_[i] = std::conj(down_fft[i]);
        }

        fft_initialized_.store(true, std::memory_order_release);
    }

    // The chirp correlation, for every buffer that holds a template (BUG-CHIRP-TD-COARSE-GRID):
    // complex (analytic) matched filter by FFT, magnitude normalized by the window's energy - so
    // CFO-tolerant - at every lag, accepted against the noise-referenced floor. A time-domain path
    // took buffers under two templates (the down-chirp search near a window's end) on a 1 ms grid,
    // wider than the wideband chirp's peak (1 / 2400 Hz = 20 samples to the first null: a peak
    // between grid points read as low as 0.16 of its height), at the fixed 0.15 threshold.
    // Returns: (position, correlation) where position is the chirp start
    std::pair<int, float> detectChirpTemplateFFT(SampleSpan samples,
                                                  const std::vector<Complex>& tmpl_fft,
                                                  float tmpl_energy,
                                                  float threshold) const {
        const size_t chirp_len = up_chirp_template_.size();
        if (samples.size() < chirp_len) {
            return {-1, 0.0f};
        }

        // Ensure FFT is initialized
        initFFT();

        // Every lag whose window fits the input: 0 .. N - chirp_len (N at most FFT_SIZE, so the
        // circular correlation never wraps into a searched lag).
        const size_t fft_input_len = std::min(samples.size(), FFT_SIZE);
        const size_t search_len = fft_input_len - chirp_len + 1;

        // Zero-pad signal and compute FFT (the scratch's tail past this input is zeroed: an
        // earlier, longer input of this instance left its samples there)
        scratch_time_.resize(FFT_SIZE);
        for (size_t i = 0; i < fft_input_len; i++) {
            scratch_time_[i] = Complex(samples[i], 0);
        }
        std::fill(scratch_time_.begin() + static_cast<std::ptrdiff_t>(fft_input_len),
                  scratch_time_.end(), Complex(0, 0));

        scratch_freq_.resize(FFT_SIZE);
        fft_->forward(scratch_time_.data(), scratch_freq_.data());

        // Multiply in frequency domain (in place: each bin is read once, then written)
        for (size_t i = 0; i < FFT_SIZE; i++) {
            scratch_freq_[i] = scratch_freq_[i] * tmpl_fft[i];
        }

        // IFFT to get correlation (into the input's buffer: the zero-padded input is done)
        fft_->inverse(scratch_freq_.data(), scratch_time_.data());
        const std::vector<Complex>& corr_complex = scratch_time_;

        // Window energies for the normalization, from a running sum. In double: in float, the
        // difference of two large partial sums cancels to rounding garbage over quiet stretches.
        std::vector<double>& cumsum_energy = scratch_energy_;
        cumsum_energy.resize(fft_input_len + 1);
        cumsum_energy[0] = 0.0;
        for (size_t i = 0; i < fft_input_len; i++) {
            cumsum_energy[i + 1] =
                cumsum_energy[i] + static_cast<double>(samples[i]) * samples[i];
        }
        // The float FFT correlation carries rounding noise of about u log2(N) sqrt(E_buf E_tmpl)
        // at EVERY lag (u = 2^-24), however quiet the window at that lag is. Over a window far
        // quieter than the buffer (digital silence, the near-zero gaps of a resampled file), that
        // noise divided by the window's own tiny energy gave normalized correlations far above 1
        // (3477 measured on a 44.1 kHz WAV) and false chirps that hid the real ones
        // (BUG-CHIRP-NORM-SILENCE). Flooring the window energy at 1e-6 of the buffer's keeps the
        // noise under ~1e-3 of a normalized correlation; only windows 60 dB under the buffer are
        // affected, and float FFT correlation cannot resolve a chirp there anyway.
        const double window_energy_floor = 1e-6 * cumsum_energy[fft_input_len];

        // Find peak correlation (magnitude for CFO tolerance)
        // Cross-correlation R[k] = sum_n s[n] * conj(h[n-k])
        // Peak at position k means template starts at position k in signal
        float best_corr = 0.0f;
        int best_pos = -1;
        // Noise reference for the threshold (BUG-NB-CHIRP-FALSE-LOCK-FILTERED): the same lags,
        // sampled once per quarter of the template's coherence length (1 / bandwidth).
        const float band_hz = std::max(1.0f, std::fabs(config_.f_end - config_.f_start));
        const size_t noise_stride = std::max<size_t>(
            1, static_cast<size_t>(config_.sample_rate / (4.0f * band_hz)));
        std::vector<float>& noise_cells = scratch_cells_;
        noise_cells.clear();
        noise_cells.reserve(search_len / noise_stride + 1);

        for (size_t pos = 0; pos < search_len; pos++) {
            // Correlation magnitude (CFO-invariant)
            // The correlation output at index pos corresponds to template starting at pos
            float corr_mag = std::abs(corr_complex[pos]);

            // Normalize by signal and template energy
            const double sig_energy = std::max(cumsum_energy[pos + chirp_len] - cumsum_energy[pos],
                                               window_energy_floor);
            const double denom = std::sqrt(sig_energy * static_cast<double>(tmpl_energy));
            const float norm_corr =
                (denom > 1e-10) ? static_cast<float>(corr_mag / denom) : 0.0f;

            if (norm_corr > best_corr) {
                best_corr = norm_corr;
                best_pos = static_cast<int>(pos);
            }
            if (pos % noise_stride == 0) noise_cells.push_back(norm_corr);
        }
        // The floor at the peak's own lag (BUG-NB-CHIRP-FALSE-LOCK-NONSTATIONARY). A cell's null
        // depends on what ITS window holds, not on the buffer: the correlation is normalized by
        // the window's energy, and energy the template does not match there (the leading edge of
        // a real chirp still arriving, a frame's payload, a crash) lowers that window's noise
        // cells. A buffer partly filled by such energy drags the median - the noise reference -
        // down, and the noise-only lags elsewhere then clear a floor that no longer bounds them:
        // a 500 Hz receiver behind its IF filter locked at 0.16 on noise (floor ~0.17 alone)
        // while a CONNECT's chirp was entering the buffer, and called the CONNECT a PING. So the
        // reference is ALSO taken where the peak sits (an ordered-statistic CFAR): the cells
        // within a quarter template on each side of it, whose windows share >= 3/4 of the peak's
        // samples (a template time-bandwidth product / 4 independent cells per side, 62-300 for
        // the chirps in use). The greater of the two sides' floors (greatest-of CFAR): next to
        // the edge of a region whose windows hold such energy, the side reaching into it reads
        // low too, and the other side is the peak's own noise (the test's incoming chirp: 2/60
        // noise lags accepted with one two-sided reference, 0 with the greater side). The peak
        // must clear both - the buffer's null and its own lag's - so this only ever refuses a
        // peak the buffer's floor accepted, where the peak's neighbourhood reads noisier than the
        // buffer's median. A real chirp's neighbourhood reads quieter on both sides (its own
        // energy is in those windows), and there the buffer's floor decides as before.
        // (noise_cells holds the lags in order: the local cells are copied out before the
        // buffer's median reorders it.)
        float local_floor = 0.0f;
        if (best_pos >= 0) {
            const size_t reach_cells = chirp_len / 4 / noise_stride;
            const size_t peak_cell = static_cast<size_t>(best_pos) / noise_stride;
            const size_t lo = peak_cell > reach_cells ? peak_cell - reach_cells : 0;
            const size_t mid = std::min(noise_cells.size(), peak_cell);
            const size_t hi = std::min(noise_cells.size(), peak_cell + 1 + reach_cells);
            auto sideFloor = [&](size_t a, size_t b) {
                if (b <= a) return 0.0f;
                scratch_side_.assign(noise_cells.begin() + static_cast<std::ptrdiff_t>(a),
                                     noise_cells.begin() + static_cast<std::ptrdiff_t>(b));
                return noiseReferencedCorrelationFloor(scratch_side_, band_hz);  // 0 under 64 cells
            };
            local_floor = std::max(sideFloor(lo, mid),
                                   sideFloor(std::min(noise_cells.size(), peak_cell + 1), hi));
        }
        const float buffer_floor = noiseReferencedCorrelationFloor(noise_cells, band_hz);
        // No floor from too few cells (0): the buffer's then stands alone, or the fixed threshold.
        const float noise_floor = (buffer_floor > 0.0f) ? std::max(buffer_floor, local_floor) : 0.0f;
        last_noise_floor_correlation_.store(noise_floor, std::memory_order_relaxed);

        // Debug: show FFT correlation result and check for signal
        static std::atomic<int> fft_debug_count{0};
        if (++fft_debug_count % 20 == 1 || best_corr >= threshold) {
            // Check RMS at a few positions to find where signal is
            float rms_start = 0, rms_mid = 0;
            for (size_t i = 0; i < 1000 && i < fft_input_len; i++) {
                rms_start += samples[i] * samples[i];
                size_t mid = fft_input_len / 2;
                if (mid + i < fft_input_len) rms_mid += samples[mid + i] * samples[mid + i];
            }
            rms_start = std::sqrt(rms_start / 1000);
            rms_mid = std::sqrt(rms_mid / 1000);
            LOG_SYNC(DEBUG, "ChirpSync: FFT buf=%zu, best_corr=%.3f at pos=%d, rms_start=%.3f, rms_mid=%.3f",
                     samples.size(), best_corr, best_pos, rms_start, rms_mid);
        }

        // The noise-referenced threshold decides wherever it can be measured (>= 64 cells): it is
        // the level this window's own noise reaches about once per hour, whatever filter shaped it.
        // The fixed threshold applies only to a window too short to measure (noise_floor 0); it is
        // NOT a floor under the measured one: a wideband chirp reads ~0.16-0.20 at -10 dB in-band
        // behind a radio's IF filter (noise-referenced level ~0.11 there), so a fixed 0.15 floor
        // drops the weaker of a dual chirp's two halves and a -10 dB PONG is never heard.
        const float accept = (noise_floor > 0.0f) ? noise_floor : threshold;
        if (best_corr < accept) {
            if (best_corr >= threshold) {
                static std::atomic<uint32_t> refused{0};
                const uint32_t n = ++refused;
                if (n == 1 || n % 100 == 0) {
                    LOG_SYNC(INFO,
                             "ChirpSync: peak %.3f refused under the noise-referenced floor %.3f "
                             "(fixed %.2f, %u refused so far)",
                             best_corr, noise_floor, threshold, n);
                }
            }
            return {-1, best_corr};
        }

        return {best_pos, best_corr};
    }

    // The correlation a peak must clear for the noise in THIS window to produce it about once per
    // hour of audio (BUG-NB-CHIRP-FALSE-LOCK-FILTERED). Under noise the complex correlation is
    // circular Gaussian, so its normalized magnitude is Rayleigh: the median of the lags gives the
    // scale (median = s sqrt(2 ln 2), robust to the few lags a real chirp occupies) and
    // P(|c| > x) = exp(-x^2 / 2s^2) per independent cell, one cell per 1 / bandwidth of audio.
    // Its value depends on how much of the noise lies in the chirp's band: about 0.04 for the
    // 500 Hz chirp in white noise over the 24 kHz stream, about 0.27 behind a 500 Hz IF filter.
    static float noiseReferencedCorrelationFloor(std::vector<float>& cells, float band_hz) {
        if (cells.size() < 64) return 0.0f;
        const auto mid = cells.begin() + static_cast<std::ptrdiff_t>(cells.size() / 2);
        std::nth_element(cells.begin(), mid, cells.end());
        const double rayleigh_scale =
            static_cast<double>(*mid) / std::sqrt(2.0 * std::log(2.0));
        constexpr double kFalseLocksPerHour = 1.0;
        const double cells_per_false_lock =
            std::max(2.0, static_cast<double>(band_hz) * 3600.0 / kFalseLocksPerHour);
        return static_cast<float>(rayleigh_scale *
                                  std::sqrt(2.0 * std::log(cells_per_false_lock)));
    }

public:
    // The noise-referenced correlation floor of the last FFT correlation (diagnostics, tests).
    float lastNoiseFloorCorrelation() const {
        return last_noise_floor_correlation_.load(std::memory_order_relaxed);
    }

private:
    mutable std::atomic<float> last_noise_floor_correlation_{0.0f};


    // Chirp envelope at sample i of n: a raised-cosine ramp over edge_ramp_ms at each end, 1 between.
    float edgeGain(size_t i, size_t n) const {
        const size_t ramp = std::min(
            n / 2, static_cast<size_t>(config_.sample_rate * config_.edge_ramp_ms / 1000.0f));
        if (ramp == 0) return 1.0f;
        const size_t from_edge = std::min(i, n - 1 - i);
        if (from_edge >= ramp) return 1.0f;
        return 0.5f - 0.5f * std::cos(static_cast<float>(M_PI) * static_cast<float>(from_edge) /
                                      static_cast<float>(ramp));
    }

    // Generate phase for UP-chirp at time t
    float generateUpChirpPhase(float t) const {
        float T = config_.duration_ms / 1000.0f;
        float k = (config_.f_end - config_.f_start) / T;  // +4800 Hz/s wideband
        return 2.0f * M_PI * (config_.f_start * t + 0.5f * k * t * t);
    }

    // Generate phase for DOWN-chirp at time t
    float generateDownChirpPhase(float t) const {
        float T = config_.duration_ms / 1000.0f;
        float k = (config_.f_end - config_.f_start) / T;  // 4800 Hz/s wideband
        // Down-chirp starts at f_end and decreases
        return 2.0f * M_PI * (config_.f_end * t - 0.5f * k * t * t);
    }

    void generateTemplate() {
        size_t chirp_samples = getChirpSamples();

        // Generate up-chirp template (sin + cos for complex correlation)
        up_chirp_template_.resize(chirp_samples);
        up_chirp_template_cos_.resize(chirp_samples);
        template_energy_ = 0.0f;
        for (size_t i = 0; i < chirp_samples; i++) {
            float t = static_cast<float>(i) / config_.sample_rate;
            float phase = generateUpChirpPhase(t);
            const float g = edgeGain(i, chirp_samples);
            up_chirp_template_[i] = g * std::sin(phase);
            up_chirp_template_cos_[i] = g * std::cos(phase);
            template_energy_ += up_chirp_template_[i] * up_chirp_template_[i];
        }

        // Generate down-chirp template (sin + cos for complex correlation)
        down_chirp_template_.resize(chirp_samples);
        down_chirp_template_cos_.resize(chirp_samples);
        down_template_energy_ = 0.0f;
        for (size_t i = 0; i < chirp_samples; i++) {
            float t = static_cast<float>(i) / config_.sample_rate;
            float phase = generateDownChirpPhase(t);
            const float g = edgeGain(i, chirp_samples);
            down_chirp_template_[i] = g * std::sin(phase);
            down_chirp_template_cos_[i] = g * std::cos(phase);
            down_template_energy_ += down_chirp_template_[i] * down_chirp_template_[i];
        }
    }
};  // class ChirpSync

} // namespace sync
} // namespace ultra
