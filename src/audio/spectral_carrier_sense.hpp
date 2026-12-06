#pragma once

// Carrier sense with the processing gain of what is on the air (INV-CS-SPECTRAL-001).
//
// The energy CCA (ChannelBusyDetector) compares the in-band RMS to twice its floor. A signal raises
// the RMS by sqrt(1 + SNR), so the CCA reads busy from about +5 dB in-band, and the modem consults
// it only in OFDM sessions (an MC-DPSK peer sits below that). Every signal of this modem is
// narrowband over tens of milliseconds: a tone ACK's 25-200 ms tones, 16-FSK's tones, the MC-DPSK
// carriers, the chirps' sweep. In a 2048-point bin (Hann: 35 Hz of noise bandwidth against the
// 2900 Hz in-band reference) a tone stands ~19 dB above its in-band SNR. So each bin's power,
// averaged over a few overlapping periodograms, is tested against that bin's own noise floor:
//
//   floor      a low percentile of the bin's recent noise blocks. Per bin, so the slope of an SSB
//              filter is the floor. A block enters a bin's history only while it reads as noise
//              there: under the threshold (a signal is not noise) and over the noise law's 1 % lower
//              quantile, 7.1 dB under the floor (a rig muted while it transmits, or ducked by its AGC
//              under a strong signal, is not the band's noise). A bin that reads outside that range for longer than any
//              key-down (40 s) has a new floor - a carrier that stays, a band that got noisier - and
//              is learned again.
//   threshold  from the noise statistics alone: the averaged periodogram of noise is Gamma with the
//              shape the window's overlap gives (Welch), the spread of the floor estimate is folded
//              in, and the level is set for a false-busy budget per hour over every bin of the band.
//
// Every block is decided, whatever it learns. Ratios only: no absolute level is read
// (INV-RX-LEVEL-001).

#include <atomic>
#include <chrono>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

namespace ultra {
class FFT;
}

namespace ultra::audio {

struct SpectralCarrierSenseConfig {
    float sample_rate_hz = 48000.0f;
    size_t fft_size = 2048;            // 23.4 Hz bins: a 25-200 ms tone fills one
    size_t hop = 1024;                 // Hann, 50 % overlap
    size_t block_frames = 4;           // periodograms averaged per decision (107 ms of audio)
    float band_low_hz = 200.0f;        // every waveform's energy lies in 200-2900 Hz
    float band_high_hz = 2900.0f;
    size_t floor_history_blocks = 48;  // per bin, non-overlapping blocks: 4.1 s
    size_t floor_min_blocks = 16;      // 1.4 s of history before the first decision
    double floor_percentile = 0.3;     // of the bin's noise blocks
    double false_busy_per_hour = 6.0;  // the noise-only budget the threshold is derived for
    // Busy holds this long after the last hit: a decision lags the air by up to one block span
    // (2048 + 3 x 1024 samples, 107 ms), the longest silence inside one of this modem's own
    // transmissions is the dual chirp's 100 ms gap (ChirpConfig::gap_ms), and decisions come every
    // hop (two hops, 43 ms, of margin): 250 ms.
    uint32_t hang_ms = 250;
    // A bin outside the noise range this long has a new floor: longer than any key-down of either
    // station (3-frame MC-DPSK bursts measured to 32.5 s; OFDM bursts at most 12 s).
    uint32_t relearn_ms = 40000;
};

class SpectralCarrierSense {
public:
    using Clock = std::chrono::steady_clock;

    explicit SpectralCarrierSense(SpectralCarrierSenseConfig config = {});
    ~SpectralCarrierSense();
    SpectralCarrierSense(const SpectralCarrierSense&) = delete;
    SpectralCarrierSense& operator=(const SpectralCarrierSense&) = delete;

    // The receive audio, in order (one thread).
    void observe(const float* samples, size_t count, Clock::time_point now = Clock::now());

    // Any thread.
    bool busy(Clock::time_point now = Clock::now()) const;
    bool idleFor(std::chrono::milliseconds guard, Clock::time_point now = Clock::now()) const;
    bool ready() const { return ready_.load(std::memory_order_relaxed); }
    // The last decision: the largest bin's block power over its floor, and the threshold it met.
    float lastPeakRatio() const { return last_peak_ratio_.load(std::memory_order_relaxed); }
    float lastThreshold() const { return last_threshold_.load(std::memory_order_relaxed); }

    // The statistics the threshold comes from (tests, logs).
    double blockShape() const { return shape_; }
    float noiseLowerRatio() const { return noise_lower_ratio_; }
    double thresholdFor(size_t history_blocks) const;
    size_t bandBins() const { return bin_hi_ - bin_lo_; }

    // Regularized upper incomplete gamma function Q(a, x) = Gamma(a, x) / Gamma(a).
    static double gammaQ(double a, double x);

private:
    void processFrame(const float* frame, Clock::time_point now);
    void learn(int64_t now_ms);
    static int64_t toMs(Clock::time_point t);

    SpectralCarrierSenseConfig config_;
    std::unique_ptr<FFT> fft_;
    std::vector<float> window_;
    std::vector<float> windowed_;
    std::vector<std::complex<float>> spectrum_;
    std::vector<float> pending_;
    size_t bin_lo_ = 0;
    size_t bin_hi_ = 0;

    double shape_ = 1.0;          // Gamma shape of a noise block average (mean 1)
    double quantile_unit_ = 1.0;  // floor_percentile quantile of that law
    float noise_lower_ratio_ = 0.0f;  // its 1 % lower quantile: under it a block is not noise
    std::vector<double> thresholds_;  // by history depth

    std::vector<float> frame_power_;  // block_frames x bins ring
    std::vector<uint8_t> frame_silent_;
    size_t frame_slot_ = 0;
    uint64_t frames_seen_ = 0;
    std::vector<float> block_mean_;

    std::vector<float> history_;  // bins x floor_history_blocks rings, one per bin
    std::vector<size_t> history_count_;
    std::vector<size_t> history_slot_;
    std::vector<int64_t> outside_since_ms_;  // -1: the bin's last block read as noise
    std::vector<float> floor_;
    std::vector<float> scratch_;

    std::atomic<bool> ready_{false};
    std::atomic<int64_t> last_hit_ms_{std::numeric_limits<int64_t>::min()};
    std::atomic<float> last_peak_ratio_{0.0f};
    std::atomic<float> last_threshold_{0.0f};
};

}  // namespace ultra::audio
