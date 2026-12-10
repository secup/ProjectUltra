#pragma once

// Carrier sense with the processing gain of what is on the air (INV-CS-SPECTRAL-001): the modem's
// only carrier sense, in every mode.
//
// An energy test (the in-band RMS over twice its floor; this modem's until 2026-12-06) reads busy only
// from about +5 dB in-band: a signal raises the RMS by sqrt(1 + SNR). Most signals of this modem are
// narrowband over tens of milliseconds: a tone ACK's 25-200 ms tones, 16-FSK's tones, the MC-DPSK
// carriers, the chirps' sweep. In a 2048-point bin (Hann: 35 Hz of noise bandwidth against the
// 2900 Hz in-band reference) a tone stands ~19 dB above its in-band SNR. So each bin's power,
// averaged over a few overlapping periodograms, is tested against that bin's own noise floor.
// OFDM is the other kind: 59 (21 at 500 Hz) carriers of constant power, flat across the band, with
// no bin standing above the rest - a single bin finds wideband OFDM only from ~+9 dB in-band. For it
// the detector is the band's sum: every passband bin's power over its floor, added (the energy test
// done per bin, so a filter's slope is no signal), which finds flat OFDM from ~-5 dB.
//
// Per bin:
//   floor      a low percentile of the bin's recent noise blocks. Per bin, so the slope of an SSB
//              filter is the floor. A block enters a bin's history only while it reads as noise
//              there: under the threshold (a signal is not noise) and over the noise law's 1 % lower
//              quantile, 7.1 dB under the floor (a rig muted while it transmits, or ducked by its AGC
//              under a strong signal, is not the band's noise). A bin that reads outside that range
//              for longer than any key-down (40 s) has a new floor - a carrier that stays, a band that
//              got noisier - and is learned again.
//   threshold  from the noise statistics alone: the averaged periodogram of noise is Gamma with the
//              shape the window's overlap gives (Welch), the spread of the floor estimate is folded
//              in, and the level is set for half the false-busy budget per hour over every bin.
// The band:
//   statistic  the passband bins' power over their floors, summed, over its mean (1 on noise). Bins
//              held at the stopband floor (outside a receiver's filter) are not in it.
//   threshold  the other half of the budget. The sum's law on noise is Gamma by its two moments: the
//              variance from the exact power correlation of Hann periodograms of white noise across
//              bins and overlapping frames (|sum w[n] w[n + d hop] e^-i2pi j n/N|^2 / (sum w^2)^2:
//              4/9 between neighbouring bins), plus the floors' estimation spread, plus any excess the
//              band's own noise blocks show over that (a band whose level wanders is measured, not
//              assumed stationary).
//   floor      a block the band test calls signal starts an episode that lasts until the band reads
//              under its noise law's median, and no bin learns in it: a weak broadband signal, under
//              every bin's own threshold and now and then under the band's, would otherwise become
//              the floor within seconds. An episode longer than any key-down (40 s) is the band's
//              new level, learned in every bin.
//
// Two tests on the same periodograms and floors, each per bin and over the band: the block test
// (four averaged, busy()/idleFor(): the sensitive one, held 250 ms) and the single-frame test (the
// newest periodogram, exponential, active(): "on the air now", let go ~65 ms after the audio ends).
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
#include <mutex>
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
    // 200-2900 Hz holds every chirp, tone ACK and MC-DPSK carrier and 56 of the 59 wideband OFDM
    // carriers (140.6-2906.25 Hz): the three outside (140.6, 187.5, 2906.25 Hz) sit where an SSB
    // filter's skirt and the mains-hum harmonics (100-180 Hz) are, so the band test leaves them out.
    float band_low_hz = 200.0f;
    float band_high_hz = 2900.0f;
    size_t floor_history_blocks = 48;  // per bin, non-overlapping blocks: 4.1 s
    size_t floor_min_blocks = 16;      // 1.4 s of history before the first decision
    double floor_percentile = 0.3;     // of the bin's noise blocks
    double false_busy_per_hour = 6.0;  // the noise-only budget, half per bin and half over the band
    // Busy holds this long after the last hit: a decision lags the air by up to one block span
    // (2048 + 3 x 1024 samples, 107 ms), the longest silence inside one of this modem's own
    // transmissions is the dual chirp's 100 ms gap (ChirpConfig::gap_ms), and decisions come every
    // hop (two hops, 43 ms, of margin): 250 ms.
    uint32_t hang_ms = 250;
    // A bin outside the noise range this long has a new floor: longer than any key-down of either
    // station (3-frame MC-DPSK bursts measured to 32.5 s; OFDM bursts at most 12 s).
    uint32_t relearn_ms = 40000;
};

// The receiver's noise floor across the band, as the carrier sense learned it: the band's noise times
// the receive chain's response (an SSB filter's skirts, a sound card's tilt). Per periodogram bin,
// on an arbitrary scale - a consumer reads only ratios (INV-RX-LEVEL-001). A bin outside the
// receiver's filter holds the stopband floor (60 dB under the band's median).
struct NoiseFloorShape {
    double first_hz = 0.0;     // centre of floor[0]
    double bin_hz = 0.0;       // spacing of the bins
    size_t fft_size = 0;       // the periodogram length the floors were measured at
    std::vector<float> floor;  // the noise power per bin (mean of a bin's noise periodogram)
    // THE receiver's in-band noise power (INV-NOISE-FLOOR-001): the power the in-band filter
    // (ultra/in_band.hpp) passes of the noise these floors describe - sum over the learned bins of
    // floor x |H(f)|^2 / (N sum w^2), every bin of the filter's support (DC to ~4.3 kHz, where it
    // falls 60 dB) learned for it. On the receive audio's scale (a ratio's denominator only).
    double in_band_power = 0.0;
};

// Time is the station's receive-sample clock (ultra/station_clock.hpp): observe() takes the position
// just after its chunk, the tests take the position "now". A hit is stamped at the end of the frame or
// block that made it, so the decisions follow the audio, not when it happened to be fed.
class SpectralCarrierSense {
public:
    explicit SpectralCarrierSense(SpectralCarrierSenseConfig config = {});
    ~SpectralCarrierSense();
    SpectralCarrierSense(const SpectralCarrierSense&) = delete;
    SpectralCarrierSense& operator=(const SpectralCarrierSense&) = delete;

    // The receive audio, in order (one thread); end_sample = the clock's position after the chunk.
    void observe(const float* samples, size_t count, uint64_t end_sample);

    // Any thread; now_sample = the clock's position.
    // The block test (four averaged periodograms, the sensitive one): a hit within the hang.
    bool busy(uint64_t now_sample) const;
    bool idleFor(uint32_t guard_ms, uint64_t now_sample) const;
    // The single-frame test: the newest periodogram alone over the floors, at the thresholds the same
    // noise budget gives a single periodogram (per bin exponential, shape 1; over the band the sum's
    // law). It answers "on the air now", holding two hops (the next decision is a hop away and audio
    // arrives in chunks of up to a hop: 43 ms) - it lets go ~65 ms after the audio ends, where the
    // block test holds a block span plus its hang (~0.36 s). Less sensitive than the block test:
    // OFDM from ~-1 dB in-band, a steady tone from ~-6 dB.
    bool active(uint64_t now_sample) const;
    // When each test last hit, in ms on the clock (kNever if never): the end of the frame or block
    // that made it, so the audio in it ended no later than that.
    static constexpr int64_t kNever = std::numeric_limits<int64_t>::min();
    int64_t lastBusyAtMs() const { return last_hit_ms_.load(std::memory_order_relaxed); }
    int64_t lastActiveAtMs() const { return last_activity_ms_.load(std::memory_order_relaxed); }
    bool ready() const { return ready_.load(std::memory_order_relaxed); }
    // The learned floors (any thread): a copy published each time the floors learn once ready; null
    // before. The PING verdict reads its bins against it (BUG-PING-SSB-FILTER-TRAINING-UNSEEN).
    std::shared_ptr<const NoiseFloorShape> noiseFloorShape() const;
    // The last decision: the largest bin's block power over its floor, and the threshold it met.
    float lastPeakRatio() const { return last_peak_ratio_.load(std::memory_order_relaxed); }
    float lastThreshold() const { return last_threshold_.load(std::memory_order_relaxed); }
    // The last decision over the band: the passband's block power over its floors (1 on noise), and
    // the threshold it is held to.
    float lastBandRatio() const { return last_band_ratio_.load(std::memory_order_relaxed); }
    float lastBandThreshold() const { return last_band_threshold_.load(std::memory_order_relaxed); }

    // The statistics the threshold comes from (tests, logs).
    double blockShape() const { return shape_; }
    float noiseLowerRatio() const { return noise_lower_ratio_; }
    double thresholdFor(size_t history_blocks) const;
    double activityThresholdFor(size_t history_blocks) const;
    uint32_t activityHangMs() const { return activity_hang_ms_; }
    size_t bandBins() const { return bin_hi_ - bin_lo_; }
    // The bins the floor learns: the in-band filter's support (DC up to where it falls 60 dB), which
    // holds the decision band.
    size_t learnedBins() const { return learn_hi_; }
    // The band test: the Gamma shape of the sum of `bins` adjacent noise bins over its mean - one
    // periodogram's, or the block average's (the variance from the windows' power correlation alone).
    double bandFrameShape(size_t bins) const;
    double bandBlockShape(size_t bins) const;
    // Its thresholds now (over the sum's mean; they follow the history depth, the passband and the
    // band's measured noise law), and the bins in the sum.
    double bandBlockThreshold() const { return band_block_threshold_; }
    double bandFrameThreshold() const { return band_frame_threshold_; }
    size_t passbandBins() const { return band_bins_; }

    // Regularized upper incomplete gamma function Q(a, x) = Gamma(a, x) / Gamma(a).
    static double gammaQ(double a, double x);

private:
    void processFrame(const float* frame, int64_t now_ms);
    void learn(int64_t now_ms);
    void updateBandThresholds();

    SpectralCarrierSenseConfig config_;
    std::unique_ptr<FFT> fft_;
    std::vector<float> window_;
    std::vector<float> windowed_;
    std::vector<std::complex<float>> spectrum_;
    std::vector<float> pending_;
    size_t bin_lo_ = 0;
    size_t bin_hi_ = 0;
    // The learned bins are 0 .. learn_hi_ (every per-bin array is indexed over them); the decisions
    // read bins bin_lo_ .. bin_hi_ of them.
    size_t learn_hi_ = 0;
    std::vector<double> in_band_weight_;  // per learned bin: c_k |H(f_k)|^2 / (N sum w^2)

    double shape_ = 1.0;          // Gamma shape of a noise block average (mean 1)
    double quantile_unit_ = 1.0;  // floor_percentile quantile of that law
    float noise_lower_ratio_ = 0.0f;  // its 1 % lower quantile: under it a block is not noise
    std::vector<double> thresholds_;  // by history depth
    std::vector<double> activity_thresholds_;  // the single-frame test's, by history depth
    uint32_t activity_hang_ms_ = 0;
    double quantile_density_ = 1.0;  // the noise law's density at the floor's quantile

    // The band test.
    std::vector<double> frame_bin_corr_;  // power correlation of one periodogram's bins j apart
    std::vector<double> block_bin_corr_;  // of the block average's (j = 0: 1 / shape_)
    double band_target_ = 0.0;            // false-alarm probability per decision
    std::vector<uint8_t> passband_;       // bins in the sum (not held at the stopband floor)
    size_t band_bins_ = 0;
    double band_block_threshold_ = std::numeric_limits<double>::infinity();
    double band_frame_threshold_ = std::numeric_limits<double>::infinity();
    double block_band_ratio_ = 0.0;
    bool block_band_hit_ = false;
    int64_t band_signal_since_ms_ = -1;   // start of the band's signal episode; -1: none
    bool band_hit_since_learn_ = false;   // a block test hit over the band since the last learn
    double band_noise_median_ = 1.0;      // the band law's median: an episode ends under it
    std::vector<double> band_noise_;      // the band statistic of recent noise blocks (a ring)
    size_t band_noise_slot_ = 0;
    double band_noise_lower_ = 0.0;       // the band law's 1 % lower quantile
    size_t band_law_bins_ = 0;            // the bins and variance the thresholds were computed for
    double band_law_var_ = 0.0;

    std::vector<float> frame_power_;  // block_frames x bins ring
    std::vector<uint8_t> frame_silent_;
    size_t frame_slot_ = 0;
    uint64_t frames_seen_ = 0;
    std::vector<float> block_mean_;

    std::vector<float> history_;  // bins x floor_history_blocks rings, one per bin
    std::vector<size_t> history_count_;
    std::vector<size_t> history_slot_;
    std::vector<int64_t> outside_since_ms_;  // -1: the bin's last block read as noise
    std::vector<float> floor_;      // the decisions' floor (decision bins held at the stopband)
    std::vector<float> raw_floor_;  // the learned percentile itself, every learned bin (in-band power)
    std::vector<float> scratch_;

    mutable std::mutex floor_shape_mutex_;
    std::shared_ptr<const NoiseFloorShape> floor_shape_;  // guarded by floor_shape_mutex_

    std::atomic<bool> ready_{false};
    std::atomic<int64_t> last_hit_ms_{std::numeric_limits<int64_t>::min()};
    std::atomic<int64_t> last_activity_ms_{std::numeric_limits<int64_t>::min()};
    std::atomic<float> last_peak_ratio_{0.0f};
    std::atomic<float> last_threshold_{0.0f};
    std::atomic<float> last_band_ratio_{0.0f};
    std::atomic<float> last_band_threshold_{0.0f};
};

}  // namespace ultra::audio
