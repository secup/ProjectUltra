// spectral_carrier_sense.cpp - see the header (INV-CS-SPECTRAL-001).

#include "audio/spectral_carrier_sense.hpp"

#include "ultra/dsp.hpp"
#include "ultra/in_band.hpp"
#include "ultra/station_clock.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <utility>

namespace ultra::audio {

namespace {

constexpr double kPi = 3.14159265358979323846;

// A block under the noise law's 1 % lower quantile (-7.1 dB at the 4-periodogram shape: 0.197) is not the
// band's noise in that bin: a noise block reads there one time in a hundred (the floor's percentile
// moves < 1 %), a rig's receive audio muted while it transmits, ducked by its AGC under a strong signal
// or holding only that signal's leakage reads there every time - and learning it lowered the floor, so
// the band's own noise read as a signal once the level came back (found: 31 dB leakage of a ducked
// tone at 0.075 of the floor).
constexpr double kNoiseLowerTail = 0.01;

// Floors this far under the band's median floor (60 dB) are outside the receiver's passband; they
// are held there so leakage into a filter's stopband is not read as a signal.
constexpr float kStopbandFloorRatio = 1e-6f;

// The in-band filter's support for the noise floor: the bins where its power response is within
// 60 dB of its peak (beyond, a bin adds < 1e-6 of its own noise to the in-band power).
constexpr double kInBandSupportRatio = 1e-6;

// The false-busy budget is shared by two hypotheses of equal weight: a narrowband signal (some bin)
// and a broadband one (the band's sum).
constexpr double kPerBinBudgetShare = 0.5;
constexpr double kBandBudgetShare = 0.5;

// Bins apart beyond which two periodogram bins' noise powers are uncorrelated (Hann: 2 within a
// frame; the product windows of overlapping frames are shorter, so wider in frequency).
constexpr size_t kMaxCorrelatedBins = 32;

// P(a, x), the regularized lower incomplete gamma function, by its series (x < a + 1).
double gammaPSeries(double a, double x) {
    double ap = a;
    double del = 1.0 / a;
    double sum = del;
    for (int n = 0; n < 1000; ++n) {
        ap += 1.0;
        del *= x / ap;
        sum += del;
        if (std::fabs(del) < std::fabs(sum) * 1e-15) break;
    }
    return sum * std::exp(-x + a * std::log(x) - std::lgamma(a));
}

// Q(a, x) by its continued fraction (modified Lentz; x >= a + 1).
double gammaQContinuedFraction(double a, double x) {
    constexpr double kTiny = 1e-300;
    double b = x + 1.0 - a;
    double c = 1.0 / kTiny;
    double d = 1.0 / b;
    double h = d;
    for (int i = 1; i < 1000; ++i) {
        const double an = -i * (i - a);
        b += 2.0;
        d = an * d + b;
        if (std::fabs(d) < kTiny) d = kTiny;
        c = b + an / c;
        if (std::fabs(c) < kTiny) c = kTiny;
        d = 1.0 / d;
        const double del = d * c;
        h *= del;
        if (std::fabs(del - 1.0) < 1e-15) break;
    }
    return std::exp(-x + a * std::log(x) - std::lgamma(a)) * h;
}

// The law of a noise block's power over its mean: Gamma(shape, scale 1/shape).
double unitGammaCdf(double shape, double q) {
    if (q <= 0.0) return 0.0;
    return 1.0 - SpectralCarrierSense::gammaQ(shape, shape * q);
}

double unitGammaPdf(double shape, double q) {
    if (q <= 0.0) return 0.0;
    return std::exp(shape * std::log(shape) + (shape - 1.0) * std::log(q) - shape * q -
                    std::lgamma(shape));
}

double unitGammaQuantile(double shape, double p) {
    double lo = 0.0, hi = 50.0;
    for (int i = 0; i < 200; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (unitGammaCdf(shape, mid) < p) lo = mid; else hi = mid;
    }
    return 0.5 * (lo + hi);
}

// The threshold by history depth for a test whose noise statistic is Gamma(exceed_shape) with mean 1
// (the block average: the Welch shape; one periodogram: 1), against floors estimated from blocks
// (their law's density and quantile at the floor percentile). A pure function of the configuration,
// computed once per configuration and test (every ModemEngine builds one detector).
std::vector<double> thresholdTable(const SpectralCarrierSenseConfig& c, double exceed_shape,
                                   double unit_q, double density, size_t bins, double budget_per_hour) {
    static std::mutex mutex;
    static std::map<std::vector<double>, std::vector<double>> cache;
    const std::vector<double> key = {c.sample_rate_hz, static_cast<double>(c.fft_size),
                                     static_cast<double>(c.hop), static_cast<double>(c.block_frames),
                                     static_cast<double>(bins), static_cast<double>(c.floor_history_blocks),
                                     static_cast<double>(c.floor_min_blocks), c.floor_percentile,
                                     budget_per_hour, exceed_shape};
    {
        std::lock_guard<std::mutex> lock(mutex);
        const auto it = cache.find(key);
        if (it != cache.end()) return it->second;
    }
    // Per-bin false-alarm probability per decision (one per hop: the overlapping blocks are
    // counted as if independent, the conservative side) for the hourly budget over the band.
    const double decisions_per_s = c.sample_rate_hz / static_cast<double>(c.hop);
    const double target = budget_per_hour / 3600.0 /
                          (decisions_per_s * static_cast<double>(bins));
    const double p = c.floor_percentile;
    std::vector<double> table(c.floor_history_blocks + 1, 0.0);
    for (size_t depth = std::max<size_t>(1, c.floor_min_blocks); depth <= c.floor_history_blocks;
         ++depth) {
        // The floor is an order statistic of `depth` blocks: its relative spread (asymptotic
        // quantile variance), folded into the exceedance as a normal error on the floor.
        const double spread =
            std::sqrt(p * (1.0 - p) / static_cast<double>(depth)) / (density * unit_q);
        auto tail = [&](double x) {
            double num = 0.0, den = 0.0;
            for (int i = -60; i <= 60; ++i) {
                const double e = static_cast<double>(i) / 10.0;  // -6 .. 6 sigma
                const double weight = std::exp(-0.5 * e * e);
                const double floor_scale = std::max(0.05, 1.0 + spread * e);
                num += weight * SpectralCarrierSense::gammaQ(exceed_shape, exceed_shape * x * floor_scale);
                den += weight;
            }
            return num / den;
        };
        double lo = 1.0, hi = 1000.0;
        for (int i = 0; i < 60; ++i) {
            const double mid = std::sqrt(lo * hi);
            if (tail(mid) > target) lo = mid; else hi = mid;
        }
        table[depth] = hi;
    }
    std::lock_guard<std::mutex> lock(mutex);
    cache.emplace(key, table);
    return table;
}

// The power correlation of two Hann periodograms of white Gaussian noise, `offset` samples apart in
// time and `j` bins apart in frequency: |sum w[n] w[n + offset] e^(-i 2 pi j n / N)|^2 / (sum w^2)^2
// (the squared magnitude of the two bins' complex correlation).
double periodogramPowerCorrelation(const std::vector<float>& w, size_t offset, size_t j) {
    const size_t n = w.size();
    double w2 = 0.0;
    for (float v : w) w2 += static_cast<double>(v) * v;
    double re = 0.0, im = 0.0;
    for (size_t i = 0; i + offset < n; ++i) {
        const double p = static_cast<double>(w[i]) * w[i + offset];
        const double a = -2.0 * kPi * static_cast<double>(j) * static_cast<double>(i) / static_cast<double>(n);
        re += p * std::cos(a);
        im += p * std::sin(a);
    }
    return (re * re + im * im) / (w2 * w2);
}

// The variance of a sum of `bins` adjacent unit-mean bin powers whose correlation j bins apart is
// corr[j]: sum over pairs.
double varianceOfSum(const std::vector<double>& corr, size_t bins) {
    double v = static_cast<double>(bins) * corr[0];
    for (size_t j = 1; j < corr.size() && j < bins; ++j) {
        v += 2.0 * static_cast<double>(bins - j) * corr[j];
    }
    return v;
}

// x with P(G > x) = target for G ~ Gamma(shape, scale 1 / shape) (mean 1).
double unitGammaUpperQuantile(double shape, double target) {
    double lo = 1.0, hi = 50.0;
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (SpectralCarrierSense::gammaQ(shape, shape * mid) > target) lo = mid; else hi = mid;
    }
    return hi;
}

}  // namespace

double SpectralCarrierSense::gammaQ(double a, double x) {
    if (x <= 0.0) return 1.0;
    if (x < a + 1.0) return 1.0 - gammaPSeries(a, x);
    return gammaQContinuedFraction(a, x);
}

SpectralCarrierSense::SpectralCarrierSense(SpectralCarrierSenseConfig config)
    : config_(config) {
    const size_t n = config_.fft_size;
    fft_ = std::make_unique<FFT>(n);
    window_.resize(n);
    for (size_t i = 0; i < n; ++i) {
        window_[i] = static_cast<float>(0.5 - 0.5 * std::cos(2.0 * kPi * static_cast<double>(i) /
                                                             static_cast<double>(n)));
    }
    windowed_.resize(n);
    spectrum_.resize(n / 2 + 1);

    const double bin_hz = config_.sample_rate_hz / static_cast<double>(n);
    bin_lo_ = static_cast<size_t>(std::ceil(config_.band_low_hz / bin_hz));
    bin_hi_ = std::min(n / 2, static_cast<size_t>(std::floor(config_.band_high_hz / bin_hz)) + 1);
    const size_t bins = bandBins();

    // The in-band filter's power response at each bin (its DTFT; exact by Parseval for an N-point
    // periodogram of a filter shorter than N), and the learned range: its support, at least the
    // decision band.
    double w2_sum = 0.0;
    for (float w : window_) w2_sum += static_cast<double>(w) * w;
    {
        const std::vector<float>& h = in_band::coefficients(static_cast<double>(config_.sample_rate_hz));
        std::vector<double> response(n / 2 + 1, 0.0);
        double peak = 0.0;
        for (size_t k = 0; k <= n / 2; ++k) {
            double re = 0.0, im = 0.0;
            for (size_t i = 0; i < h.size(); ++i) {
                const double ph = 2.0 * kPi * static_cast<double>(k * i) / static_cast<double>(n);
                re += static_cast<double>(h[i]) * std::cos(ph);
                im -= static_cast<double>(h[i]) * std::sin(ph);
            }
            response[k] = re * re + im * im;
            peak = std::max(peak, response[k]);
        }
        learn_hi_ = bin_hi_;
        for (size_t k = 0; k <= n / 2; ++k) {
            if (response[k] > kInBandSupportRatio * peak) learn_hi_ = std::max(learn_hi_, k + 1);
        }
        in_band_weight_.assign(learn_hi_, 0.0);
        for (size_t k = 0; k < learn_hi_; ++k) {
            // A real signal's bin k and N - k: DC and Nyquist once, every other bin twice.
            const double c = (k == 0 || 2 * k == n) ? 1.0 : 2.0;
            in_band_weight_[k] = c * response[k] / (static_cast<double>(n) * w2_sum);
        }
    }

    // Welch: overlapping periodograms of noise are correlated, rho_j = (sum w[i] w[i + j hop])^2 /
    // (sum w^2)^2, and the average of B of them is Gamma with shape B / (1 + 2 sum (1 - j/B) rho_j).
    double w2 = 0.0;
    for (float w : window_) w2 += static_cast<double>(w) * w;
    const size_t frames = config_.block_frames;
    double correlation = 0.0;
    for (size_t j = 1; j < frames && j * config_.hop < n; ++j) {
        double c = 0.0;
        for (size_t i = 0; i + j * config_.hop < n; ++i) {
            c += static_cast<double>(window_[i]) * window_[i + j * config_.hop];
        }
        const double rho = (c * c) / (w2 * w2);
        correlation += (1.0 - static_cast<double>(j) / static_cast<double>(frames)) * rho;
    }
    shape_ = static_cast<double>(frames) / (1.0 + 2.0 * correlation);

    const double p = config_.floor_percentile;
    quantile_unit_ = unitGammaQuantile(shape_, p);
    noise_lower_ratio_ = static_cast<float>(unitGammaQuantile(shape_, kNoiseLowerTail));
    const double density = unitGammaPdf(shape_, quantile_unit_);
    quantile_density_ = density;

    const double per_bin_budget = kPerBinBudgetShare * config_.false_busy_per_hour;
    thresholds_ = thresholdTable(config_, shape_, quantile_unit_, density, bins, per_bin_budget);
    // One Hann periodogram of Gaussian noise is exponential in every bin (shape 1).
    activity_thresholds_ = thresholdTable(config_, 1.0, quantile_unit_, density, bins, per_bin_budget);
    activity_hang_ms_ = static_cast<uint32_t>(
        std::ceil(2.0 * static_cast<double>(config_.hop) * 1000.0 / config_.sample_rate_hz));

    // The band test's noise law: the bins' power correlation within one periodogram, and within the
    // block average (every pair of its frames, `d` hops apart, weighted by how many pairs are). A pure
    // function of the geometry, computed once per geometry.
    {
        static std::mutex mutex;
        static std::map<std::vector<size_t>, std::pair<std::vector<double>, std::vector<double>>> cache;
        const std::vector<size_t> key = {n, config_.hop, frames};
        std::lock_guard<std::mutex> lock(mutex);
        auto it = cache.find(key);
        if (it == cache.end()) {
            std::vector<double> frame_corr(kMaxCorrelatedBins + 1, 0.0);
            std::vector<double> block_corr(kMaxCorrelatedBins + 1, 0.0);
            const double f = static_cast<double>(frames);
            for (size_t j = 0; j <= kMaxCorrelatedBins; ++j) {
                frame_corr[j] = periodogramPowerCorrelation(window_, 0, j);
                double block = f * frame_corr[j];
                for (size_t d = 1; d < frames && d * config_.hop < n; ++d) {
                    block += 2.0 * (f - static_cast<double>(d)) *
                             periodogramPowerCorrelation(window_, d * config_.hop, j);
                }
                block_corr[j] = block / (f * f);
            }
            it = cache.emplace(key, std::make_pair(std::move(frame_corr), std::move(block_corr))).first;
        }
        frame_bin_corr_ = it->second.first;
        block_bin_corr_ = it->second.second;
    }
    band_target_ = kBandBudgetShare * config_.false_busy_per_hour / 3600.0 /
                   (config_.sample_rate_hz / static_cast<double>(config_.hop));
    // Per-bin arrays span the learned bins; passband_ marks the decision band's summed bins.
    const size_t learned = learn_hi_;
    passband_.assign(learned, 0);
    for (size_t k = bin_lo_; k < bin_hi_; ++k) passband_[k] = 1;
    band_bins_ = bins;
    band_noise_.reserve(config_.floor_history_blocks);

    frame_power_.assign(frames * learned, 0.0f);
    frame_silent_.assign(frames, 1);
    block_mean_.assign(learned, 0.0f);
    history_.assign(learned * config_.floor_history_blocks, 0.0f);
    history_count_.assign(learned, 0);
    history_slot_.assign(learned, 0);
    outside_since_ms_.assign(learned, -1);
    floor_.assign(learned, 0.0f);
    raw_floor_.assign(learned, 0.0f);
    scratch_.reserve(std::max(learned, config_.floor_history_blocks));
    pending_.reserve(n);
}

SpectralCarrierSense::~SpectralCarrierSense() = default;

double SpectralCarrierSense::thresholdFor(size_t history_blocks) const {
    if (history_blocks >= thresholds_.size()) history_blocks = thresholds_.size() - 1;
    return thresholds_[history_blocks];
}

double SpectralCarrierSense::bandFrameShape(size_t bins) const {
    if (bins == 0) return 0.0;
    const double w = static_cast<double>(bins);
    return w * w / varianceOfSum(frame_bin_corr_, bins);
}

double SpectralCarrierSense::bandBlockShape(size_t bins) const {
    if (bins == 0) return 0.0;
    const double w = static_cast<double>(bins);
    return w * w / varianceOfSum(block_bin_corr_, bins);
}

// The band test's thresholds for the passband, the shallowest floor history in it and the band's
// measured noise law (on the observe thread, once a block).
void SpectralCarrierSense::updateBandThresholds() {
    if (band_bins_ < 2) {
        band_block_threshold_ = band_frame_threshold_ = std::numeric_limits<double>::infinity();
        band_law_bins_ = 0;
        return;
    }
    size_t depth = config_.floor_history_blocks;
    for (size_t k = 0; k < passband_.size(); ++k) {
        if (passband_[k]) depth = std::min(depth, history_count_[k]);
    }
    depth = std::max(depth, std::max<size_t>(1, config_.floor_min_blocks));
    // Relative variances of the sum over its mean: the bins' sampling noise, and the floors'
    // estimation spread (each floor an order statistic of `depth` blocks; their errors correlate
    // across bins as the blocks they come from do).
    const double frame_var = 1.0 / bandFrameShape(band_bins_);
    const double block_var = 1.0 / bandBlockShape(band_bins_);
    const double p = config_.floor_percentile;
    const double spread = std::sqrt(p * (1.0 - p) / static_cast<double>(depth)) /
                          (quantile_density_ * quantile_unit_);
    const double floor_var = spread * spread * shape_ * block_var;
    // What the band's own noise blocks show beyond that law: a level that wanders.
    double excess = 0.0;
    if (band_noise_.size() >= config_.floor_min_blocks) {
        double mean = 0.0;
        for (double r : band_noise_) mean += r;
        mean /= static_cast<double>(band_noise_.size());
        double var = 0.0;
        for (double r : band_noise_) var += (r - mean) * (r - mean);
        var /= static_cast<double>(band_noise_.size() - 1);
        if (mean > 0.0) excess = std::max(0.0, var / (mean * mean) - (block_var + floor_var));
    }
    // A threshold moves with the square root of the variance: recomputed when the variance moves 2 %
    // (the threshold ~0.3 %), not on every block of the observe thread.
    const double total = block_var + floor_var + excess;
    if (band_bins_ == band_law_bins_ &&
        std::fabs(total - band_law_var_) <= 0.02 * band_law_var_) {
        return;
    }
    band_law_bins_ = band_bins_;
    band_law_var_ = total;
    band_block_threshold_ = unitGammaUpperQuantile(1.0 / total, band_target_);
    band_frame_threshold_ = unitGammaUpperQuantile(1.0 / (frame_var + floor_var + excess), band_target_);
    band_noise_lower_ = unitGammaQuantile(1.0 / total, kNoiseLowerTail);
    band_noise_median_ = unitGammaQuantile(1.0 / total, 0.5);
}

double SpectralCarrierSense::activityThresholdFor(size_t history_blocks) const {
    if (history_blocks >= activity_thresholds_.size()) history_blocks = activity_thresholds_.size() - 1;
    return activity_thresholds_[history_blocks];
}

void SpectralCarrierSense::observe(const float* samples, size_t count, uint64_t end_sample) {
    if (samples == nullptr || count == 0) return;
    const uint64_t first = end_sample >= count ? end_sample - count : 0;
    // At most one frame is held between frames: a caller may hand over a whole recording at once.
    size_t at = 0;
    while (at < count) {
        const size_t take = std::min(config_.fft_size - pending_.size(), count - at);
        pending_.insert(pending_.end(), samples + at, samples + at + take);
        at += take;
        if (pending_.size() == config_.fft_size) {
            processFrame(pending_.data(), StationClock::samplesToMs(static_cast<int64_t>(first + at)));
            pending_.erase(pending_.begin(), pending_.begin() + static_cast<std::ptrdiff_t>(config_.hop));
        }
    }
}

void SpectralCarrierSense::processFrame(const float* frame, int64_t now_ms) {
    const size_t n = config_.fft_size;
    const size_t learned = learn_hi_;
    const size_t frames = config_.block_frames;

    bool silent = true;
    for (size_t i = 0; i < n; ++i) {
        if (frame[i] != 0.0f) silent = false;
        windowed_[i] = frame[i] * window_[i];
    }
    fft_->forwardReal(windowed_.data(), spectrum_.data());
    float* power = frame_power_.data() + frame_slot_ * learned;
    for (size_t k = 0; k < learned; ++k) power[k] = std::norm(spectrum_[k]);
    // The single-frame test: this periodogram alone over the floors, in some bin or over the band.
    if (!silent && ready_.load(std::memory_order_relaxed)) {
        bool hit = false;
        double band = 0.0;
        for (size_t k = bin_lo_; k < bin_hi_; ++k) {
            const double ratio = static_cast<double>(power[k]) / static_cast<double>(floor_[k]);
            if (ratio > activity_thresholds_[history_count_[k]]) hit = true;
            if (passband_[k]) band += ratio;
        }
        if (band > band_frame_threshold_ * static_cast<double>(band_bins_)) hit = true;
        if (hit) last_activity_ms_.store(now_ms, std::memory_order_relaxed);
    }
    frame_silent_[frame_slot_] = silent ? 1 : 0;
    frame_slot_ = (frame_slot_ + 1) % frames;
    ++frames_seen_;
    if (frames_seen_ < frames) return;

    // A blanked stretch (this station keyed in a simulator: exact zeros) is neither a decision nor
    // noise to learn.
    for (uint8_t s : frame_silent_) {
        if (s) return;
    }
    for (size_t k = 0; k < learned; ++k) {
        double sum = 0.0;
        for (size_t f = 0; f < frames; ++f) sum += frame_power_[f * learned + k];
        block_mean_[k] = static_cast<float>(sum / static_cast<double>(frames));
    }

    block_band_hit_ = false;
    if (ready_.load(std::memory_order_relaxed)) {
        // Every block is decided (a strong signal that ducks a rig's AGC is still a signal).
        float peak = 0.0f;
        double peak_threshold = 0.0;
        bool hit = false;
        double band = 0.0;
        for (size_t k = bin_lo_; k < bin_hi_; ++k) {
            const float ratio = block_mean_[k] / floor_[k];
            const double threshold = thresholds_[history_count_[k]];
            if (ratio > peak) {
                peak = ratio;
                peak_threshold = threshold;
            }
            if (ratio > threshold) hit = true;
            if (passband_[k]) band += static_cast<double>(ratio);
        }
        block_band_ratio_ = band_bins_ > 0 ? band / static_cast<double>(band_bins_) : 0.0;
        block_band_hit_ = block_band_ratio_ > band_block_threshold_;
        if (block_band_hit_) band_hit_since_learn_ = true;
        last_peak_ratio_.store(peak, std::memory_order_relaxed);
        last_threshold_.store(static_cast<float>(peak_threshold), std::memory_order_relaxed);
        last_band_ratio_.store(static_cast<float>(block_band_ratio_), std::memory_order_relaxed);
        last_band_threshold_.store(static_cast<float>(band_block_threshold_), std::memory_order_relaxed);
        if (hit || block_band_hit_) last_hit_ms_.store(now_ms, std::memory_order_relaxed);
    }

    if (frames_seen_ % frames == 0) learn(now_ms);  // the floor learns from non-overlapping blocks
}

void SpectralCarrierSense::learn(int64_t now_ms) {
    const size_t bins = bandBins();
    const size_t learned = learn_hi_;
    const size_t depth = config_.floor_history_blocks;
    const size_t min_depth = config_.floor_min_blocks;
    // A signal episode over the band: from a block the band test calls signal until the band reads
    // under its noise law's median - a transmission still on the air never does, even one that the
    // busy threshold misses now and then (censoring with hysteresis: a weak key-down's missed blocks
    // are no noise to learn). No bin learns in an episode - until it has lasted longer than any
    // key-down: then it is the band's new level, learned in every bin until the band reads it as
    // noise again (as one bin's new level is).
    const bool was_episode = band_signal_since_ms_ >= 0;
    if (!ready_.load(std::memory_order_relaxed)) {
        band_signal_since_ms_ = -1;
    } else if (!was_episode) {
        if (band_hit_since_learn_) band_signal_since_ms_ = now_ms;
    } else if (!band_hit_since_learn_ && block_band_ratio_ < band_noise_median_) {
        band_signal_since_ms_ = -1;
    }
    band_hit_since_learn_ = false;
    const bool episode = band_signal_since_ms_ >= 0;
    const bool band_relearn = episode &&
        now_ms - band_signal_since_ms_ >= static_cast<int64_t>(config_.relearn_ms);
    const bool band_holds = episode && !band_relearn;
    if (ready_.load(std::memory_order_relaxed) && !was_episode && !episode &&
        block_band_ratio_ >= band_noise_lower_) {
        // The band statistic of a noise block, against the floors it was decided on (over the law's
        // 1 % lower quantile, as a bin's: a muted or ducked input is not the band's noise).
        if (band_noise_.size() < config_.floor_history_blocks) {
            band_noise_.push_back(block_band_ratio_);
        } else {
            band_noise_[band_noise_slot_] = block_band_ratio_;
            band_noise_slot_ = (band_noise_slot_ + 1) % config_.floor_history_blocks;
        }
    }
    bool all_ready = true;
    for (size_t k = 0; k < learned; ++k) {
        // No floor yet, or the band's new level: take what the band gives.
        bool admit = history_count_[k] < min_depth || band_relearn;
        if (!admit) {
            const float ratio = block_mean_[k] / floor_[k];
            const bool noise = ratio >= noise_lower_ratio_ &&
                               ratio <= thresholds_[history_count_[k]];
            if (noise) {
                outside_since_ms_[k] = -1;
                admit = !band_holds;
            } else {
                if (outside_since_ms_[k] < 0) outside_since_ms_[k] = now_ms;
                // Outside longer than any key-down: the band's new level. Learned until the floor
                // reads it as noise again (the timer resets only then).
                admit = now_ms - outside_since_ms_[k] >= static_cast<int64_t>(config_.relearn_ms);
            }
        }
        if (admit) {
            float* ring = history_.data() + k * depth;
            ring[history_slot_[k]] = block_mean_[k];
            history_slot_[k] = (history_slot_[k] + 1) % depth;
            history_count_[k] = std::min(history_count_[k] + 1, depth);
            const size_t count = history_count_[k];
            // floor_ (the busy tests' reference) is the rank floor(p n) order statistic the
            // thresholds were derived for. raw_floor_ (the in-band noise power, noiseFloorShape) is
            // the noise law's p quantile read without that rank's bias: past min_depth the bin holds
            // the law truncated under its kNoiseLowerTail quantile (the admission test), and the
            // k-th smallest of n sits at F = k / (n + 1) on average, so it is the order statistic at
            // k = p_t (n + 1), p_t the percentile on the truncated law, between its neighbours. The
            // rank floor(p n) read the in-band noise +0.1 dB high (rank 14 of 48 sits at F = 0.306,
            // the truncation adds as much; BUG-NOISE-FLOOR-ORDER-STATISTIC, SnrTruth). Moving the
            // busy reference with it tripled the noise-only false busies (13 against the budget's 4
            // in 2400 s, CTest SpectralCarrierSense): the thresholds lean on that bias
            // (BUG-CS-THRESHOLD-LEANS-ON-FLOOR-BIAS).
            const size_t rank = std::min(count - 1, static_cast<size_t>(config_.floor_percentile *
                                                                        static_cast<double>(count)));
            const double p = config_.floor_percentile;
            const double pt = count >= min_depth ? (p - kNoiseLowerTail) / (1.0 - kNoiseLowerTail) : p;
            const double at = std::clamp(pt * static_cast<double>(count + 1) - 1.0, 0.0,
                                         static_cast<double>(count - 1));
            const size_t lo = static_cast<size_t>(at);
            scratch_.assign(ring, ring + count);
            std::nth_element(scratch_.begin(), scratch_.begin() + static_cast<std::ptrdiff_t>(lo),
                             scratch_.end());
            const double x_lo = scratch_[lo];
            const double x_next = lo + 1 < count
                                      ? static_cast<double>(*std::min_element(
                                            scratch_.begin() + static_cast<std::ptrdiff_t>(lo + 1),
                                            scratch_.end()))
                                      : x_lo;
            std::nth_element(scratch_.begin(), scratch_.begin() + static_cast<std::ptrdiff_t>(rank),
                             scratch_.end());
            floor_[k] = static_cast<float>(scratch_[rank] / quantile_unit_);
            raw_floor_[k] = static_cast<float>(
                (x_lo + (at - static_cast<double>(lo)) * (x_next - x_lo)) / quantile_unit_);
        }
        if (k >= bin_lo_ && k < bin_hi_ && history_count_[k] < min_depth) all_ready = false;
    }
    // Decision-band floors this far under the band's median are outside the receiver's passband:
    // held there (the learned bins outside the decision band keep their own floors).
    scratch_.assign(floor_.begin() + static_cast<std::ptrdiff_t>(bin_lo_),
                    floor_.begin() + static_cast<std::ptrdiff_t>(bin_hi_));
    std::nth_element(scratch_.begin(), scratch_.begin() + static_cast<std::ptrdiff_t>(bins / 2),
                     scratch_.end());
    const float stopband = std::max(scratch_[bins / 2] * kStopbandFloorRatio,
                                    std::numeric_limits<float>::min());
    band_bins_ = 0;
    for (size_t k = bin_lo_; k < bin_hi_; ++k) {
        passband_[k] = floor_[k] > stopband ? 1 : 0;  // a held floor is outside the receiver's filter
        band_bins_ += passband_[k];
        floor_[k] = std::max(floor_[k], stopband);
    }

    if (all_ready) ready_.store(true, std::memory_order_relaxed);
    updateBandThresholds();
    if (ready_.load(std::memory_order_relaxed)) {
        auto shape = std::make_shared<NoiseFloorShape>();
        shape->bin_hz = config_.sample_rate_hz / static_cast<double>(config_.fft_size);
        shape->first_hz = static_cast<double>(bin_lo_) * shape->bin_hz;
        shape->fft_size = config_.fft_size;
        shape->floor.assign(floor_.begin() + static_cast<std::ptrdiff_t>(bin_lo_),
                            floor_.begin() + static_cast<std::ptrdiff_t>(bin_hi_));
        double in_band = 0.0;
        for (size_t k = 0; k < learned; ++k) {
            in_band += in_band_weight_[k] * static_cast<double>(raw_floor_[k]);
        }
        shape->in_band_power = in_band;
        std::lock_guard<std::mutex> lock(floor_shape_mutex_);
        floor_shape_ = std::move(shape);
    }
}

std::shared_ptr<const NoiseFloorShape> SpectralCarrierSense::noiseFloorShape() const {
    std::lock_guard<std::mutex> lock(floor_shape_mutex_);
    return floor_shape_;
}

bool SpectralCarrierSense::busy(uint64_t now_sample) const {
    if (!ready_.load(std::memory_order_relaxed)) return false;
    const int64_t last = last_hit_ms_.load(std::memory_order_relaxed);
    if (last == kNever) return false;
    return StationClock::samplesToMs(static_cast<int64_t>(now_sample)) - last <
           static_cast<int64_t>(config_.hang_ms);
}

bool SpectralCarrierSense::active(uint64_t now_sample) const {
    if (!ready_.load(std::memory_order_relaxed)) return false;
    const int64_t last = last_activity_ms_.load(std::memory_order_relaxed);
    if (last == kNever) return false;
    return StationClock::samplesToMs(static_cast<int64_t>(now_sample)) - last <
           static_cast<int64_t>(activity_hang_ms_);
}

bool SpectralCarrierSense::idleFor(uint32_t guard_ms, uint64_t now_sample) const {
    const int64_t last = last_hit_ms_.load(std::memory_order_relaxed);
    if (last == kNever) return true;
    const int64_t quiet = std::max<int64_t>(guard_ms, config_.hang_ms);
    return StationClock::samplesToMs(static_cast<int64_t>(now_sample)) - last >= quiet;
}

}  // namespace ultra::audio
