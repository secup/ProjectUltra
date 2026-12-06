// spectral_carrier_sense.cpp - see the header (INV-CS-SPECTRAL-001).

#include "audio/spectral_carrier_sense.hpp"

#include "ultra/dsp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>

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

// The threshold by history depth: a pure function of the configuration, computed once per
// configuration (every ModemEngine builds one detector).
std::vector<double> thresholdTable(const SpectralCarrierSenseConfig& c, double shape, double unit_q,
                                   double density, size_t bins) {
    static std::mutex mutex;
    static std::map<std::vector<double>, std::vector<double>> cache;
    const std::vector<double> key = {c.sample_rate_hz, static_cast<double>(c.fft_size),
                                     static_cast<double>(c.hop), static_cast<double>(c.block_frames),
                                     static_cast<double>(bins), static_cast<double>(c.floor_history_blocks),
                                     static_cast<double>(c.floor_min_blocks), c.floor_percentile,
                                     c.false_busy_per_hour};
    {
        std::lock_guard<std::mutex> lock(mutex);
        const auto it = cache.find(key);
        if (it != cache.end()) return it->second;
    }
    // Per-bin false-alarm probability per decision (one per hop: the overlapping blocks are
    // counted as if independent, the conservative side) for the hourly budget over the band.
    const double decisions_per_s = c.sample_rate_hz / static_cast<double>(c.hop);
    const double target = c.false_busy_per_hour / 3600.0 /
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
                num += weight * SpectralCarrierSense::gammaQ(shape, shape * x * floor_scale);
                den += weight;
            }
            return num / den;
        };
        double lo = 1.0, hi = 500.0;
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

    thresholds_ = thresholdTable(config_, shape_, quantile_unit_, density, bins);

    frame_power_.assign(frames * bins, 0.0f);
    frame_silent_.assign(frames, 1);
    block_mean_.assign(bins, 0.0f);
    history_.assign(bins * config_.floor_history_blocks, 0.0f);
    history_count_.assign(bins, 0);
    history_slot_.assign(bins, 0);
    outside_since_ms_.assign(bins, -1);
    floor_.assign(bins, 0.0f);
    scratch_.reserve(std::max(bins, config_.floor_history_blocks));
    pending_.reserve(n);
}

SpectralCarrierSense::~SpectralCarrierSense() = default;

double SpectralCarrierSense::thresholdFor(size_t history_blocks) const {
    if (history_blocks >= thresholds_.size()) history_blocks = thresholds_.size() - 1;
    return thresholds_[history_blocks];
}

int64_t SpectralCarrierSense::toMs(Clock::time_point t) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(t.time_since_epoch()).count();
}

void SpectralCarrierSense::observe(const float* samples, size_t count, Clock::time_point now) {
    if (samples == nullptr || count == 0) return;
    // At most one frame is held between frames: a caller may hand over a whole recording at once.
    size_t at = 0;
    while (at < count) {
        const size_t take = std::min(config_.fft_size - pending_.size(), count - at);
        pending_.insert(pending_.end(), samples + at, samples + at + take);
        at += take;
        if (pending_.size() == config_.fft_size) {
            processFrame(pending_.data(), now);
            pending_.erase(pending_.begin(), pending_.begin() + static_cast<std::ptrdiff_t>(config_.hop));
        }
    }
}

void SpectralCarrierSense::processFrame(const float* frame, Clock::time_point now) {
    const size_t n = config_.fft_size;
    const size_t bins = bandBins();
    const size_t frames = config_.block_frames;

    bool silent = true;
    for (size_t i = 0; i < n; ++i) {
        if (frame[i] != 0.0f) silent = false;
        windowed_[i] = frame[i] * window_[i];
    }
    fft_->forwardReal(windowed_.data(), spectrum_.data());
    float* power = frame_power_.data() + frame_slot_ * bins;
    for (size_t k = 0; k < bins; ++k) power[k] = std::norm(spectrum_[bin_lo_ + k]);
    frame_silent_[frame_slot_] = silent ? 1 : 0;
    frame_slot_ = (frame_slot_ + 1) % frames;
    ++frames_seen_;
    if (frames_seen_ < frames) return;

    // A blanked stretch (this station keyed in a simulator: exact zeros) is neither a decision nor
    // noise to learn.
    for (uint8_t s : frame_silent_) {
        if (s) return;
    }
    for (size_t k = 0; k < bins; ++k) {
        double sum = 0.0;
        for (size_t f = 0; f < frames; ++f) sum += frame_power_[f * bins + k];
        block_mean_[k] = static_cast<float>(sum / static_cast<double>(frames));
    }

    const int64_t now_ms = toMs(now);
    if (ready_.load(std::memory_order_relaxed)) {
        // Every block is decided (a strong signal that ducks a rig's AGC is still a signal).
        float peak = 0.0f;
        double peak_threshold = 0.0;
        bool hit = false;
        for (size_t k = 0; k < bins; ++k) {
            const float ratio = block_mean_[k] / floor_[k];
            const double threshold = thresholds_[history_count_[k]];
            if (ratio > peak) {
                peak = ratio;
                peak_threshold = threshold;
            }
            if (ratio > threshold) hit = true;
        }
        last_peak_ratio_.store(peak, std::memory_order_relaxed);
        last_threshold_.store(static_cast<float>(peak_threshold), std::memory_order_relaxed);
        if (hit) last_hit_ms_.store(now_ms, std::memory_order_relaxed);
    }

    if (frames_seen_ % frames == 0) learn(now_ms);  // the floor learns from non-overlapping blocks
}

void SpectralCarrierSense::learn(int64_t now_ms) {
    const size_t bins = bandBins();
    const size_t depth = config_.floor_history_blocks;
    const size_t min_depth = config_.floor_min_blocks;
    bool all_ready = true;
    for (size_t k = 0; k < bins; ++k) {
        bool admit = history_count_[k] < min_depth;  // no floor yet: take what the band gives
        if (!admit) {
            const float ratio = block_mean_[k] / floor_[k];
            const bool noise = ratio >= noise_lower_ratio_ &&
                               ratio <= thresholds_[history_count_[k]];
            if (noise) {
                outside_since_ms_[k] = -1;
                admit = true;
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
            const size_t rank = std::min(count - 1, static_cast<size_t>(config_.floor_percentile *
                                                                        static_cast<double>(count)));
            scratch_.assign(ring, ring + count);
            std::nth_element(scratch_.begin(), scratch_.begin() + static_cast<std::ptrdiff_t>(rank),
                             scratch_.end());
            floor_[k] = static_cast<float>(scratch_[rank] / quantile_unit_);
        }
        if (history_count_[k] < min_depth) all_ready = false;
    }
    // Floors this far under the band's median are outside the receiver's passband: held there.
    scratch_ = floor_;
    std::nth_element(scratch_.begin(), scratch_.begin() + static_cast<std::ptrdiff_t>(bins / 2),
                     scratch_.end());
    const float stopband = std::max(scratch_[bins / 2] * kStopbandFloorRatio,
                                    std::numeric_limits<float>::min());
    for (float& f : floor_) f = std::max(f, stopband);

    if (all_ready) ready_.store(true, std::memory_order_relaxed);
}

bool SpectralCarrierSense::busy(Clock::time_point now) const {
    if (!ready_.load(std::memory_order_relaxed)) return false;
    const int64_t last = last_hit_ms_.load(std::memory_order_relaxed);
    if (last == std::numeric_limits<int64_t>::min()) return false;
    return toMs(now) - last < static_cast<int64_t>(config_.hang_ms);
}

bool SpectralCarrierSense::idleFor(std::chrono::milliseconds guard, Clock::time_point now) const {
    const int64_t last = last_hit_ms_.load(std::memory_order_relaxed);
    if (last == std::numeric_limits<int64_t>::min()) return true;
    const int64_t quiet = std::max<int64_t>(guard.count(), config_.hang_ms);
    return toMs(now) - last >= quiet;
}

}  // namespace ultra::audio
