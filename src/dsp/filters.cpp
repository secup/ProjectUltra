#include "ultra/dsp.hpp"
#define _USE_MATH_DEFINES
#include <algorithm>
#include <cmath>
#include <numeric>

// M_PI may not be defined on MSVC even with _USE_MATH_DEFINES if cmath was included earlier
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace ultra {

// ============ FIR Filter ============

FIRFilter::FIRFilter(std::vector<Sample> coeffs)
    : coeffs_(std::move(coeffs))
    , delay_line_(coeffs_.size(), 0)
    , delay_idx_(0) {}

FIRFilter FIRFilter::lowpass(size_t taps, float cutoff, float sample_rate) {
    std::vector<Sample> coeffs(taps);
    float fc = cutoff / sample_rate;
    int M = (taps - 1) / 2;

    for (int n = 0; n < static_cast<int>(taps); ++n) {
        if (n == M) {
            coeffs[n] = 2.0f * fc;
        } else {
            float x = M_PI * (n - M);
            coeffs[n] = std::sin(2.0f * fc * x) / x;
        }
        // Apply Hamming window
        coeffs[n] *= 0.54f - 0.46f * std::cos(2.0f * M_PI * n / (taps - 1));
    }

    // Normalize
    float sum = std::accumulate(coeffs.begin(), coeffs.end(), 0.0f);
    for (auto& c : coeffs) c /= sum;

    return FIRFilter(std::move(coeffs));
}

double inBandNoiseBandwidthHz(double sample_rate) {
    // The reference FIR's sum h^2 (its response to a unit impulse), cached per rate.
    static thread_local double cached_rate = 0.0;
    static thread_local double cached_bw = 0.0;
    if (sample_rate == cached_rate && cached_bw > 0.0) return cached_bw;
    FIRFilter f = FIRFilter::bandpass(kInBandFirTaps, kInBandLowHz, kInBandHighHz,
                                      static_cast<float>(sample_rate));
    double s2 = 0.0;
    for (size_t i = 0; i < kInBandFirTaps; ++i) {
        const double h = f.process(i == 0 ? 1.0f : 0.0f);
        s2 += h * h;
    }
    cached_rate = sample_rate;
    cached_bw = s2 * sample_rate / 2.0;
    return cached_bw;
}

FIRFilter FIRFilter::bandpass(size_t taps, float low, float high, float sample_rate) {
    std::vector<Sample> coeffs(taps);
    float fc_low = low / sample_rate;
    float fc_high = high / sample_rate;
    int M = (taps - 1) / 2;

    for (int n = 0; n < static_cast<int>(taps); ++n) {
        if (n == M) {
            coeffs[n] = 2.0f * (fc_high - fc_low);
        } else {
            float x = M_PI * (n - M);
            coeffs[n] = (std::sin(2.0f * fc_high * x) - std::sin(2.0f * fc_low * x)) / x;
        }
        // Apply Blackman window for better stopband
        float w = 2.0f * M_PI * n / (taps - 1);
        coeffs[n] *= 0.42f - 0.5f * std::cos(w) + 0.08f * std::cos(2.0f * w);
    }

    return FIRFilter(std::move(coeffs));
}

Sample FIRFilter::process(Sample in) {
    delay_line_[delay_idx_] = in;

    Sample out = 0;
    size_t j = delay_idx_;
    for (size_t i = 0; i < coeffs_.size(); ++i) {
        out += coeffs_[i] * delay_line_[j];
        if (j == 0) j = coeffs_.size();
        --j;
    }

    delay_idx_ = (delay_idx_ + 1) % coeffs_.size();
    return out;
}

Samples FIRFilter::process(SampleSpan in) {
    Samples out(in.size());
    for (size_t i = 0; i < in.size(); ++i) {
        out[i] = process(in[i]);
    }
    return out;
}

void FIRFilter::reset() {
    std::fill(delay_line_.begin(), delay_line_.end(), 0);
    delay_idx_ = 0;
}

// ============ NCO ============

NCO::NCO(float frequency, float sample_rate)
    : phase_inc_(2.0f * M_PI * frequency / sample_rate)
    , sample_rate_(sample_rate) {}

Complex NCO::next() {
    Complex out(std::cos(phase_), std::sin(phase_));
    phase_ += phase_inc_;
    if (phase_ > 2.0f * M_PI) phase_ -= 2.0f * M_PI;
    if (phase_ < 0) phase_ += 2.0f * M_PI;
    return out;
}

void NCO::setFrequency(float freq) {
    phase_inc_ = 2.0f * M_PI * freq / sample_rate_;
}

void NCO::reset() {
    phase_ = 0;
}

// ============ Hilbert Transform ============

HilbertTransform::HilbertTransform(size_t taps) {
    // Must be odd
    if (taps % 2 == 0) ++taps;

    coeffs_.resize(taps);
    delay_samples_ = (taps - 1) / 2;

    // Generate Hilbert transformer coefficients
    int M = (taps - 1) / 2;
    for (int n = 0; n < static_cast<int>(taps); ++n) {
        int k = n - M;
        if (k == 0) {
            coeffs_[n] = 0;
        } else if (k % 2 != 0) {
            coeffs_[n] = 2.0f / (M_PI * k);
        } else {
            coeffs_[n] = 0;
        }
        // Apply Blackman window
        float w = 2.0f * M_PI * n / (taps - 1);
        coeffs_[n] *= 0.42f - 0.5f * std::cos(w) + 0.08f * std::cos(2.0f * w);
    }

    delay_line_.resize(taps, 0);
    delay_idx_ = 0;
}

std::vector<Complex> HilbertTransform::process(SampleSpan in) {
    std::vector<Complex> out(in.size());
    process(in, out);
    return out;
}

void HilbertTransform::process(SampleSpan in, std::vector<Complex>& out) {
    out.resize(in.size());
    for (size_t i = 0; i < in.size(); ++i) {
        delay_line_[delay_idx_] = in[i];

        // Compute Hilbert (Q) output
        float q = 0;
        size_t j = delay_idx_;
        for (size_t k = 0; k < coeffs_.size(); ++k) {
            q += coeffs_[k] * delay_line_[j];
            if (j == 0) j = coeffs_.size();
            --j;
        }

        // I output is delayed input
        size_t delay_pos = (delay_idx_ + coeffs_.size() - delay_samples_) % coeffs_.size();
        float real = delay_line_[delay_pos];

        out[i] = Complex(real, q);
        delay_idx_ = (delay_idx_ + 1) % coeffs_.size();
    }
}

void HilbertTransform::reset() {
    std::fill(delay_line_.begin(), delay_line_.end(), 0.0f);
    delay_idx_ = 0;
}

// ============ Utility functions ============

namespace dsp {

float rms(SampleSpan samples) {
    if (samples.empty()) return 0;
    float sum_sq = 0;
    for (auto s : samples) sum_sq += s * s;
    return std::sqrt(sum_sq / samples.size());
}

float peak(SampleSpan samples) {
    float max_val = 0;
    for (auto s : samples) {
        float abs_s = std::abs(s);
        if (abs_s > max_val) max_val = abs_s;
    }
    return max_val;
}

} // namespace dsp

} // namespace ultra
