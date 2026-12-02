#pragma once
// Impulse blanker for the received audio (INV-RX-BLANKER-001).
//
// Why. Atmospheric noise (QRN) and some man-made noise reach the receiver as short bursts (1-5 ms)
// tens of dB over the band's Gaussian floor. Measured on web SDR recordings (2026-12-01): a quiet
// daytime 20m band had 3 events per minute over 6 sigma, an 80m evening band in a southern summer
// ~1000 per minute up to 48 sigma. Every LLR in the modem assumes Gaussian noise, and an OFDM FFT
// spreads one burst over every carrier of its symbol: the 80m noise cost 8-33 % of throughput at
// 20..0 dB on the GUI gate, and its bursts fooled the connect pick (the floor-referenced SNR read
// 8 dB at a true 0 dB, the bursts' amplitude swings read as fading) into OFDM at 0 dB.
//
// What. Against a slow envelope of |x| (the mean magnitude of what normally arrives: signal plus
// Gaussian noise), zero every sample whose magnitude exceeds Z times the envelope, and a guard
// either side of it. A radio's noise blanker does the same in the IF.
//
// Constants, from the physics in scope:
//  - Z: a false-blank rate. For Gaussian audio of variance s^2, mean|x| = s sqrt(2/pi), so
//    P(|x| > Z mean|x|) = erfc(Z / sqrt(pi)). Z is solved for kFalseBlanksPerHour at the sample
//    rate (one per hour: Z ~ 7.7). Every modem signal stays far under it: a constant-envelope
//    chirp or 16-FSK tone peaks at pi/2 its mean magnitude, peak-controlled OFDM at ~3.
//  - Guard: 0.4/B either side (B = the narrowest common IF filter, 2.4 kHz: 8 samples, 0.17 ms),
//    about half the main lobe 1/(2B) of the filter's impulse response - the time a burst stays near
//    its peak after the radio's filter. Wider cuts signal, not burst: on the GUI gate (2026-12-01)
//    a 2.5/B guard blanked 15 % of a power-line noise's samples and halved the throughput there,
//    1/B still cost 14 %, while 0.4/B was neutral on it and best on atmospheric noise.
//  - Envelope: a 85 ms time constant (>> a burst, << a fade), updated with each 10 ms block's mean
//    magnitude clipped at 3x the envelope, so bursts barely lift it.
//  - Level step: a block whose MEDIAN magnitude exceeds 2x the envelope is a new level (a station
//    keying up, an AGC step), not a burst - a burst covers well under half a block, so it cannot
//    move the median. The envelope re-seeds from that block before it is blanked.
// Digital silence (an envelope of 0) passes untouched.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ultra {
namespace dsp {

class ImpulseBlanker {
public:
    static constexpr double kFalseBlanksPerHour = 1.0;
    static constexpr double kEnvelopeTimeConstantS = 0.085;
    static constexpr double kBlockS = 0.010;
    static constexpr double kNarrowestIfFilterHz = 2400.0;
    static constexpr double kGuardIfRingings = 0.4;
    static constexpr double kEnvelopeClip = 3.0;
    static constexpr double kLevelStep = 2.0;
    static constexpr double kPi = 3.14159265358979323846;

    // A burst onset inside a block: a hit followed by at least this much audio whose median stays a
    // level step over the envelope is a station keying up, not an impulse (1 ms: an impulse's own
    // ringing has died within ~1/B = 0.4 ms of its peak).
    static constexpr double kStepConfirmS = 0.001;

    explicit ImpulseBlanker(double sample_rate = 48000.0)
        : block_(static_cast<size_t>(std::lround(kBlockS * sample_rate))),
          guard_(static_cast<size_t>(
              std::ceil(kGuardIfRingings * sample_rate / kNarrowestIfFilterHz))),
          step_confirm_(static_cast<size_t>(std::lround(kStepConfirmS * sample_rate))),
          tau_samples_(kEnvelopeTimeConstantS * sample_rate),
          z_(thresholdFor(kFalseBlanksPerHour / (3600.0 * sample_rate))) {
        mag_.reserve(block_);
        scratch_.reserve(block_);
        zero_.reserve(block_);
    }

    // The threshold, in envelope units, at which Gaussian audio is blanked with probability p per
    // sample: erfc(Z / sqrt(pi)) = p (bisection; erfc is monotone).
    static double thresholdFor(double p) {
        double lo = 0.0, hi = 20.0;
        for (int i = 0; i < 200; ++i) {
            const double mid = 0.5 * (lo + hi);
            if (std::erfc(mid / std::sqrt(kPi)) > p) lo = mid; else hi = mid;
        }
        return 0.5 * (lo + hi);
    }

    double threshold() const { return z_; }
    size_t guardSamples() const { return guard_; }
    double envelope() const { return env_; }
    uint64_t blankedSamples() const { return blanked_; }

    void reset() {
        env_ = 0.0;
        carry_ = 0;
    }

    // Blank `n` samples from `in` into `out` (may alias), in kBlockS blocks. A guard that runs past
    // a block's end carries into the next block (and the next call).
    void process(const float* in, float* out, size_t n) {
        if (out != in) std::copy(in, in + n, out);
        size_t i = 0;
        while (i < n) {
            const size_t len = std::min(block_, n - i);
            processBlock(out + i, len);
            i += len;
        }
    }

private:
    void processBlock(float* b, size_t len) {
        mag_.resize(len);
        for (size_t k = 0; k < len; ++k) mag_[k] = std::abs(static_cast<double>(b[k]));
        scratch_ = mag_;
        std::nth_element(scratch_.begin(), scratch_.begin() + len / 2, scratch_.end());
        const double med = scratch_[len / 2];
        if (med <= 0.0 && env_ <= 0.0) return;  // digital silence
        if (env_ <= 0.0 || med > kLevelStep * env_) {
            // A new level: re-seed from this block (its clipped mean) before judging it.
            double s = 0.0;
            for (double m : mag_) s += std::min(m, kEnvelopeClip * med);
            env_ = s / static_cast<double>(len);
        }
        if (env_ > 0.0) {
            const double t = z_ * env_;
            zero_.assign(len, 0);
            bool any = carry_ > 0;
            const size_t carried = std::min(carry_, len);
            std::fill(zero_.begin(), zero_.begin() + static_cast<std::ptrdiff_t>(carried), 1);
            carry_ -= carried;
            double thr = t;
            for (size_t k = 0; k < len; ++k) {
                if (mag_[k] > thr && len - k > step_confirm_) {
                    // A station keying up mid-block: the audio after the hit stays at a new level.
                    scratch_.assign(mag_.begin() + static_cast<std::ptrdiff_t>(k), mag_.end());
                    const size_t h = scratch_.size() / 2;
                    std::nth_element(scratch_.begin(), scratch_.begin() + static_cast<std::ptrdiff_t>(h),
                                     scratch_.end());
                    const double rest_med = scratch_[h];
                    if (rest_med > kLevelStep * env_) {
                        double s = 0.0;
                        for (size_t j = k; j < len; ++j) s += std::min(mag_[j], kEnvelopeClip * rest_med);
                        env_ = s / static_cast<double>(len - k);
                        thr = z_ * env_;
                    }
                }
                if (mag_[k] > thr) {
                    const size_t a = k >= guard_ ? k - guard_ : 0;
                    const size_t e = std::min(len, k + guard_ + 1);
                    std::fill(zero_.begin() + static_cast<std::ptrdiff_t>(a),
                              zero_.begin() + static_cast<std::ptrdiff_t>(e), 1);
                    if (k + guard_ + 1 > len) carry_ = std::max(carry_, k + guard_ + 1 - len);
                    any = true;
                }
            }
            if (any) {
                for (size_t k = 0; k < len; ++k) {
                    if (zero_[k]) {
                        b[k] = 0.0f;
                        ++blanked_;
                    }
                }
            }
            // Envelope update from this block's magnitudes clipped at kEnvelopeClip x envelope
            // (measured before blanking: a burst's samples are clipped, not dropped, so the
            // envelope keeps the level the block really had around them).
            double s = 0.0;
            for (double m : mag_) s += std::min(m, kEnvelopeClip * env_);
            const double mean = s / static_cast<double>(len);
            env_ += (mean - env_) * std::min(1.0, static_cast<double>(len) / tau_samples_);
        }
    }

    size_t block_;
    size_t guard_;
    size_t step_confirm_;
    double tau_samples_;
    double z_;
    double env_ = 0.0;
    uint64_t blanked_ = 0;
    size_t carry_ = 0;  // guard samples still to zero at the start of the next block
    std::vector<double> mag_, scratch_;
    std::vector<uint8_t> zero_;
};

}  // namespace dsp
}  // namespace ultra
