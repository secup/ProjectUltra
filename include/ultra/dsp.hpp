#pragma once

#include "types.hpp"
#include <memory>

namespace ultra {

/**
 * FFT wrapper
 *
 * Uses the vendored PocketFFT backend.
 * Provides both complex and real FFTs.
 */
class FFT {
public:
    explicit FFT(size_t size);
    ~FFT();

    // Complex forward FFT: time -> frequency
    void forward(const Complex* in, Complex* out);
    void forward(const std::vector<Complex>& in, std::vector<Complex>& out);

    // Complex inverse FFT: frequency -> time
    void inverse(const Complex* in, Complex* out);
    void inverse(const std::vector<Complex>& in, std::vector<Complex>& out);

    // Real forward FFT: N real -> N/2+1 complex
    void forwardReal(const Sample* in, Complex* out);

    size_t size() const { return size_; }

private:
    size_t size_;
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// THE in-band convention - one for every estimator, display and threshold in the modem and its
// simulator: power through the reference 101-tap 50-2950 Hz FIR (FIRFilter::bandpass, Blackman).
// White noise of one-sided density N0 (variance v per sample at fs) leaves v * sum h^2 = N0 * B in
// band, B = sum h^2 * fs / 2 its noise bandwidth: 2606.1 Hz at 48 kHz (the filter's skirts), not the
// nominal 2900. An estimator converting a per-symbol Es/N0 to in-band SNR divides by B; using 2900
// read 0.46 dB low against every FIR-measured power (and the sim's dial).
inline constexpr size_t kInBandFirTaps = 101;
inline constexpr float kInBandLowHz = 50.0f;
inline constexpr float kInBandHighHz = 2950.0f;
double inBandNoiseBandwidthHz(double sample_rate = 48000.0);

/**
 * FIR Filter
 */
class FIRFilter {
public:
    // Create from coefficients
    explicit FIRFilter(std::vector<Sample> coeffs);

    // Create standard filters
    static FIRFilter lowpass(size_t taps, float cutoff, float sample_rate);
    static FIRFilter bandpass(size_t taps, float low, float high, float sample_rate);

    // Filter a single sample (stateful)
    Sample process(Sample in);

    // Filter a block of samples
    Samples process(SampleSpan in);

    // Reset filter state
    void reset();

    const std::vector<Sample>& coefficients() const { return coeffs_; }

private:
    std::vector<Sample> coeffs_;
    std::vector<Sample> delay_line_;
    size_t delay_idx_ = 0;
};

/**
 * Resampler
 *
 * High-quality sample rate conversion.
 */
class Resampler {
public:
    Resampler(uint32_t input_rate, uint32_t output_rate);
    ~Resampler();

    // Resample a block (streaming: outputs whose kernel support is complete).
    Samples process(SampleSpan in);

    // End of stream: the outputs the fed input still owes (its last ~half kernel).
    Samples flush();

    // Get expected output size for given input size
    size_t outputSize(size_t input_size) const;

    // Reset state
    void reset();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/**
 * Hilbert Transform (for SSB processing)
 */
class HilbertTransform {
public:
    explicit HilbertTransform(size_t taps = 65);

    // Returns analytic signal (I + jQ)
    std::vector<Complex> process(SampleSpan in);
    void process(SampleSpan in, std::vector<Complex>& out);
    void reset();

private:
    std::vector<Sample> coeffs_;
    std::vector<Sample> delay_line_;
    size_t delay_idx_ = 0;
    size_t delay_samples_;
};

/**
 * NCO (Numerically Controlled Oscillator)
 */
class NCO {
public:
    NCO(float frequency, float sample_rate);

    // Get next sample (complex exponential)
    Complex next();

    // Adjust frequency
    void setFrequency(float freq);

    // Reset phase
    void reset();

private:
    float phase_ = 0;
    float phase_inc_;
    float sample_rate_;
};

// Utility functions
namespace dsp {

// Compute RMS level
float rms(SampleSpan samples);

// Compute peak level
float peak(SampleSpan samples);

} // namespace dsp

} // namespace ultra
