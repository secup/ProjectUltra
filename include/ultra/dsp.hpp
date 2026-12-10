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

// THE in-band convention (the reference FIR, its noise bandwidth B): ultra/in_band.hpp.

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
