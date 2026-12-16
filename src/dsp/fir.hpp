#pragma once

// A streaming FIR filter by FFT overlap-save: long filters (hundreds to thousands of taps) at a
// small fraction of direct convolution's cost. One sample out per sample in, whatever the chunk
// sizes, so a stream filtered in any chunking is bit-identical.

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "dsp/fft.hpp"

namespace ultra::dsp {

class FftFir {
   public:
    // taps must not be empty. The FFT is the smallest power of two at least twice the filter.
    // Given max_block, the delay (one block) is at most that where the taps allow: the cheapest
    // FFT whose block fits, never shorter than the taps (blockSamples() says what it got). A
    // shorter FFT costs more work per sample; a latency bound pays for it.
    explicit FftFir(std::span<const Complex> taps,
                    std::optional<std::size_t> max_block = std::nullopt);

    // Output sample n is sum_k taps[k] * input[n - k - blockSamples()]: the convolution, late by
    // one block, which is the delay that lets every sample leave as soon as it enters.
    Complex step(Complex input);
    void process(std::span<const Complex> input, std::span<Complex> output);

    std::size_t blockSamples() const { return block_; }
    std::size_t tapCount() const { return taps_; }

   private:
    void runBlock();

    std::size_t taps_;
    Fft fft_;
    std::size_t block_;
    std::vector<Complex> taps_spectrum_;
    std::vector<Complex> window_;  // taps_ - 1 samples of history, then block_ new samples
    std::vector<Complex> work_;
    std::vector<Complex> ready_;  // the last block's outputs, read one per step
    std::size_t filled_ = 0;
    std::size_t ready_read_ = 0;
};

}  // namespace ultra::dsp
