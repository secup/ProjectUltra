#include "dsp/fir.hpp"

#include <algorithm>
#include <cassert>

namespace ultra::dsp {

namespace {

// The FFT length: the smallest power of two at least twice the filter, so each block carries at
// least as many new samples as the filter has taps.
std::size_t overlapSaveLength(std::size_t taps) {
    std::size_t length = 1;
    while (length < 2 * taps)
        length *= 2;
    return length;
}

// Halved while its block, length - taps + 1, exceeds max_block and half still holds the taps: the
// longest such length is the cheapest per sample.
std::size_t boundedLength(std::size_t taps, std::size_t max_block) {
    std::size_t length = overlapSaveLength(taps);
    while (length - taps + 1 > max_block && length / 2 >= taps)
        length /= 2;
    return length;
}

}  // namespace

// A block never exceeds its FFT, so this bound keeps the default length.
FftFir::FftFir(std::span<const Complex> taps) : FftFir(taps, overlapSaveLength(taps.size())) {}

FftFir::FftFir(std::span<const Complex> taps, std::size_t max_block)
    : taps_(taps.size()),
      fft_(boundedLength(taps.size(), max_block)),
      block_(fft_.length() - taps.size() + 1),
      taps_spectrum_(fft_.length()),
      window_(fft_.length()),
      work_(fft_.length()),
      ready_(block_) {
    assert(!taps.empty());
    std::copy(taps.begin(), taps.end(), taps_spectrum_.begin());
    fft_.forward(taps_spectrum_);
}

Complex FftFir::step(Complex input) {
    window_[taps_ - 1 + filled_] = input;
    ++filled_;
    const Complex output = ready_[ready_read_];
    ++ready_read_;
    if (filled_ == block_) runBlock();
    return output;
}

void FftFir::process(std::span<const Complex> input, std::span<Complex> output) {
    assert(output.size() == input.size());
    for (std::size_t i = 0; i < input.size(); ++i)
        output[i] = step(input[i]);
}

void FftFir::runBlock() {
    std::copy(window_.begin(), window_.end(), work_.begin());
    fft_.forward(work_);
    for (std::size_t k = 0; k < work_.size(); ++k)
        work_[k] *= taps_spectrum_[k];
    fft_.inverse(work_);
    // The first taps_ - 1 outputs wrap around the circular convolution; the rest are exact.
    std::copy(work_.begin() + static_cast<std::ptrdiff_t>(taps_ - 1), work_.end(), ready_.begin());
    std::copy(window_.end() - static_cast<std::ptrdiff_t>(taps_ - 1), window_.end(),
              window_.begin());
    filled_ = 0;
    ready_read_ = 0;
}

}  // namespace ultra::dsp
