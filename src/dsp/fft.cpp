#include "dsp/fft.hpp"

#include <cassert>

#define POCKETFFT_NO_MULTITHREADING
#if defined(_MSC_VER)
#pragma warning(push, 0)
#endif
#include "pocketfft_hdronly.h"
#if defined(_MSC_VER)
#pragma warning(pop)
#endif

namespace ultra::dsp {

namespace {

// PocketFFT's complex type has std::complex<float>'s layout (two floats); its own c2c entry
// point casts the same way.
pocketfft::detail::cmplx<float>* asPocketFft(std::span<Complex> data) {
    return reinterpret_cast<pocketfft::detail::cmplx<float>*>(data.data());
}

}  // namespace

struct Fft::Plan {
    explicit Plan(std::size_t length) : plan(length) {}
    pocketfft::detail::pocketfft_c<float> plan;
};

Fft::Fft(std::size_t length) : length_(length), plan_(std::make_unique<Plan>(length)) {}
Fft::~Fft() = default;
Fft::Fft(Fft&&) noexcept = default;
Fft& Fft::operator=(Fft&&) noexcept = default;

void Fft::forward(std::span<Complex> data) const {
    assert(data.size() == length_);
    plan_->plan.exec(asPocketFft(data), 1.0f, true);
}

void Fft::inverse(std::span<Complex> data) const {
    assert(data.size() == length_);
    plan_->plan.exec(asPocketFft(data), 1.0f / static_cast<float>(length_), false);
}

}  // namespace ultra::dsp
