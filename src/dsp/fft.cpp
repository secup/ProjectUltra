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

// PocketFFT's complex type has std::complex<T>'s layout (two Ts); its own c2c entry point casts
// the same way.
template <typename T>
pocketfft::detail::cmplx<T>* asPocketFft(std::span<std::complex<T>> data) {
    return reinterpret_cast<pocketfft::detail::cmplx<T>*>(data.data());
}

}  // namespace

template <typename T>
struct BasicFft<T>::Plan {
    explicit Plan(std::size_t length) : plan(length) {}
    pocketfft::detail::pocketfft_c<T> plan;
};

template <typename T>
BasicFft<T>::BasicFft(std::size_t length)
    : length_(length), plan_(std::make_unique<Plan>(length)) {}
template <typename T>
BasicFft<T>::~BasicFft() = default;
template <typename T>
BasicFft<T>::BasicFft(BasicFft&&) noexcept = default;
template <typename T>
BasicFft<T>& BasicFft<T>::operator=(BasicFft&&) noexcept = default;

template <typename T>
void BasicFft<T>::forward(std::span<Value> data) const {
    assert(data.size() == length_);
    plan_->plan.exec(asPocketFft(data), T{1}, true);
}

template <typename T>
void BasicFft<T>::inverse(std::span<Value> data) const {
    assert(data.size() == length_);
    plan_->plan.exec(asPocketFft(data), T{1} / static_cast<T>(length_), false);
}

template class BasicFft<float>;
template class BasicFft<double>;

}  // namespace ultra::dsp
