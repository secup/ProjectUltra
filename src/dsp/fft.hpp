#pragma once

// Complex FFTs of one fixed length. Forward: X[k] = sum_n x[n] e^(-j 2 pi k n / N).
// Inverse: x[n] = (1/N) sum_k X[k] e^(+j 2 pi k n / N), so inverse(forward(x)) == x.

#include <complex>
#include <cstddef>
#include <memory>
#include <span>

namespace ultra::dsp {

using Complex = std::complex<float>;

// T: the arithmetic's precision. float is the modem's (every transform on the air path); double
// is for a read that certifies a bound, where float's rounding alone would eat the tolerance
// (tx's release bound: float's rounding bound at 65,536 points is a quarter of the PEP
// tolerance, double's about 1e-11).
template <typename T>
class BasicFft {
   public:
    using Value = std::complex<T>;

    explicit BasicFft(std::size_t length);
    ~BasicFft();
    BasicFft(BasicFft&&) noexcept;
    BasicFft& operator=(BasicFft&&) noexcept;
    BasicFft(const BasicFft&) = delete;
    BasicFft& operator=(const BasicFft&) = delete;

    std::size_t length() const { return length_; }

    // In place; data.size() must equal length().
    void forward(std::span<Value> data) const;
    void inverse(std::span<Value> data) const;

   private:
    struct Plan;
    std::size_t length_;
    std::unique_ptr<Plan> plan_;
};

extern template class BasicFft<float>;
extern template class BasicFft<double>;

using Fft = BasicFft<float>;
using DoubleFft = BasicFft<double>;

}  // namespace ultra::dsp
