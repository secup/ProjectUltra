#pragma once

// Complex FFTs of one fixed length. Forward: X[k] = sum_n x[n] e^(-j 2 pi k n / N).
// Inverse: x[n] = (1/N) sum_k X[k] e^(+j 2 pi k n / N), so inverse(forward(x)) == x.

#include <complex>
#include <cstddef>
#include <memory>
#include <span>

namespace ultra::dsp {

using Complex = std::complex<float>;

class Fft {
   public:
    explicit Fft(std::size_t length);
    ~Fft();
    Fft(Fft&&) noexcept;
    Fft& operator=(Fft&&) noexcept;
    Fft(const Fft&) = delete;
    Fft& operator=(const Fft&) = delete;

    std::size_t length() const { return length_; }

    // In place; data.size() must equal length().
    void forward(std::span<Complex> data) const;
    void inverse(std::span<Complex> data) const;

   private:
    struct Plan;
    std::size_t length_;
    std::unique_ptr<Plan> plan_;
};

}  // namespace ultra::dsp
