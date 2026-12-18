#pragma once

// Complex FFTs of one fixed length. Forward: X[k] = sum_n x[n] e^(-j 2 pi k n / N).
// Inverse: x[n] = (1/N) sum_k X[k] e^(+j 2 pi k n / N), so inverse(forward(x)) == x.

#include <bit>
#include <complex>
#include <cstddef>
#include <memory>
#include <span>
#include <stdexcept>

namespace ultra::dsp {

using Complex = std::complex<float>;

// The longest transform fastLength answers for: 2^40 points, far past any audio this modem holds,
// so the search's products (below five times it) cannot wrap a 64-bit size_t.
static_assert(sizeof(std::size_t) >= 8, "fastLength's search needs a 64-bit size_t");
inline constexpr std::size_t kMaxFastLength = std::size_t{1} << 40;

// The smallest length of at least `n` whose prime factors are all 2, 3 or 5: the backend's own
// radix kernels. A length with a large prime factor runs its generic path, several times slower
// per point (741,376 = 2^12 * 181 against 746,496 = 2^10 * 3^6). Padding a signal with silence to
// it is free; `n` above kMaxFastLength is refused.
constexpr std::size_t fastLength(std::size_t n) {
    if (n > kMaxFastLength) throw std::invalid_argument("fastLength: past kMaxFastLength");
    if (n <= 1) return 1;
    std::size_t best = std::bit_ceil(n);
    for (std::size_t twos = 1; twos < best; twos *= 2)
        for (std::size_t threes = twos; threes < best; threes *= 3)
            for (std::size_t fives = threes; fives < best; fives *= 5)
                if (fives >= n) best = fives;
    return best;
}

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
