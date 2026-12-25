#include "rx/sense_prefix.hpp"

#include <algorithm>
#include <cmath>

#include "phy/ofdm.hpp"
#include "rx/sense_spectrum.hpp"

namespace ultra::rx {
namespace {

// Sums the rows of `ring` into `sum`.
void sumRows(std::span<const dsp::Complex> ring, std::span<dsp::Complex> sum) {
    std::ranges::fill(sum, dsp::Complex{});
    for (std::size_t i = 0; i < ring.size(); ++i)
        sum[i % sum.size()] += ring[i];
}

}  // namespace

PrefixSense::PrefixSense(Band band, std::size_t blocks, double chance)
    : lag_(phy::ofdmOf(band).fft_size / kSenseDecimation),
      prefix_(phy::ofdmOf(band).cp_samples / kSenseDecimation),
      period_(lag_ + prefix_),
      blocks_(blocks),
      // Exp(1)'s level at `chance` shared among the places tried, each counted as its own.
      limit_(std::log(static_cast<double>(period_) / chance)),
      past_(lag_),
      products_(blocks * period_),
      nearby_(blocks * prefix_),
      products_sum_(period_),
      nearby_sum_(prefix_) {}

void PrefixSense::add(std::span<const dsp::Complex> phases) {
    dsp::Complex* products = &products_[closed_ % blocks_ * period_];
    dsp::Complex* nearby = &nearby_[closed_ % blocks_ * prefix_];
    for (const dsp::Complex z : phases) {
        products[at_ % period_] += std::conj(past_[at_ % lag_]) * z;
        for (std::size_t d = 1; d < prefix_; ++d)
            nearby[d] += std::conj(past_[(at_ + lag_ - d) % lag_]) * z;
        past_[at_ % lag_] = z;
        ++at_;
    }
    nearby[0] += static_cast<float>(phases.size());
}

// The products are summed over every window a prefix long. A steady carrier adds the same to every
// place, so each window is read against the places outside it. On noise the sum's variance follows
// from the noise's own correlation r over nearby lags: (samples summed) x sum_d (1 - |d| / prefix)
// |r(d)|^2.
double PrefixSense::measure() {
    const std::span<dsp::Complex> products = products_sum_;
    const std::span<dsp::Complex> nearby = nearby_sum_;
    sumRows(products_, products);
    sumRows(nearby_, nearby);
    const double samples = nearby[0].real();
    if (!(samples > 0.0)) return 0.0;
    const auto prefix = static_cast<double>(prefix_);
    const double share = prefix / static_cast<double>(period_);
    double spread = 1.0;
    for (std::size_t d = 1; d < prefix_; ++d)
        spread += 2.0 * (1.0 - static_cast<double>(d) / prefix) *
                  std::norm(nearby[d] / static_cast<float>(samples));
    // The window against the others' mean: 1 / share times the noise, for (1 - share) of it.
    const double variance = samples * share * spread * (1.0 - share);
    dsp::Complex total{};
    dsp::Complex window{};
    for (std::size_t n = 0; n < period_; ++n) {
        total += products[n];
        if (n < prefix_) window += products[n];
    }
    double strongest = 0.0;
    for (std::size_t n = 0; n < period_; ++n) {
        const dsp::Complex excess = window - total * static_cast<float>(share);
        strongest = std::max<double>(strongest, std::norm(excess));
        window += products[(n + prefix_) % period_] - products[n];
    }
    return strongest / variance / limit_;
}

void PrefixSense::close() {
    ++closed_;
    strength_ = full() ? measure() : 0.0;
    const std::size_t next = closed_ % blocks_;
    std::ranges::fill(std::span(products_).subspan(next * period_, period_), dsp::Complex{});
    std::ranges::fill(std::span(nearby_).subspan(next * prefix_, prefix_), dsp::Complex{});
}

void PrefixSense::reset() {
    at_ = 0;
    closed_ = 0;
    strength_ = 0.0;
    std::ranges::fill(past_, dsp::Complex{});
    std::ranges::fill(products_, dsp::Complex{});
    std::ranges::fill(nearby_, dsp::Complex{});
}

}  // namespace ultra::rx
