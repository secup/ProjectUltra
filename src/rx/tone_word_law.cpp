#include "rx/tone_word_law.hpp"

#include <cassert>
#include <cmath>
#include <numbers>

namespace ultra::rx {
namespace {

// P(Gamma(k, 1) > t) = e^-t sum_{i<k} t^i / i!.
double gammaTail(std::size_t k, double t) {
    double term = std::exp(-t);
    double sum = term;
    for (std::size_t i = 1; i < k; ++i) {
        term *= t / static_cast<double>(i);
        sum += term;
    }
    return sum;
}

// The level a Gamma(k, 1) exceeds with probability `chance`: its tail falls from 1 at 0 to e^-1000
// times a polynomial of degree k - 1 at 1000, below any chance a window's starts ask for.
double gammaLevel(std::size_t k, double chance) {
    double low = 0.0;
    double high = 1000.0;
    for (int i = 0; i < 64; ++i) {
        const double middle = 0.5 * (low + high);
        (gammaTail(k, middle) > chance ? low : high) = middle;
    }
    return high;
}

// The law's cumulant generating function K(s) = ln E[e^{sW}], s < 1, and its first two
// derivatives. A maximum of m Exp(1) is the sum over j = 1..m of independent Exp(1) / j (Renyi),
// so K(s) = -known ln(1 - s) - unknown sum_j ln(1 - s / j).
struct Cumulants {
    double k0 = 0.0;
    double k1 = 0.0;
    double k2 = 0.0;
};

Cumulants cumulants(const ToneWordLaw& law, double s) {
    Cumulants c;
    const auto add = [&c, s](double count, double scale) {
        const double rate = scale / (1.0 - s * scale);
        c.k0 -= count * std::log(1.0 - s * scale);
        c.k1 += count * rate;
        c.k2 += count * rate * rate;
    };
    add(static_cast<double>(law.known), 1.0);
    for (std::size_t j = 1; j <= law.tones; ++j)
        add(static_cast<double>(law.unknown), 1.0 / static_cast<double>(j));
    return c;
}

// The tail beyond the level K'(s) whose saddlepoint is s, 0 < s < 1 (Lugannani-Rice):
// Q(r) + phi(r) (1/u - 1/r), r = sqrt(2 (s K'(s) - K(s))), u = s sqrt(K''(s)). Its relative error
// falls as 1/n over n summed terms (Daniels 1987); tests/rx/test_tone_word_law.cpp holds it to a
// Monte Carlo of the ACK's word.
double saddlepointTail(const ToneWordLaw& law, double s) {
    const Cumulants c = cumulants(law, s);
    const double r = std::sqrt(2.0 * (s * c.k1 - c.k0));
    const double u = s * std::sqrt(c.k2);
    const double density = std::exp(-0.5 * r * r) / std::sqrt(2.0 * std::numbers::pi);
    return 0.5 * std::erfc(r / std::numbers::sqrt2) + density * (1.0 / u - 1.0 / r);
}

}  // namespace

// With no unknown symbols the law is Gamma(known, 1), its tail exact. Otherwise the saddlepoint
// that puts the tail at `chance`: the tail falls as s rises (its level K'(s) rises from the mean),
// so a bisection over 0 < s < 1 finds it, and its level is K'(s).
double noiseLevel(const ToneWordLaw& law, double chance) {
    assert(chance > 0.0 && chance < 0.5);
    if (law.unknown == 0) return gammaLevel(law.known, chance);
    double low = 0.0;
    double high = 1.0;
    for (int i = 0; i < 64; ++i) {
        const double middle = 0.5 * (low + high);
        (saddlepointTail(law, middle) > chance ? low : high) = middle;
    }
    return cumulants(law, high).k1;
}

}  // namespace ultra::rx
