#include "signature.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>

namespace cs {

namespace {

struct Tables {
    std::array<std::uint8_t, 30> exp{};
    std::array<int, 16> log{};
    Tables() {
        std::uint8_t v = 1;
        for (int i = 0; i < 15; ++i) {
            exp[static_cast<std::size_t>(i)] = v;
            exp[static_cast<std::size_t>(i + 15)] = v;
            log[v] = i;
            v = static_cast<std::uint8_t>(v << 1);
            if ((v & 0x10) != 0) v ^= 0x13;  // x^4 + x + 1
        }
    }
};
const Tables kTables;

double toneHz(int tone, double offset_hz) {
    return kToneBase + kToneStep * tone + offset_hz;
}

}  // namespace

std::uint8_t gfMul(std::uint8_t a, std::uint8_t b) {
    if (a == 0 || b == 0) return 0;
    return kTables.exp[static_cast<std::size_t>(kTables.log[a] + kTables.log[b])];
}
std::uint8_t gfInv(std::uint8_t a) {
    assert(a != 0);
    return kTables.exp[static_cast<std::size_t>((15 - kTables.log[a]) % 15)];
}
std::uint8_t gfPoint(int i) {
    return kTables.exp[static_cast<std::size_t>(i)];
}

Message messageOf(std::uint32_t hash, int deaf) {
    Message m{};
    for (int j = 0; j < 6; ++j)
        m[static_cast<std::size_t>(j)] = (hash >> (20 - 4 * j)) & 0xF;
    m[6] = static_cast<std::uint8_t>(deaf & 0xF);
    return m;
}
std::uint32_t hashOf(const Message& m) {
    std::uint32_t h = 0;
    for (int j = 0; j < 6; ++j)
        h = (h << 4) | m[static_cast<std::size_t>(j)];
    return h;
}

Word encode(const Message& m) {
    Word w{};
    for (int i = 0; i < kSegments; ++i) {
        const std::uint8_t x = gfPoint(i);
        std::uint8_t acc = 0;  // Horner
        for (int j = kMessage - 1; j >= 0; --j)
            acc = static_cast<std::uint8_t>(gfMul(acc, x) ^ m[static_cast<std::size_t>(j)]);
        w[static_cast<std::size_t>(i)] = acc;
    }
    return w;
}

namespace {
// prod over agree of (x + alpha^i), low coefficient first (degree 6, monic).
std::array<std::uint8_t, kMessage> agreementCoefficients(std::span<const int, 6> agree) {
    std::array<std::uint8_t, kMessage> d{};
    d[0] = 1;
    int degree = 0;
    for (const int i : agree) {
        const std::uint8_t a = gfPoint(i);
        for (int k = degree + 1; k >= 1; --k)
            d[static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(
                d[static_cast<std::size_t>(k - 1)] ^ gfMul(a, d[static_cast<std::size_t>(k)]));
        d[0] = gfMul(a, d[0]);
        ++degree;
    }
    return d;
}
}  // namespace

Message neighbour(const Message& m, std::span<const int, 6> agree, std::uint8_t a) {
    assert(a != 0 && a < 16);
    const std::array<std::uint8_t, kMessage> d = agreementCoefficients(agree);
    Message out = m;
    for (int j = 0; j < kMessage; ++j)
        out[static_cast<std::size_t>(j)] ^= gfMul(a, d[static_cast<std::size_t>(j)]);
    return out;
}

Word agreementPolynomial(std::span<const int, 6> agree) {
    Message d{};
    const std::array<std::uint8_t, kMessage> c = agreementCoefficients(agree);
    std::copy(c.begin(), c.end(), d.begin());
    return encode(d);
}

double meanPhasor(const Word& w, double tau_s) {
    std::complex<double> sum = 0.0;
    for (const std::uint8_t t : w)
        sum += std::polar(1.0, -2.0 * std::numbers::pi * toneHz(t, 0.0) * tau_s);
    return std::abs(sum) / kSegments;
}

std::vector<float> modulate(const Word& w, double offset_hz) {
    std::vector<float> out(kSegment * kSegments);
    double phase = 0.0;
    for (int k = 0; k < kSegments; ++k) {
        const double step =
            2.0 * std::numbers::pi * toneHz(w[static_cast<std::size_t>(k)], offset_hz) / kFs;
        for (std::size_t n = 0; n < kSegment; ++n) {
            out[k * kSegment + n] = static_cast<float>(std::cos(phase));
            phase = std::fmod(phase + step, 2.0 * std::numbers::pi);
        }
    }
    return out;
}

namespace {
double binEnergy(std::span<const std::complex<float>> x, std::size_t start, double hz) {
    const std::complex<double> rot = std::polar(1.0, -2.0 * std::numbers::pi * hz / kFs);
    std::complex<double> ph = 1.0, acc = 0.0;
    for (std::size_t n = 0; n < kSegment; ++n) {
        acc += std::complex<double>(x[start + n]) * ph;
        ph *= rot;
        if ((n & 255) == 255) ph /= std::abs(ph);
    }
    return std::norm(acc);
}
}  // namespace

Energies measure(std::span<const std::complex<float>> x, std::size_t first, double cfo_hz,
                 double offset_hz, const ToneNoise& noise) {
    Energies e{};
    for (int k = 0; k < kSegments; ++k)
        for (int t = 0; t < kTones; ++t)
            e[static_cast<std::size_t>(k)][static_cast<std::size_t>(t)] =
                binEnergy(x, first + k * kSegment, toneHz(t, offset_hz) + cfo_hz) /
                noise[static_cast<std::size_t>(t)];
    return e;
}

NoiseSums noiseSums(std::span<const std::complex<float>> x, std::size_t from, std::size_t to,
                    double cfo_hz) {
    constexpr double kBinHz = kFs / static_cast<double>(kSegment);
    NoiseSums sums;
    for (std::size_t s = from; s + kSegment <= to; s += kSegment) {
        for (int t = 0; t < kTones; ++t) {
            const double hz = toneHz(t, 0.0) + cfo_hz;
            const double e = binEnergy(x, s, hz);
            sums.total += e;
            sums.per_tone[static_cast<std::size_t>(t)] += e;
            sums.per_tone_wide[static_cast<std::size_t>(t)] +=
                e + binEnergy(x, s, hz - kBinHz) + binEnergy(x, s, hz + kBinHz);
        }
        ++sums.bins_per_tone;
    }
    assert(sums.bins_per_tone > 0);
    return sums;
}

BinNoiseSums noiseSumsPerBin(std::span<const std::complex<float>> x, std::size_t from,
                             std::size_t to, double cfo_hz) {
    BinNoiseSums out;
    for (std::size_t b = 0; b < kCfoBins.size(); ++b)
        out[b] = noiseSums(x, from, to, cfo_hz + kCfoBins[b]);
    return out;
}

BinNoise reference(const BinNoiseSums& sums, Reference kind) {
    BinNoise out{};
    for (std::size_t b = 0; b < out.size(); ++b) {
        const NoiseSums& n = sums[b];
        const double per = n.bins_per_tone;
        for (std::size_t t = 0; t < kTones; ++t) {
            if (kind == Reference::Flat) out[b][t] = n.total / static_cast<double>(n.bins());
            if (kind == Reference::Local) out[b][t] = n.per_tone[t] / per;
            if (kind == Reference::Local87) out[b][t] = n.per_tone_wide[t] / (3.0 * per);
        }
    }
    return out;
}

double score(const Energies& e, const Word& w) {
    double z = 0.0;
    for (int k = 0; k < kSegments; ++k)
        z += e[static_cast<std::size_t>(k)][w[static_cast<std::size_t>(k)]];
    return z;
}

std::optional<Word> decode(const Energies& e, const std::function<bool(const Word&)>& admit) {
    // Per segment, the tones in decreasing energy, and the reliability top - second.
    std::array<std::array<std::uint8_t, kTones>, kSegments> order{};
    std::array<double, kSegments> reliability{};
    for (int k = 0; k < kSegments; ++k) {
        auto& o = order[static_cast<std::size_t>(k)];
        for (int t = 0; t < kTones; ++t)
            o[static_cast<std::size_t>(t)] = static_cast<std::uint8_t>(t);
        const auto& row = e[static_cast<std::size_t>(k)];
        std::sort(o.begin(), o.end(),
                  [&](std::uint8_t a, std::uint8_t b) { return row[a] > row[b]; });
        reliability[static_cast<std::size_t>(k)] = row[o[0]] - row[o[1]];
    }
    std::array<int, kSegments> by{};
    for (int k = 0; k < kSegments; ++k)
        by[static_cast<std::size_t>(k)] = k;
    std::sort(by.begin(), by.end(), [&](int a, int b) {
        return reliability[static_cast<std::size_t>(a)] > reliability[static_cast<std::size_t>(b)];
    });
    std::array<int, kMessage> info{};
    std::copy_n(by.begin(), kMessage, info.begin());
    // Lagrange basis on the information set: c_i = sum_j y_j L_j(alpha^i).
    std::array<std::array<std::uint8_t, kMessage>, kSegments> basis{};
    for (int i = 0; i < kSegments; ++i)
        for (int j = 0; j < kMessage; ++j) {
            std::uint8_t num = 1, den = 1;
            const std::uint8_t xj = gfPoint(info[static_cast<std::size_t>(j)]);
            for (int l = 0; l < kMessage; ++l) {
                if (l == j) continue;
                const std::uint8_t xl = gfPoint(info[static_cast<std::size_t>(l)]);
                num = gfMul(num, static_cast<std::uint8_t>(gfPoint(i) ^ xl));
                den = gfMul(den, static_cast<std::uint8_t>(xj ^ xl));
            }
            basis[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] =
                gfMul(num, gfInv(den));
        }
    auto build = [&](const std::array<std::uint8_t, kMessage>& y) {
        Word w{};
        for (int i = 0; i < kSegments; ++i) {
            std::uint8_t acc = 0;
            for (int j = 0; j < kMessage; ++j)
                acc ^= gfMul(y[static_cast<std::size_t>(j)],
                             basis[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)]);
            w[static_cast<std::size_t>(i)] = acc;
        }
        return w;
    };
    std::array<std::uint8_t, kMessage> y0{};
    for (int j = 0; j < kMessage; ++j)
        y0[static_cast<std::size_t>(j)] =
            order[static_cast<std::size_t>(info[static_cast<std::size_t>(j)])][0];
    std::optional<Word> best;
    double best_z = -1.0;
    auto consider = [&](const std::array<std::uint8_t, kMessage>& y) {
        const Word w = build(y);
        if (admit && !admit(w)) return;
        const double z = score(e, w);
        if (z > best_z) {
            best_z = z;
            best = w;
        }
    };
    consider(y0);
    for (int j = 0; j < kMessage; ++j)
        for (int r = 1; r < kTones; ++r) {
            auto y = y0;
            y[static_cast<std::size_t>(j)] =
                order[static_cast<std::size_t>(info[static_cast<std::size_t>(j)])]
                     [static_cast<std::size_t>(r)];
            consider(y);
        }
    for (int j1 = 0; j1 < kMessage; ++j1)
        for (int j2 = j1 + 1; j2 < kMessage; ++j2)
            for (int r1 = 1; r1 <= 3; ++r1)
                for (int r2 = 1; r2 <= 3; ++r2) {
                    auto y = y0;
                    y[static_cast<std::size_t>(j1)] =
                        order[static_cast<std::size_t>(info[static_cast<std::size_t>(j1)])]
                             [static_cast<std::size_t>(r1)];
                    y[static_cast<std::size_t>(j2)] =
                        order[static_cast<std::size_t>(info[static_cast<std::size_t>(j2)])]
                             [static_cast<std::size_t>(r2)];
                    consider(y);
                }
    return best;
}

int distance(const Word& a, const Word& b) {
    int d = 0;
    for (int k = 0; k < kSegments; ++k)
        d += a[static_cast<std::size_t>(k)] != b[static_cast<std::size_t>(k)] ? 1 : 0;
    return d;
}

double gammaTail(int k, double z) {
    // e^-z sum_{i<k} z^i / i!, in logs for large z.
    double term = 0.0, sum = 0.0;  // term = log(z^i / i!)
    double max_log = -1e300;
    std::array<double, 64> logs{};
    for (int i = 0; i < k; ++i) {
        term = (i == 0) ? 0.0 : term + std::log(z) - std::log(static_cast<double>(i));
        logs[static_cast<std::size_t>(i)] = term;
        max_log = std::max(max_log, term);
    }
    for (int i = 0; i < k; ++i)
        sum += std::exp(logs[static_cast<std::size_t>(i)] - max_log);
    return std::exp(max_log + std::log(sum) - z);
}

double gammaThreshold(int k, double alpha) {
    double lo = 0.0, hi = 1000.0;
    for (int it = 0; it < 200; ++it) {
        const double mid = 0.5 * (lo + hi);
        (gammaTail(k, mid) > alpha ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

namespace {
// The regularised incomplete beta I_x(a, b), by its continued fraction.
double betaFraction(double a, double b, double x) {
    constexpr double kTiny = 1e-300;
    double c = 1.0, d = 1.0 - (a + b) * x / (a + 1.0);
    d = 1.0 / (std::abs(d) < kTiny ? kTiny : d);
    double h = d;
    for (int m = 1; m < 10000; ++m) {
        const double m2 = 2.0 * m;
        double aa = m * (b - m) * x / ((a + m2 - 1.0) * (a + m2));
        d = 1.0 + aa * d;
        d = 1.0 / (std::abs(d) < kTiny ? kTiny : d);
        c = 1.0 + aa / c;
        c = std::abs(c) < kTiny ? kTiny : c;
        h *= d * c;
        aa = -(a + m) * (a + b + m) * x / ((a + m2) * (a + m2 + 1.0));
        d = 1.0 + aa * d;
        d = 1.0 / (std::abs(d) < kTiny ? kTiny : d);
        c = 1.0 + aa / c;
        c = std::abs(c) < kTiny ? kTiny : c;
        const double del = d * c;
        h *= del;
        if (std::abs(del - 1.0) < 1e-15) break;
    }
    return h;
}
double incompleteBeta(double a, double b, double x) {
    if (x <= 0.0) return 0.0;
    if (x >= 1.0) return 1.0;
    const double front = std::exp(std::lgamma(a + b) - std::lgamma(a) - std::lgamma(b) +
                                  a * std::log(x) + b * std::log1p(-x));
    if (x < (a + 1.0) / (a + b + 2.0)) return front * betaFraction(a, b, x) / a;
    return 1.0 - front * betaFraction(b, a, 1.0 - x) / b;
}
}  // namespace

double ratioTail(int k, int n, double z) {
    // P(F(2k, 2n) > z / k) = I_{n / (n + z)}(n, k).
    return incompleteBeta(static_cast<double>(n), static_cast<double>(k),
                          static_cast<double>(n) / (static_cast<double>(n) + z));
}

double ratioThreshold(int k, int n, double alpha) {
    double lo = 0.0, hi = 1000.0;
    for (int it = 0; it < 200; ++it) {
        const double mid = 0.5 * (lo + hi);
        (ratioTail(k, n, mid) > alpha ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

double marginTail(int k, int n, double d) {
    // G1 - G2 given G1 > G2 + d: e^-x sum_{j<k} x^j / j! weighted by G2's law, summed in closed
    // form; the lead floor averages e^(-d s) (d s)^m over s = Gn / n ~ Gamma(n, 1 / n).
    double total = 0.0;
    for (int j = 0; j < k; ++j)
        for (int i = 0; i <= j; ++i) {
            const int m = j - i;
            const double c =
                std::exp(std::lgamma(k + i) - std::lgamma(k) - (k + i) * std::log(2.0) -
                         std::lgamma(m + 1.0) - std::lgamma(i + 1.0));
            if (n == 0) {
                total += c * std::pow(d, m) * std::exp(-d);
            } else {
                const double nn = n;
                total += c * std::pow(d, m) *
                         std::exp(std::lgamma(nn + m) - std::lgamma(nn) - m * std::log(nn) -
                                  (nn + m) * std::log1p(d / nn));
            }
        }
    return total;
}

}  // namespace cs
