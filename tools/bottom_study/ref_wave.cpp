// The coordinator's arm, built as specified (not tuned): one coded bit per T = 256 samples,
//   s(t) = c(t) [cos th(u) + j d sin th(u)],  u = (t mod T) / T,  d = +-1,
//   w(v) = (1 - cos(pi clamp(v, 0, 1))) / 2,  th(u) = (pi / 2) w(4 min(u, 1 - u)),
// unit envelope, 3/4 of the energy antipodal (data), 1/4 a known reference. c(t) is 1 (unspread)
// or a frozen frame-long phase sequence at `chip_rate` chips/s whose per-chip increment is 0,
// +pi/2, -pi/2, +pi, -pi with probabilities 1/4, 1/4, 1/4, 1/8, 1/8, each change interpolated
// with w across its chip. Centred at 1500 Hz.
//
// Receiver as written: de-rotate by c(t) and the channel, subtract the known reference
// projection, integrate the quadrature against sin th, soft bit from the measured noise and the
// channel estimate's uncertainty. The estimator details the specification leaves open: a single
// correlator at the strongest delay of the reference's block-coherent profile (delay search
// -1..+3.5 ms), the channel from each bit's reference projection smoothed by a Gaussian kernel
// whose width is chosen by leave-one-out cross-validation (the bit's own projection left out),
// and, with real sync, the residual CFO searched on the reference (+-8 Hz coarse, +-0.3 Hz fine).
// `--est known` replaces the reference by the whole known symbol (the data-aided bound on
// tracking, an oracle).

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>

#include "study.hpp"

namespace bs {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kCentreHz = 1500.0;
constexpr int kT = 256;
constexpr int kDelayLow = -48, kDelayHigh = 168, kDelayStep = 2, kMargin = 128;
using C = std::complex<double>;

double ramp(double v) { return (1.0 - std::cos(kPi * std::clamp(v, 0.0, 1.0))) / 2.0; }

class RefWave final : public Waveform {
   public:
    explicit RefWave(const WaveOptions& o) : o_(o) {
        bits_ = kInfoBits * static_cast<std::size_t>(o.rate_den);
        for (int m = 0; m < kT; ++m) {
            const double u = static_cast<double>(m) / kT;
            const double th = kPi / 2.0 * ramp(4.0 * std::min(u, 1.0 - u));
            cos_[m] = std::cos(th);
            sin_[m] = std::sin(th);
            c2_ += cos_[m] * cos_[m];
            s2_ += sin_[m] * sin_[m];
            sc_ += sin_[m] * cos_[m];
        }
        const std::size_t n = bits_ * kT;
        code_.assign(n, std::complex<float>(1.0F, 0.0F));
        if (o.chip_rate > 0) {
            const int per_chip = static_cast<int>(std::lround(kFs / o.chip_rate));
            sim::Random rnd = sim::Random(0x5eed).child("ref-phase-sequence");
            double phase = 0.0;
            for (std::size_t start = 0; start < n; start += per_chip) {
                const double u = rnd.uniform();
                const double step = u < 0.25 ? 0.0 : u < 0.5 ? kPi / 2 : u < 0.75 ? -kPi / 2 : u < 0.875 ? kPi : -kPi;
                for (int m = 0; m < per_chip && start + m < n; ++m)
                    code_[start + m] = std::polar(1.0F, static_cast<float>(phase + step * ramp(double(m) / per_chip)));
                phase += step;
            }
        }
    }
    std::string name() const override {
        std::string n = "ref-phase " + (o_.chip_rate > 0 ? std::to_string(static_cast<int>(o_.chip_rate)) + " chip/s" : std::string("unspread")) +
                        " R1/" + std::to_string(o_.rate_den);
        if (o_.est == "known") n += " [known-data estimate]";
        if (o_.est == "genie") n += " [genie CSI]";
        return n;
    }
    std::size_t airBits() const override { return bits_; }
    double airtimeS() const override { return bits_ * kT / kFs; }

    std::vector<float> modulate(std::span<const std::uint8_t> bits) const override {
        std::vector<float> audio(bits_ * kT);
        for (std::size_t k = 0; k < bits_; ++k) {
            const double d = bits[k] ? -1.0 : 1.0;
            for (int m = 0; m < kT; ++m) {
                const std::size_t t = k * kT + m;
                const C s = C(code_[t]) * C(cos_[m], d * sin_[m]);
                audio[t] = static_cast<float>(std::real(s * std::polar(1.0, 2.0 * kPi * kCentreHz * double(t) / kFs)));
            }
        }
        return audio;
    }

    DecodeResult receive(const Reception& r, fec::Codec& codec, const Block& block,
                         const Trial& trial) const override {
        DecodeResult result;
        const long first = std::lround(r.first);
        const std::size_t span = bits_ * kT + 2 * kMargin + 256;
        std::vector<std::complex<float>> rb(span);
        double power = 0.0;
        for (std::size_t i = 0; i < span; ++i) {
            const long at = first - kMargin + static_cast<long>(i);
            if (at < 0 || at >= static_cast<long>(r.analytic.size())) continue;
            const double ph = -2.0 * kPi * (kCentreHz + r.cfo_hz) * double(at - first) / kFs;
            rb[i] = r.analytic[at] * std::complex<float>(std::polar(1.0, ph));
            power += std::norm(rb[i]);
        }
        // White noise: the full-band power is the noise's (the signal is < 1 % of it below 0 dB).
        const double sigma2 = power / static_cast<double>(span);
        // Each bit's reference and quadrature projections at delay d.
        auto project = [&](int d, std::size_t k, C& ref, C& quad) {
            float rr = 0, ri = 0, qr = 0, qi = 0;
            const long base = kMargin + d + static_cast<long>(k * kT);
            for (int m = 0; m < kT; ++m) {
                const long at = base + m;
                if (at < 0 || at >= static_cast<long>(span)) continue;
                const std::complex<float> z = rb[at] * std::conj(code_[k * kT + m]);
                rr += z.real() * static_cast<float>(cos_[m]);
                ri += z.imag() * static_cast<float>(cos_[m]);
                qr += z.real() * static_cast<float>(sin_[m]);
                qi += z.imag() * static_cast<float>(sin_[m]);
            }
            ref = C(rr, ri) / c2_;
            quad = C(qr, qi);
        };
        auto bitTime = [](std::size_t k) { return (k + 0.5) * kT / kFs; };
        // Delay (single correlator) and residual CFO from the reference's block-coherent energy.
        const int grid = (kDelayHigh - kDelayLow) / kDelayStep + 1;
        const std::size_t per_block = 24;  // 128 ms
        std::vector<C> q(grid * bits_);
        for (int g = 0; g < grid; ++g)
            for (std::size_t k = 0; k < bits_; ++k) {
                C quad;
                project(kDelayLow + g * kDelayStep, k, q[g * bits_ + k], quad);
            }
        std::vector<C> rot(bits_);
        auto setRot = [&](double f) {
            for (std::size_t k = 0; k < bits_; ++k) rot[k] = std::polar(1.0, -2.0 * kPi * f * bitTime(k));
        };
        auto energyAt = [&](int g, bool whole) {
            double e = 0.0;
            C s{};
            for (std::size_t k = 0; k < bits_; ++k) {
                s += q[g * bits_ + k] * rot[k];
                if (!whole && (k + 1) % per_block == 0) {
                    e += std::norm(s);
                    s = C{};
                }
            }
            return e + std::norm(s);
        };
        double f_hat = 0.0;
        int g_best = 0;
        double best = -1.0;
        const int f_steps = trial.real_sync ? 32 : 0;
        for (int i = -f_steps; i <= f_steps; ++i) {
            setRot(0.25 * i);
            for (int g = 0; g < grid; ++g) {
                const double e = energyAt(g, false);
                if (e > best) {
                    best = e;
                    g_best = g;
                    f_hat = 0.25 * i;
                }
            }
        }
        if (trial.real_sync) {
            double fb = -1.0, f0 = f_hat;
            for (int i = -60; i <= 60; ++i) {
                setRot(f0 + 0.005 * i);
                const double e = energyAt(g_best, true);
                if (e > fb) {
                    fb = e;
                    f_hat = f0 + 0.005 * i;
                }
            }
        }
        int delay = kDelayLow + g_best * kDelayStep;
        {
            double eb = -1.0;
            int db = delay;
            for (int dd = delay - 1; dd <= delay + 1; ++dd) {
                double e = 0.0;
                C s{};
                for (std::size_t k = 0; k < bits_; ++k) {
                    C ref, quad;
                    project(dd, k, ref, quad);
                    s += ref * std::polar(1.0, -2.0 * kPi * f_hat * bitTime(k));
                    if ((k + 1) % per_block == 0) {
                        e += std::norm(s);
                        s = C{};
                    }
                }
                if (e > eb) {
                    eb = e;
                    db = dd;
                }
            }
            delay = db;
        }
        // Per-bit observations at the chosen delay, de-rotated by the residual CFO.
        std::vector<C> ref(bits_), quad(bits_), obs(bits_);
        for (std::size_t k = 0; k < bits_; ++k) {
            project(delay, k, ref[k], quad[k]);
            const C rot = std::polar(1.0, -2.0 * kPi * f_hat * bitTime(k));
            ref[k] *= rot;
            quad[k] *= rot;
            obs[k] = ref[k];
        }
        double obs_noise = sigma2 / c2_;  // a reference projection's noise
        if (o_.est == "genie") {  // perfect CSI for this correlator: the noiseless reference projection
            std::vector<C> h(bits_);
            for (std::size_t k = 0; k < bits_; ++k) {
                float rr = 0, ri = 0, qr = 0, qi = 0;
                const long base = kMargin + delay + static_cast<long>(k * kT);
                for (int m = 0; m < kT; ++m) {
                    const long at = first - kMargin + base + m;
                    if (at < 0 || at >= static_cast<long>(r.clean.size())) continue;
                    const double ph = -2.0 * kPi * (kCentreHz + r.cfo_hz) * double(at - first) / kFs;
                    const std::complex<float> z = r.clean[at] * std::complex<float>(std::polar(1.0, ph)) *
                                                  std::conj(code_[k * kT + m]);
                    rr += z.real() * static_cast<float>(cos_[m]);
                    ri += z.imag() * static_cast<float>(cos_[m]);
                    qr += z.real() * static_cast<float>(sin_[m]);
                    qi += z.imag() * static_cast<float>(sin_[m]);
                }
                // The whole known symbol (the reference alone leaks j d sc/c2 of the data).
                const double d = block.air_bits[k] ? -1.0 : 1.0;
                h[k] = (C(rr, ri) + C(0, -d) * C(qr, qi)) / (c2_ + s2_) *
                       std::polar(1.0, -2.0 * kPi * f_hat * bitTime(k));
            }
            if (std::getenv("BS_DEBUG"))
                std::fprintf(stderr, "genie h0 %.4g%+.4gj  obs0 %.4g%+.4gj  h100 %.4g%+.4gj obs100 %.4g%+.4gj clean %zu\n",
                             h[0].real(), h[0].imag(), obs[0].real(), obs[0].imag(), h[100].real(), h[100].imag(),
                             obs[100].real(), obs[100].imag(), r.clean.size());
            std::vector<float> llrs(bits_);
            for (std::size_t k = 0; k < bits_; ++k) {
                const C x = quad[k] - h[k] * sc_;
                llrs[k] = static_cast<float>(std::clamp(4.0 * std::imag(std::conj(h[k]) * x) / sigma2, -60.0, 60.0));
            }
            result.outer = 1;
            result.ok = decodeOnce(codec, llrs, block, {}, &result.iterations);
            return result;
        }
        if (o_.est == "known") {  // oracle: the whole known symbol, every bit's full energy
            for (std::size_t k = 0; k < bits_; ++k) {
                const double d = block.air_bits[k] ? -1.0 : 1.0;
                obs[k] = (ref[k] * c2_ + C(0, -d) * quad[k]) / (c2_ + s2_);
            }
            obs_noise = sigma2 / (c2_ + s2_);
        }
        // Kernel width by leave-one-out cross-validation on the observations.
        auto smooth = [&](double width, std::vector<C>& out, std::vector<double>* var) {
            const long reach = std::min<long>(static_cast<long>(bits_), static_cast<long>(std::ceil(4.0 * width * kFs / kT)));
            std::vector<double> kern(reach + 1);
            for (long l = 0; l <= reach; ++l) {
                const double dt = double(l) * kT / kFs;
                kern[l] = std::exp(-dt * dt / (2.0 * width * width));
            }
            out.assign(bits_, C{});
            if (var) var->assign(bits_, 0.0);
            for (long j = 0; j < static_cast<long>(bits_); ++j) {
                C num{};
                double den = 0.0, den2 = 0.0;
                for (long k = std::max(0L, j - reach); k <= std::min<long>(bits_ - 1, j + reach); ++k) {
                    if (k == j) continue;
                    const double w = kern[std::abs(k - j)];
                    num += w * obs[k];
                    den += w;
                    den2 += w * w;
                }
                out[j] = den > 1e-3 ? num / den : C{};
                if (var) (*var)[j] = den > 1e-3 ? obs_noise * den2 / (den * den) : 1e30;
            }
        };
        double best_cv = 1e300, width = 1.0;
        std::vector<C> h;
        for (int c = 0; c <= 40; ++c) {
            const double wdt = 0.005 * std::pow(10.0, c / 12.5);  // 5 ms .. ~8 s
            smooth(wdt, h, nullptr);
            double cv = 0.0;
            for (std::size_t k = 0; k < bits_; ++k) cv += std::norm(obs[k] - h[k]);
            if (cv < best_cv) {
                best_cv = cv;
                width = wdt;
            }
        }
        std::vector<double> hvar;
        smooth(width, h, &hvar);
        // The soft bit: Im{h* (quad - h sum sin cos)} against the noise and the estimate's error.
        std::vector<float> llrs(bits_);
        for (std::size_t k = 0; k < bits_; ++k) {
            const C x = quad[k] - h[k] * sc_;
            const double y = std::imag(std::conj(h[k]) * x);
            const double var = sigma2 + hvar[k] * s2_;
            llrs[k] = static_cast<float>(std::clamp(4.0 * y / var, -60.0, 60.0));
        }
        result.outer = 1;
        result.ok = decodeOnce(codec, llrs, block, {}, &result.iterations);
        return result;
    }

   private:
    WaveOptions o_;
    std::size_t bits_ = 0;
    double cos_[kT]{}, sin_[kT]{};
    double c2_ = 0.0, s2_ = 0.0, sc_ = 0.0;
    std::vector<std::complex<float>> code_;
};

}  // namespace

std::unique_ptr<Waveform> makeRef(const WaveOptions& options) {
    return std::make_unique<RefWave>(options);
}

}  // namespace bs
