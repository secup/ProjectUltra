// Coherent constant-envelope spread spectrum: MSK chips (offset-QPSK with half-sine pulses, so
// |s(t)| = 1) at 2000 chips/s centred at 1500 Hz, every slot of `sf` chips one coded bit (BPSK)
// times a known PN chip sequence, every `pilot_period`-th slot a known pilot (+1).
//
// Receiver (RAKE): pilot correlations on a delay grid; a CFO search over the pilots in blocks of
// ~0.13 s; fingers on the delay profile's peaks; each pilot slot's finger gains by joint least
// squares (the pulse autocorrelation couples fingers less than 2 chips apart); a Gaussian kernel
// smoother whose width minimises the estimate's MSE for the Doppler spread read from the pilots'
// lag correlation; maximum-ratio combining; then (passes > 1) the decoder's soft decisions join
// the pilots and the channel is estimated again (decision-directed, leave-one-out).

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>

#include "dsp/resampler.hpp"
#include "sim/card.hpp"
#include "study.hpp"

namespace bs {

namespace {

constexpr double kCentreHz = 1500.0;
constexpr double kChipRate = 2000.0;
constexpr int kNc = 24;          // samples per chip
constexpr int kPulse = 2 * kNc;  // half-sine of two chips
constexpr int kDelayLow = -48;   // delay grid, samples, around the frame timing
constexpr int kDelayHigh = 168;
constexpr int kDelayStep = 2;
constexpr int kMarginLo = 128;
constexpr int kFarDelay = 480;  // beyond any path: noise only
constexpr int kMaxFingers = 3;
constexpr double kPi = std::numbers::pi;
using C = std::complex<double>;

class DsssWave final : public Waveform {
   public:
    explicit DsssWave(const WaveOptions& o) : o_(o) {
        chips_ = static_cast<std::size_t>(std::lround(o.frame_s * kChipRate));
        slots_ = chips_ / static_cast<std::size_t>(o.sf);
        chips_ = slots_ * static_cast<std::size_t>(o.sf);
        pilots_ = (slots_ + o.pilot_period - 1) / o.pilot_period;
        data_ = slots_ - pilots_;
        sim::Random pn = sim::Random(0x5eed).child("dsss-pn");
        for (std::size_t n = 0; n < chips_; ++n) pn_.push_back((pn.next() >> 11) & 1 ? 1 : -1);
        for (int m = 0; m < kPulse; ++m) pulse_[m] = std::sin(kPi * m / kPulse);
        double e = 0.0;
        for (double p : pulse_) e += p * p;
        for (int l = 0; l < kPulse; ++l) {
            double s = 0.0;
            for (int m = 0; m + l < kPulse; ++m) s += pulse_[m] * pulse_[m + l];
            corr_[l] = s / e;
        }
        slot_energy_ = e * o.sf;
        const std::size_t len = static_cast<std::size_t>((o.sf + 1) * kNc);
        ref_.resize(slots_ * len);
        for (std::size_t k = 0; k < slots_; ++k)
            for (int c = 0; c < o.sf; ++c) {
                const std::size_t n = k * o.sf + c;
                const C rot = std::pow(C(0, 1), static_cast<int>(n % 4));
                for (int m = 0; m < kPulse; ++m)
                    ref_[k * len + c * kNc + m] += std::complex<float>(rot * (pn_[n] * pulse_[m]));
            }
    }
    std::string name() const override {
        std::string n = "MSK-DSSS SF" + std::to_string(o_.sf) + " pilot 1/" +
                        std::to_string(o_.pilot_period);
        if (o_.passes > 1) n += " DD x" + std::to_string(o_.passes);
        if (o_.genie_doppler) n += " genie-Doppler";
        return n;
    }
    std::size_t airBits() const override { return data_; }
    double airtimeS() const override { return (chips_ + 1) / kChipRate; }

    std::vector<float> modulate(std::span<const std::uint8_t> bits) const override {
        std::vector<C> base((chips_ + 1) * kNc, C{});
        std::size_t next = 0;
        for (std::size_t k = 0; k < slots_; ++k) {
            const double x = isPilot(k) ? 1.0 : (bits[next++] ? -1.0 : 1.0);
            for (int c = 0; c < o_.sf; ++c) {
                const std::size_t n = k * o_.sf + c;
                const C a = std::pow(C(0, 1), static_cast<int>(n % 4)) * (x * pn_[n]);
                for (int m = 0; m < kPulse; ++m) base[n * kNc + m] += a * pulse_[m];
            }
        }
        std::vector<float> audio(base.size());
        for (std::size_t t = 0; t < base.size(); ++t)
            audio[t] = static_cast<float>(
                std::real(base[t] * std::polar(1.0, 2.0 * kPi * kCentreHz * static_cast<double>(t) / kFs)));
        return audio;
    }

    DecodeResult receive(const Reception& r, fec::Codec& codec, const Block& block,
                         const Trial& trial) const override;

   private:
    bool isPilot(std::size_t k) const { return k % static_cast<std::size_t>(o_.pilot_period) == 0; }
    double slotTime(std::size_t k) const { return (k + 0.5) * o_.sf / kChipRate; }
    double pulseCorr(int lag) const { return std::abs(lag) < kPulse ? corr_[std::abs(lag)] : 0.0; }

    C correlate(const std::vector<std::complex<float>>& rb, std::size_t k, int d) const {
        const std::size_t len = static_cast<std::size_t>((o_.sf + 1) * kNc);
        const long start = kMarginLo + static_cast<long>(k * o_.sf * kNc) + d;
        const std::complex<float>* w = ref_.data() + k * len;
        float re = 0.0F, im = 0.0F;
        for (std::size_t m = 0; m < len; ++m) {
            const long at = start + static_cast<long>(m);
            if (at < 0 || at >= static_cast<long>(rb.size())) continue;
            const std::complex<float> v = rb[static_cast<std::size_t>(at)] * std::conj(w[m]);
            re += v.real();
            im += v.imag();
        }
        return {re, im};
    }

    WaveOptions o_;
    std::size_t chips_ = 0, slots_ = 0, pilots_ = 0, data_ = 0;
    std::vector<int> pn_;
    double pulse_[kPulse]{};
    double corr_[kPulse]{};
    double slot_energy_ = 0.0;
    std::vector<std::complex<float>> ref_;
};

// Solves the K x K system A x = b (Gaussian elimination, K <= 3).
std::vector<C> solve(std::vector<double> a, std::vector<C> b, int k) {
    for (int c = 0; c < k; ++c) {
        int piv = c;
        for (int r2 = c + 1; r2 < k; ++r2)
            if (std::abs(a[r2 * k + c]) > std::abs(a[piv * k + c])) piv = r2;
        for (int j = 0; j < k; ++j) std::swap(a[c * k + j], a[piv * k + j]);
        std::swap(b[c], b[piv]);
        for (int r2 = c + 1; r2 < k; ++r2) {
            const double f = a[r2 * k + c] / a[c * k + c];
            for (int j = c; j < k; ++j) a[r2 * k + j] -= f * a[c * k + j];
            b[r2] -= f * b[c];
        }
    }
    std::vector<C> x(k);
    for (int c = k - 1; c >= 0; --c) {
        C s = b[c];
        for (int j = c + 1; j < k; ++j) s -= a[c * k + j] * x[j];
        x[c] = s / a[c * k + c];
    }
    return x;
}

// The Gaussian kernel width that minimises the smoothed estimate's MSE: bias from a Gaussian
// Doppler spectrum (std sigma_f) the kernel does not pass, noise s2 per observation at `rate`
// observations per second.
double kernelWidth(double sigma_f, double power, double s2, double rate) {
    double best = 0.002, best_mse = 1e300;
    for (int i = 0; i <= 240; ++i) {
        const double t = 0.002 * std::pow(10.0, i / 60.0);  // 2 ms .. 20 s
        const double a = 4.0 * kPi * kPi * t * t * sigma_f * sigma_f;
        const double bias = power * (1.0 - 2.0 / std::sqrt(1.0 + a) + 1.0 / std::sqrt(1.0 + 2.0 * a));
        const double noise = s2 / std::max(1.0, rate * 2.0 * std::sqrt(kPi) * t);
        if (bias + noise < best_mse) {
            best_mse = bias + noise;
            best = t;
        }
    }
    return best;
}

DecodeResult DsssWave::receive(const Reception& r, fec::Codec& codec, const Block& block,
                               const Trial& trial) const {
    DecodeResult result;
    // Baseband around the frame.
    const long first = std::lround(r.first);
    const long base0 = first - kMarginLo;
    const std::size_t span = static_cast<std::size_t>((chips_ + 2) * kNc + kMarginLo + kFarDelay + 400);
    std::vector<std::complex<float>> rb(span);
    for (std::size_t i = 0; i < span; ++i) {
        const long at = base0 + static_cast<long>(i);
        if (at < 0 || at >= static_cast<long>(r.analytic.size())) continue;
        const double ph = -2.0 * kPi * (kCentreHz + r.cfo_hz) * static_cast<double>(at - first) / kFs;
        rb[i] = r.analytic[static_cast<std::size_t>(at)] *
                std::complex<float>(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }
    // Pilot correlations on the delay grid, and the noise far from any path.
    std::vector<std::size_t> pilot_slots;
    for (std::size_t k = 0; k < slots_; ++k)
        if (isPilot(k)) pilot_slots.push_back(k);
    const int grid = (kDelayHigh - kDelayLow) / kDelayStep + 1;
    std::vector<C> yp(pilot_slots.size() * grid);
    double noise_sum = 0.0;
    int noise_n = 0;
    for (std::size_t p = 0; p < pilot_slots.size(); ++p) {
        for (int g = 0; g < grid; ++g) yp[p * grid + g] = correlate(rb, pilot_slots[p], kDelayLow + g * kDelayStep);
        for (int f = 0; f < 4; ++f) {
            noise_sum += std::norm(correlate(rb, pilot_slots[p], kFarDelay + f * kNc));
            ++noise_n;
        }
    }
    // CFO search over blocks of pilots ~0.13 s long (skipped when the CFO is given exactly).
    const double pilot_spacing = o_.pilot_period * o_.sf / kChipRate;
    const std::size_t per_block = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(0.128 / pilot_spacing)));
    const std::size_t blocks = pilot_slots.size() / per_block;
    std::vector<C> rot(pilot_slots.size());
    auto profileAt = [&](double f, std::vector<double>& out) {
        out.assign(grid, 0.0);
        for (std::size_t q = 0; q < pilot_slots.size(); ++q)
            rot[q] = std::polar(1.0, -2.0 * kPi * f * slotTime(pilot_slots[q]));
        std::vector<C> s(grid);
        for (std::size_t b = 0; b < blocks; ++b) {
            std::fill(s.begin(), s.end(), C{});
            for (std::size_t q = b * per_block; q < (b + 1) * per_block; ++q)
                for (int g = 0; g < grid; ++g) s[g] += yp[q * grid + g] * rot[q];
            for (int g = 0; g < grid; ++g) out[g] += std::norm(s[g]);
        }
    };
    // Sound-card clock drift (--drift): the receiver's card against the sender's stretches the
    // frame by rho (1e-4 = 49 samples over 10.24 s, two chips). Search rho over +-250 ppm by the
    // pilots' block energies with each block's delay shifted by rho t_b (and the coarse CFO with
    // it when the CFO is not given), then resample the baseband by 1 + rho and start again.
    double drift_ppm = 0.0;
    if (o_.drift) {
        // A wider grid than the paths need: the frame's end moves up to 123 samples at 250 ppm.
        constexpr int kWideLow = -128, kWideHigh = 248;
        const int gw = (kWideHigh - kWideLow) / kDelayStep + 1;
        std::vector<C> yw(pilot_slots.size() * gw);
        for (std::size_t p = 0; p < pilot_slots.size(); ++p)
            for (int g = 0; g < gw; ++g) yw[p * gw + g] = correlate(rb, pilot_slots[p], kWideLow + g * kDelayStep);
        std::vector<double> e(blocks * gw), acc(gw);
        double best = -1.0;
        const int f_steps = trial.real_sync ? 32 : 0;
        for (int i = -f_steps; i <= f_steps; ++i) {
            const double f = 0.25 * i;
            for (std::size_t q = 0; q < pilot_slots.size(); ++q)
                rot[q] = std::polar(1.0, -2.0 * kPi * f * slotTime(pilot_slots[q]));
            for (std::size_t b = 0; b < blocks; ++b)
                for (int g = 0; g < gw; ++g) {
                    C sum{};
                    for (std::size_t q = b * per_block; q < (b + 1) * per_block; ++q) sum += yw[q * gw + g] * rot[q];
                    e[b * gw + g] = std::norm(sum);
                }
            for (int ppm = -250; ppm <= 250; ppm += 2) {
                std::fill(acc.begin(), acc.end(), 0.0);
                for (std::size_t b = 0; b < blocks; ++b) {
                    const double tb = slotTime(pilot_slots[b * per_block + per_block / 2]);
                    const double shift = ppm * 1e-6 * tb * kFs / kDelayStep;  // grid units
                    const int whole = static_cast<int>(std::floor(shift));
                    const double frac = shift - whole;
                    for (int g = 0; g < gw; ++g) {
                        const int g0 = g + whole;
                        if (g0 < 0 || g0 + 1 >= gw) continue;
                        acc[g] += (1.0 - frac) * e[b * gw + g0] + frac * e[b * gw + g0 + 1];
                    }
                }
                const double mx = *std::max_element(acc.begin(), acc.end());
                if (mx > best) {
                    best = mx;
                    drift_ppm = ppm;
                }
            }
        }
        if (drift_ppm != 0.0) {
            const double step = 1.0 + drift_ppm * 1e-6;
            std::vector<float> re(rb.size()), im(rb.size()), ore, oim;
            for (std::size_t i = 0; i < rb.size(); ++i) {
                re[i] = rb[i].real();
                im[i] = rb[i].imag();
            }
            ultra::dsp::Resampler rr(sim::kCardResampler, kFs, step), ri(sim::kCardResampler, kFs, step);
            const std::vector<float> pad(2 * rr.halfWidth() + 8, 0.0F);
            rr.process(re, ore);
            rr.process(pad, ore);
            ri.process(im, oim);
            ri.process(pad, oim);
            for (std::size_t i = 0; i < rb.size(); ++i)
                rb[i] = i < ore.size() && i < oim.size() ? std::complex<float>(ore[i], oim[i]) : std::complex<float>{};
            noise_sum = 0.0;
            noise_n = 0;
            for (std::size_t p = 0; p < pilot_slots.size(); ++p) {
                for (int g = 0; g < grid; ++g) yp[p * grid + g] = correlate(rb, pilot_slots[p], kDelayLow + g * kDelayStep);
                for (int f = 0; f < 4; ++f) {
                    noise_sum += std::norm(correlate(rb, pilot_slots[p], kFarDelay + f * kNc));
                    ++noise_n;
                }
            }
        }
    }
    const double sigma_y2 = noise_sum / noise_n;
    std::vector<double> prof;
    double f_hat = 0.0;
    if (trial.real_sync) {
        double best = -1.0;
        std::vector<double> sums;
        for (int i = -32; i <= 32; ++i) {
            const double f = 0.25 * i;
            profileAt(f, prof);
            double mx = *std::max_element(prof.begin(), prof.end());
            sums.push_back(mx);
            if (mx > best) {
                best = mx;
                f_hat = f;
            }
        }
        const int i0 = static_cast<int>(std::lround(f_hat / 0.25)) + 32;
        if (i0 > 0 && i0 < 64) {
            const double a = sums[i0 - 1], b = sums[i0], c = sums[i0 + 1];
            const double den = a - 2 * b + c;
            if (den < 0) f_hat += 0.25 * 0.5 * (a - c) / den;
        }
    }
    profileAt(f_hat, prof);
    if (trial.real_sync) {
        // Fine CFO: the whole frame's pilots summed coherently at the strongest delay (the ML
        // frequency on a channel at rest; on fading it finds the mean Doppler within +-0.3 Hz).
        const int g_peak = static_cast<int>(std::max_element(prof.begin(), prof.end()) - prof.begin());
        double best = -1.0, best_f = f_hat;
        for (int i = -60; i <= 60; ++i) {
            const double f = f_hat + 0.005 * i;
            C sum{};
            for (std::size_t q = 0; q < pilot_slots.size(); ++q)
                for (int g = std::max(0, g_peak - 6); g <= std::min(grid - 1, g_peak + 6); g += 6)
                    sum += yp[q * grid + g] * std::polar(1.0, -2.0 * kPi * f * slotTime(pilot_slots[q]));
            if (std::norm(sum) > best) {
                best = std::norm(sum);
                best_f = f;
            }
        }
        f_hat = best_f;
        profileAt(f_hat, prof);
    }
    // Fingers by matching pursuit on the profile: each accepted path's lobe (its power times the
    // pulse autocorrelation squared) leaves the residual before the next peak is sought, so a
    // strong path's shoulder is never taken for a second path.
    const double floor = static_cast<double>(blocks * per_block) * sigma_y2;
    const double spread = std::sqrt(static_cast<double>(blocks)) * per_block * sigma_y2;
    std::vector<int> fingers;
    std::vector<double> work(grid);
    for (int g = 0; g < grid; ++g) work[g] = prof[g] - floor;
    double strongest = 0.0;
    for (int f = 0; f < kMaxFingers; ++f) {
        const int g = static_cast<int>(std::max_element(work.begin(), work.end()) - work.begin());
        const double excess = work[g];
        if (excess < 4.0 * spread || (f > 0 && excess < 0.1 * strongest)) break;
        if (f == 0) strongest = excess;
        const int d = kDelayLow + g * kDelayStep;
        bool near = false;
        for (int other : fingers) near = near || std::abs(other - d) < 12;
        if (near) break;
        fingers.push_back(d);
        for (int h = 0; h < grid; ++h) {
            const double r = pulseCorr(kDelayLow + h * kDelayStep - d);
            work[h] -= excess * r * r;
        }
    }
    if (fingers.empty()) fingers.push_back(0);
    // Refine each finger to the sample by the pilots' coherent-block energy at +-1.
    for (int& d : fingers) {
        double best = -1.0;
        int best_d = d;
        for (int dd = d - 1; dd <= d + 1; ++dd) {
            double e = 0.0;
            for (std::size_t b = 0; b < blocks; ++b) {
                C s{};
                for (std::size_t q = b * per_block; q < (b + 1) * per_block; ++q)
                    s += correlate(rb, pilot_slots[q], dd) * std::polar(1.0, -2.0 * kPi * f_hat * slotTime(pilot_slots[q]));
                e += std::norm(s);
            }
            if (e > best) {
                best = e;
                best_d = dd;
            }
        }
        d = best_d;
    }
    const int kf = static_cast<int>(fingers.size());
    std::vector<double> rmat(kf * kf);
    for (int i = 0; i < kf; ++i)
        for (int j = 0; j < kf; ++j) rmat[i * kf + j] = pulseCorr(fingers[i] - fingers[j]);
    // Every slot's finger outputs and raw (least-squares) finger gains.
    std::vector<C> y(slots_ * kf), graw(slots_ * kf);
    for (std::size_t k = 0; k < slots_; ++k) {
        std::vector<C> b(kf);
        for (int i = 0; i < kf; ++i) {
            y[k * kf + i] = correlate(rb, k, fingers[i]) * std::polar(1.0, -2.0 * kPi * f_hat * slotTime(k));
            b[i] = y[k * kf + i] / slot_energy_;
        }
        const std::vector<C> g = solve(rmat, b, kf);
        for (int i = 0; i < kf; ++i) graw[k * kf + i] = g[i];
    }
    // Per-observation noise of a raw gain: sigma_y^2 (R^-1)_ii / E_w^2.
    std::vector<double> s2(kf);
    for (int i = 0; i < kf; ++i) {
        std::vector<C> e(kf, C{});
        e[i] = 1.0;
        s2[i] = std::real(solve(rmat, e, kf)[i]) * sigma_y2 / (slot_energy_ * slot_energy_);
    }
    // Doppler: the kernel width that best predicts each held-out pilot from the others
    // (leave-one-out cross-validation over every finger), read back as the Gaussian Doppler
    // spread whose MSE-optimal width it is at the pilots' rate. A residual CFO, a non-Gaussian
    // spectrum or a channel at rest all read as the width that predicts best.
    const double frame_span_s = slots_ * o_.sf / kChipRate;
    const double pilot_rate = static_cast<double>(pilot_slots.size()) / frame_span_s;
    std::vector<double> path_power(kf);
    int strong = 0;
    for (int i = 0; i < kf; ++i) {
        double p = 0.0;
        for (std::size_t q : pilot_slots) p += std::norm(graw[q * kf + i]);
        path_power[i] = std::max(p / pilot_slots.size() - s2[i], 0.05 * s2[i]);
        if (path_power[i] > path_power[strong]) strong = i;
    }
    double sigma_f = dopplerSpreadHz(trial.channel) / 2.0;
    if (!o_.genie_doppler) {
        const std::size_t np = pilot_slots.size();
        double best_cv = 1e300, best_w = 1.0;
        std::vector<double> kern(np);
        for (int c = 0; c <= 40; ++c) {
            const double width = 0.01 * std::pow(10.0, c / 13.333);  // 10 ms .. 10 s
            for (std::size_t l = 0; l < np; ++l) {
                const double dt = l * pilot_spacing;
                kern[l] = std::exp(-dt * dt / (2.0 * width * width));
            }
            double cv = 0.0;
            for (std::size_t p = 0; p < np; ++p)
                for (int i = 0; i < kf; ++i) {
                    C num{};
                    double den = 0.0;
                    for (std::size_t p2 = 0; p2 < np; ++p2) {
                        if (p2 == p) continue;
                        const double w = kern[p2 > p ? p2 - p : p - p2];
                        if (w < 1e-6) continue;
                        num += w * graw[pilot_slots[p2] * kf + i];
                        den += w;
                    }
                    // A kernel that reaches no other pilot predicts nothing: the whole gain is error.
                    cv += std::norm(graw[pilot_slots[p] * kf + i] - (den > 1e-3 ? num / den : C{}));
                }
            if (cv < best_cv) {
                best_cv = cv;
                best_w = width;
            }
        }
        double best_err = 1e300;
        for (int c = 0; c <= 140; ++c) {
            const double sf = 0.001 * std::pow(10.0, c / 40.0);  // 0.001 .. 3.2 Hz
            const double w = kernelWidth(sf, path_power[strong], s2[strong], pilot_rate);
            const double err = std::abs(std::log(w / best_w));
            if (err < best_err) {
                best_err = err;
                sigma_f = sf;
            }
        }
    }
    if (std::getenv("BS_DEBUG") != nullptr) {
        std::fprintf(stderr, "seed %llu fingers", static_cast<unsigned long long>(trial.seed));
        for (int i = 0; i < kf; ++i) std::fprintf(stderr, " %d(P=%.3g s2=%.3g)", fingers[i], path_power[i], s2[i]);
        std::fprintf(stderr, " f_hat %.3f sigma_f %.4f drift %.0f ppm\n", f_hat, sigma_f, drift_ppm);
    }
    // Soft symbols (pilots 1); the first pass knows only the pilots.
    std::vector<double> soft(slots_, 0.0);
    for (std::size_t k = 0; k < slots_; ++k)
        if (isPilot(k)) soft[k] = 1.0;
    std::vector<float> llrs(data_), posterior(data_);
    const double frame_s = slots_ * o_.sf / kChipRate;
    const int passes = std::max(1, o_.passes);
    std::vector<C> ghat(slots_ * kf);
    for (int pass = 0; pass < passes; ++pass) {
        // Smooth each finger's gains: weighted kernel LS over the slots with soft symbols.
        double weight_sum = 0.0;
        for (double m : soft) weight_sum += m * m;
        const double rate = weight_sum / frame_s;
        for (int i = 0; i < kf; ++i) {
            double power = 0.0;
            for (std::size_t q : pilot_slots) power += std::norm(graw[q * kf + i]);
            power = std::max(power / pilot_slots.size() - s2[i], 0.05 * s2[i]);
            const double width = kernelWidth(sigma_f, power, s2[i], rate);
            const long reach = std::min<long>(static_cast<long>(slots_),
                                              static_cast<long>(std::ceil(4.0 * width * kChipRate / o_.sf)));
            std::vector<double> kernel(static_cast<std::size_t>(reach) + 1);
            for (long l = 0; l <= reach; ++l) {
                const double dt = static_cast<double>(l) * o_.sf / kChipRate;
                kernel[static_cast<std::size_t>(l)] = std::exp(-dt * dt / (2.0 * width * width));
            }
            for (std::size_t j = 0; j < slots_; ++j) {
                C num{};
                double den = 0.0;
                const long lo = std::max<long>(0, static_cast<long>(j) - reach);
                const long hi = std::min<long>(static_cast<long>(slots_) - 1, static_cast<long>(j) + reach);
                for (long k = lo; k <= hi; ++k) {
                    if (k == static_cast<long>(j) && !isPilot(j)) continue;  // leave one out
                    const double m = soft[k];
                    if (m == 0.0) continue;
                    const double w = kernel[static_cast<std::size_t>(std::abs(k - static_cast<long>(j)))];
                    num += w * m * graw[k * kf + i];
                    den += w * m * m;
                }
                ghat[j * kf + i] = den > 0.0 ? num / den : C{};
            }
        }
        // Maximum-ratio combining: LLR = 4 E_w Re{g^H Y} / sigma_y^2.
        std::size_t a = 0;
        for (std::size_t k = 0; k < slots_; ++k) {
            if (isPilot(k)) continue;
            C s{};
            for (int i = 0; i < kf; ++i) s += std::conj(ghat[k * kf + i]) * y[k * kf + i];
            llrs[a++] = static_cast<float>(std::clamp(4.0 * slot_energy_ * s.real() / sigma_y2, -60.0, 60.0));
        }
        result.outer = pass + 1;
        const bool last = pass + 1 == passes;
        if (decodeOnce(codec, llrs, block, last ? std::span<float>{} : std::span<float>(posterior),
                       &result.iterations)) {
            result.ok = true;
            return result;
        }
        if (last) break;
        a = 0;
        for (std::size_t k = 0; k < slots_; ++k) {
            if (isPilot(k)) continue;
            soft[k] = std::tanh(std::clamp(static_cast<double>(posterior[a++]), -30.0, 30.0) * 0.5);
        }
    }
    return result;
}

}  // namespace

std::unique_ptr<Waveform> makeDsss(const WaveOptions& options) {
    return std::make_unique<DsssWave>(options);
}

}  // namespace bs
