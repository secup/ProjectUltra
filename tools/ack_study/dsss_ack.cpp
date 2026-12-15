// A coherent spread ACK: the bottom-rung study's MSK-DSSS (MSK chips, i.e. offset-QPSK with
// half-sine pulses, |s(t)| = 1, 2000 chip/s centred at 1500 Hz; every slot of `sf` chips one coded
// bit times a frame-long PN; every `pilot`-th slot a known pilot) carrying the ACK's 56-bit block.
//
// Receiver, for an ACK whose start is known only to the 1.52 s reply window and whose CFO is the
// session's chirp reading (ack_study.hpp):
// 1. Acquisition on the whole ACK's energy: the chip matched filter once over the window, then at
//    every quarter chip each slot's despread correlation (8 MACs a slot). The evidence at a timing
//    is the sum of two independent noise-tail surprisals: the data slots' energy (Gamma(Nd, 1),
//    their signs unknown) and the pilots', coherent over the whole ACK (an FFT across the pilots,
//    +-cfo_search_hz) or over 0.128 s blocks in 1 Hz bins (Gamma(B, 1)), whichever is less likely
//    noise. The noise scale is the window's median. The best `candidates` timings at least 240
//    samples apart are tried, strongest first.
// 2. At a timing: pilot correlations on a delay grid -2.5..+3 ms; residual CFO and delay jointly
//    from the pilots, each hypothesis scored by its tail probability under noise alone, coherent
//    over the whole ACK (Exp(1): a channel at rest) or over 0.128 s blocks (Gamma(B, 1): a fading
//    one), whichever is less likely to be noise; +-cfo_search_hz in 0.125 Hz steps (the chirp's
//    phantom bound 4.8 Hz plus Poor's Doppler), then +-0.25 Hz in 5 mHz on all pilots.
// 3. RAKE as the bottom-rung study's: fingers by matching pursuit, joint least-squares gains,
//    a Gaussian kernel smoother whose width comes from the pilots' leave-one-out cross-validation
//    (the widest width within one standard error of the least error; --cv min: the least),
//    maximum-ratio combining, then decision-directed passes from the decoder's soft output.
// Every decode is judged by the wire's check (Check: wire::ackAccepts under the call's key); the
// first block it accepts is the decision.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <stdexcept>

#include "ack_study.hpp"
#include "base/rung.hpp"
#include "dsp/analytic.hpp"
#include "dsp/fft.hpp"
#include "fec/codec.hpp"
#include "rx/analytic_design.hpp"
#include "sim/random.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_frame.hpp"

namespace ackstudy {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kCentreHz = 1500.0;
constexpr double kChipRate = 2000.0;
constexpr int kNc = 24;          // samples per chip
constexpr int kPulse = 2 * kNc;  // half-sine of two chips
constexpr int kDelayLow = -120;  // the delay grid around a candidate timing, samples
constexpr int kDelayHigh = 144;
constexpr int kDelayStep = 2;
constexpr int kFarDelay = 480;   // beyond any path: the noise's reference
constexpr int kMaxFingers = 3;
constexpr int kAcqStep = 6;      // a quarter chip
constexpr int kAcqBefore = 48;   // the scan reaches the window's ends plus a path's reach
constexpr int kAcqAfter = 144;
constexpr int kSeparation = 240;  // candidates further apart than the delay grid
constexpr long kMargin = 1024;
constexpr double kBlockS = 0.128;
using C = std::complex<double>;

// ln P(Gamma(k, 1) > t) = -t + ln sum_{i<k} t^i / i!, in the log domain (k up to hundreds, t up to
// thousands): the terms summed around the largest.
double logGammaTail(int k, double t) {
    if (t <= 0.0) return 0.0;
    const int m = std::min(k - 1, static_cast<int>(std::floor(t)));
    const double log_m = m * std::log(t) - std::lgamma(m + 1.0);
    double sum = 1.0, term = 1.0;
    for (int i = m; i > 0; --i) {  // down: term_{i-1} = term_i i / t
        term *= i / t;
        sum += term;
        if (term < 1e-17 * sum) break;
    }
    term = 1.0;
    for (int i = m + 1; i < k; ++i) {  // up: term_i = term_{i-1} t / i
        term *= t / i;
        sum += term;
        if (term < 1e-17 * sum) break;
    }
    return -t + log_m + std::log(sum);
}

std::vector<C> solve(std::vector<double> a, std::vector<C> b, int k) {
    for (int c = 0; c < k; ++c) {
        int piv = c;
        for (int r = c + 1; r < k; ++r)
            if (std::abs(a[r * k + c]) > std::abs(a[piv * k + c])) piv = r;
        for (int j = 0; j < k; ++j) std::swap(a[c * k + j], a[piv * k + j]);
        std::swap(b[c], b[piv]);
        for (int r = c + 1; r < k; ++r) {
            const double f = a[r * k + c] / a[c * k + c];
            for (int j = c; j < k; ++j) a[r * k + j] -= f * a[c * k + j];
            b[r] -= f * b[c];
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

// The Gaussian kernel width minimising the smoothed estimate's MSE (the bottom-rung study's).
double kernelWidth(double sigma_f, double power, double s2, double rate) {
    double best = 0.002, best_mse = 1e300;
    for (int i = 0; i <= 240; ++i) {
        const double t = 0.002 * std::pow(10.0, i / 60.0);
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

bool checkThunk(std::span<const std::uint8_t> info, const void* context) {
    return (*const_cast<Check*>(static_cast<const Check*>(context)))(info);
}

class DsssAck final : public AckWave {
   public:
    explicit DsssAck(const WaveOptions& o) : o_(o) {
        slots_ = static_cast<std::size_t>(o.slots);
        chips_ = slots_ * static_cast<std::size_t>(o.sf);
        for (std::size_t k = 0; k < slots_; ++k)
            if (isPilot(k)) pilot_slots_.push_back(k);
        data_ = slots_ - pilot_slots_.size();
        spec_ = {.info_bits = kInfoBits, .air_bits = data_};
        if (!ultra::fec::isValid(spec_))
            throw std::invalid_argument("dsss: " + std::to_string(data_) + " data slots make no valid code for 56 bits");
        ultra::sim::Random pn = ultra::sim::Random(0x5eed).child("ack-dsss-pn");
        for (std::size_t n = 0; n < chips_; ++n) {
            const int b = (pn.next() >> 11) & 1 ? 1 : -1;
            pn_.push_back(b);
            // The despreading weight: conj(j^n) times the PN chip.
            const int q = static_cast<int>(n % 4);
            const C rot = q == 0 ? C(1, 0) : q == 1 ? C(0, -1) : q == 2 ? C(-1, 0) : C(0, 1);
            w_.push_back(std::complex<float>(rot * static_cast<double>(b)));
        }
        double e = 0.0;
        for (int m = 0; m < kPulse; ++m) {
            pulse_[m] = std::sin(kPi * m / kPulse);
            e += pulse_[m] * pulse_[m];
        }
        for (int l = 0; l < kPulse; ++l) {
            double s = 0.0;
            for (int m = 0; m + l < kPulse; ++m) s += pulse_[m] * pulse_[m + l];
            corr_[l] = s / e;
        }
        slot_energy_ = e * o.sf;
    }

    std::string name() const override {
        char b[200];
        std::snprintf(b, sizeof b, "MSK-DSSS ACK %zu slots x SF%d, pilot 1/%d, 56/%zu, %.3f s, K%d x%d", slots_, o_.sf,
                      o_.pilot, data_, bodySeconds(), o_.candidates, o_.passes);
        std::string n = b;
        if (o_.dd_gate > 0) n += " gate " + std::to_string(o_.dd_gate).substr(0, 4);
        if (o_.cv_min_only) n += ", smoother at the CV minimum";
        return n;
    }
    std::size_t airBits() const override { return data_; }
    double bodySeconds() const override { return static_cast<double>((chips_ + 1) * kNc) / kFs; }

    std::vector<float> body(std::span<const std::uint8_t> block) const override {
        std::vector<std::uint8_t> air(data_ / 8);
        ultra::fec::Codec(spec_).encode(block, air);
        const std::vector<std::uint8_t> bits = unpackBits(air, data_);
        std::vector<C> base((chips_ + 1) * kNc, C{});
        std::size_t next = 0;
        for (std::size_t k = 0; k < slots_; ++k) {
            const double x = isPilot(k) ? 1.0 : (bits[next++] ? -1.0 : 1.0);
            for (int c = 0; c < o_.sf; ++c) {
                const std::size_t n = k * o_.sf + c;
                const C a = std::conj(C(w_[n])) * x;  // j^n pn_n x
                for (int m = 0; m < kPulse; ++m) base[n * kNc + m] += a * pulse_[m];
            }
        }
        std::vector<float> audio(base.size());
        for (std::size_t t = 0; t < base.size(); ++t)
            audio[t] = static_cast<float>(
                std::real(base[t] * std::polar(1.0, 2.0 * kPi * kCentreHz * static_cast<double>(t) / kFs)));
        return audio;
    }
    std::vector<float> keyed(std::span<const std::uint8_t> block, std::size_t* lead) const override {
        const ultra::tx::Controlled c = ultra::tx::controlPeak(
            body(block), ultra::tx::robustPeakControl(ultra::Modulation::Fsk16), kPeak);
        *lead = c.lead;
        return c.samples;
    }

    Decision receive(const Heard& heard, Check& check) const override;

   private:
    bool isPilot(std::size_t k) const { return k % static_cast<std::size_t>(o_.pilot) == 0; }
    double slotTime(std::size_t k) const { return (k + 0.5) * o_.sf / kChipRate; }
    double pulseCorr(int lag) const { return std::abs(lag) < kPulse ? corr_[std::abs(lag)] : 0.0; }

    // Slot k's despread correlation for a body starting at mf index tau.
    C slotCorr(const std::vector<std::complex<float>>& mf, std::size_t k, long tau) const {
        float re = 0.0F, im = 0.0F;
        for (int c = 0; c < o_.sf; ++c) {
            const std::size_t n = k * o_.sf + c;
            const long at = tau + static_cast<long>(n) * kNc;
            if (at < 0 || at >= static_cast<long>(mf.size())) continue;
            const std::complex<float> v = mf[static_cast<std::size_t>(at)] * w_[n];
            re += v.real();
            im += v.imag();
        }
        return {re, im};
    }

    // One timing's coherent receiver; true when the check accepted a decode.
    bool tryTiming(const std::vector<std::complex<float>>& mf, long tau, ultra::fec::Codec& codec, Check& check,
                   Decision& d, std::vector<std::uint8_t>& info) const;

    WaveOptions o_;
    std::size_t slots_ = 0, chips_ = 0, data_ = 0;
    std::vector<std::size_t> pilot_slots_;
    ultra::fec::CodeSpec spec_{};
    std::vector<int> pn_;
    std::vector<std::complex<float>> w_;
    double pulse_[kPulse]{};
    double corr_[kPulse]{};
    double slot_energy_ = 0.0;
};

Decision DsssAck::receive(const Heard& heard, Check& check) const {
    const auto t0 = std::chrono::steady_clock::now();
    Decision d;
    // The analytic stream, aligned: z[n] is the analytic sample of card sample n.
    ultra::dsp::AnalyticFilter analytic(ultra::rx::kReceiverAnalytic, kFs);
    const std::size_t delay = analytic.delaySamples();
    std::vector<float> padded(heard.audio);
    padded.resize(padded.size() + delay, 0.0F);
    std::vector<Complex> z(padded.size());
    analytic.process(padded, z);
    // Baseband from the window's start less a margin, mixed by the session CFO.
    const long b0 = static_cast<long>(heard.window_from) - kMargin;
    const long window = static_cast<long>(heard.window_to - heard.window_from);
    const std::size_t span = static_cast<std::size_t>(window + 2 * kMargin + kAcqAfter + kDelayHigh) +
                             (chips_ + 1) * kNc + kFarDelay + 4 * kNc + kPulse;
    std::vector<std::complex<float>> rb(span);
    for (std::size_t i = 0; i < span; ++i) {
        const long at = b0 + static_cast<long>(i);
        if (at < 0 || at + static_cast<long>(delay) >= static_cast<long>(z.size())) continue;
        const double ph = -2.0 * kPi * (kCentreHz + heard.session_cfo_hz) * static_cast<double>(at - heard.window_from) / kFs;
        rb[i] = z[static_cast<std::size_t>(at) + delay] * std::complex<float>(std::polar(1.0, ph));
    }
    // The chip matched filter, once.
    std::vector<std::complex<float>> mf(span - kPulse);
    for (std::size_t t = 0; t < mf.size(); ++t) {
        float re = 0.0F, im = 0.0F;
        for (int m = 0; m < kPulse; ++m) {
            re += rb[t + m].real() * static_cast<float>(pulse_[m]);
            im += rb[t + m].imag() * static_cast<float>(pulse_[m]);
        }
        mf[t] = {re, im};
    }
    // 1. Acquisition: at every quarter chip, each slot's despread correlation. The evidence that
    // an ACK starts there is the sum of two independent tail probabilities under noise alone:
    // the data slots' energy (Gamma(Nd, 1): their signs unknown) and the pilots, coherent over
    // the whole ACK on a 0.12 Hz grid (Exp(1) a bin) or over 0.128 s blocks on a 1 Hz grid
    // (Gamma(B, 1)), within +-cfo_search_hz, whichever is less likely noise.
    const long first = kMargin - kAcqBefore, last = kMargin + window + kAcqAfter;
    const std::size_t np = pilot_slots_.size();
    const std::size_t nd = slots_ - np;
    const std::size_t positions = static_cast<std::size_t>((last - first) / kAcqStep + 1);
    std::vector<double> sdata(positions);
    std::vector<C> pil(positions * np);
    for (std::size_t i = 0; i < positions; ++i) {
        const long tau = first + static_cast<long>(i) * kAcqStep;
        double sd = 0.0;
        std::size_t p = 0;
        for (std::size_t k = 0; k < slots_; ++k) {
            const C y = slotCorr(mf, k, tau);
            if (isPilot(k)) pil[i * np + p++] = y;
            else sd += std::norm(y);
        }
        sdata[i] = sd;
    }
    std::vector<double> sorted(sdata);
    std::nth_element(sorted.begin(), sorted.begin() + static_cast<long>(positions / 2), sorted.end());
    // A slot correlation's noise: the median position is noise (an ACK covers a few of them).
    const double sigma2 = std::max(sorted[positions / 2] / static_cast<double>(nd), 1e-30);
    const double pilot_dt = o_.pilot * o_.sf / kChipRate;
    std::size_t nfft = 1;
    while (nfft < 4 * np) nfft *= 2;
    ultra::dsp::Fft fft(nfft);
    std::vector<Complex> buf(nfft);
    const int kmax = static_cast<int>(std::floor(o_.cfo_search_hz * static_cast<double>(nfft) * pilot_dt));
    const std::size_t nb = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(kBlockS / pilot_dt)));
    const std::size_t bl = np / nb;
    const int fb = static_cast<int>(std::floor(o_.cfo_search_hz));
    std::vector<std::vector<C>> brot(2 * fb + 1, std::vector<C>(np));
    for (int f = -fb; f <= fb; ++f)
        for (std::size_t p = 0; p < np; ++p) brot[f + fb][p] = std::polar(1.0, -2.0 * kPi * f * slotTime(pilot_slots_[p]));
    std::vector<std::pair<double, long>> stat;
    for (std::size_t i = 0; i < positions; ++i) {
        const double t_data = -logGammaTail(static_cast<int>(nd), sdata[i] / sigma2);
        std::fill(buf.begin(), buf.end(), Complex{});
        for (std::size_t p = 0; p < np; ++p) buf[p] = Complex(pil[i * np + p]);
        fft.forward(buf);
        double coh = 0.0;
        for (int k = -kmax; k <= kmax; ++k)
            coh = std::max(coh, static_cast<double>(std::norm(buf[static_cast<std::size_t>((k + static_cast<int>(nfft)) % static_cast<int>(nfft))])));
        coh /= static_cast<double>(np) * sigma2;
        double blk = 0.0;
        for (int f = -fb; f <= fb; ++f) {
            double e = 0.0;
            for (std::size_t b = 0; b < bl; ++b) {
                C sum{};
                for (std::size_t p = b * nb; p < (b + 1) * nb; ++p) sum += pil[i * np + p] * brot[f + fb][p];
                e += std::norm(sum);
            }
            blk = std::max(blk, e / (static_cast<double>(nb) * sigma2));
        }
        const double t_pilot = std::max(coh, -logGammaTail(static_cast<int>(bl), blk));
        stat.emplace_back(t_data + t_pilot, first + static_cast<long>(i) * kAcqStep);
    }
    std::vector<std::pair<double, long>> by_time(stat);
    std::sort(stat.begin(), stat.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    std::vector<long> candidates;
    for (const auto& [s, tau] : stat) {
        bool near = false;
        for (long c : candidates) near = near || std::abs(c - tau) < kSeparation;
        if (!near) candidates.push_back(tau);
        if (static_cast<int>(candidates.size()) >= o_.candidates) break;
    }
    if (std::getenv("ACK_DEBUG") != nullptr) {
        const double truth = heard.true_start - static_cast<double>(heard.window_from) + kMargin;
        const auto at = static_cast<std::size_t>(std::clamp((truth - first) / kAcqStep, 0.0, positions - 1.0) + 0.5);
        double mean = 0.0;
        for (const auto& st : stat) mean += st.first;
        mean /= static_cast<double>(stat.size());
        std::fprintf(stderr, "acq: truth tau %.1f score %.1f (mean %.1f); candidates:", truth,
                     by_time[std::min(at, positions - 1)].first, mean);
        for (long c : candidates) {
            const auto ci = static_cast<std::size_t>((c - first) / kAcqStep);
            std::fprintf(stderr, " %ld (%+.0f, %.1f)", c, static_cast<double>(c) - truth, by_time[ci].first);
        }
        std::fprintf(stderr, "\n");
    }
    ultra::fec::Codec codec(spec_);
    std::vector<std::uint8_t> info(kInfoBits / 8);
    for (const long tau : candidates) {
        ++d.candidates;
        if (tryTiming(mf, tau, codec, check, d, info)) {
            d.accepted = true;
            d.block = info;
            d.start = static_cast<double>(heard.window_from) + d.start;
            d.timed = true;
            break;
        }
    }
    if (!d.accepted && !candidates.empty()) {  // a miss: the acquisition's best timing
        d.start = static_cast<double>(heard.window_from) + static_cast<double>(candidates.front() - kMargin);
        d.timed = true;
    }
    d.cfo_hz += heard.session_cfo_hz;
    d.rx_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return d;
}

bool DsssAck::tryTiming(const std::vector<std::complex<float>>& mf, long tau, ultra::fec::Codec& codec,
                        Check& check, Decision& d, std::vector<std::uint8_t>& info) const {
    const std::size_t np = pilot_slots_.size();
    const int grid = (kDelayHigh - kDelayLow) / kDelayStep + 1;
    std::vector<C> yp(np * grid);
    for (std::size_t p = 0; p < np; ++p)
        for (int g = 0; g < grid; ++g) yp[p * grid + g] = slotCorr(mf, pilot_slots_[p], tau + kDelayLow + g * kDelayStep);
    // The noise of one slot correlation, at delays no path reaches.
    double noise_sum = 0.0;
    int noise_n = 0;
    for (std::size_t k = 0; k < slots_; ++k)
        for (int f = 0; f < 4; ++f) {
            noise_sum += std::norm(slotCorr(mf, k, tau + kFarDelay + f * kNc));
            ++noise_n;
        }
    const double sigma_y2 = std::max(noise_sum / noise_n, 1e-30);
    const double pilot_spacing = o_.pilot * o_.sf / kChipRate;
    const std::size_t per_block = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(kBlockS / pilot_spacing)));
    const std::size_t blocks = np / per_block;
    // 2. Residual CFO and delay: the hypothesis least likely under noise alone.
    std::vector<C> rot(np);
    auto setRot = [&](double f) {
        for (std::size_t p = 0; p < np; ++p) rot[p] = std::polar(1.0, -2.0 * kPi * f * slotTime(pilot_slots_[p]));
    };
    double best_score = -1.0, f_hat = 0.0;
    int g_hat = 0;
    const int f_steps = static_cast<int>(std::lround(o_.cfo_search_hz / 0.125));
    std::vector<C> coh(grid), blk(grid);
    std::vector<double> bsum(grid);
    for (int i = -f_steps; i <= f_steps; ++i) {
        const double f = 0.125 * i;
        setRot(f);
        std::fill(coh.begin(), coh.end(), C{});
        std::fill(bsum.begin(), bsum.end(), 0.0);
        for (std::size_t b = 0; b < blocks; ++b) {
            std::fill(blk.begin(), blk.end(), C{});
            for (std::size_t p = b * per_block; p < (b + 1) * per_block; ++p)
                for (int g = 0; g < grid; ++g) blk[g] += yp[p * grid + g] * rot[p];
            for (int g = 0; g < grid; ++g) {
                coh[g] += blk[g];
                bsum[g] += std::norm(blk[g]);
            }
        }
        const double used = static_cast<double>(blocks * per_block);
        for (int g = 0; g < grid; ++g) {
            const double c = std::norm(coh[g]) / (used * sigma_y2);  // Exp(1) on noise
            const double bn = bsum[g] / (static_cast<double>(per_block) * sigma_y2);  // Gamma(B, 1)
            const double score = std::max(c, -logGammaTail(static_cast<int>(blocks), bn));
            if (score > best_score) {
                best_score = score;
                f_hat = f;
                g_hat = g;
            }
        }
    }
    {  // Fine: every pilot coherent at the delay found (the mean Doppler on a fading channel).
        double best = -1.0, best_f = f_hat;
        for (int i = -50; i <= 50; ++i) {
            const double f = f_hat + 0.005 * i;
            C sum{};
            for (std::size_t p = 0; p < np; ++p) sum += yp[p * grid + g_hat] * std::polar(1.0, -2.0 * kPi * f * slotTime(pilot_slots_[p]));
            if (std::norm(sum) > best) {
                best = std::norm(sum);
                best_f = f;
            }
        }
        f_hat = best_f;
    }
    // The block-energy profile at f_hat; fingers by matching pursuit.
    setRot(f_hat);
    std::vector<double> prof(grid, 0.0);
    for (std::size_t b = 0; b < blocks; ++b) {
        std::fill(blk.begin(), blk.end(), C{});
        for (std::size_t p = b * per_block; p < (b + 1) * per_block; ++p)
            for (int g = 0; g < grid; ++g) blk[g] += yp[p * grid + g] * rot[p];
        for (int g = 0; g < grid; ++g) prof[g] += std::norm(blk[g]);
    }
    const double floor = static_cast<double>(blocks * per_block) * sigma_y2;
    const double spread = std::sqrt(static_cast<double>(blocks)) * per_block * sigma_y2;
    std::vector<int> fingers;
    std::vector<double> work(grid);
    for (int g = 0; g < grid; ++g) work[g] = prof[g] - floor;
    double strongest = 0.0;
    for (int f = 0; f < kMaxFingers; ++f) {
        // The first finger is the delay the joint search chose (its score weighs the coherent
        // sum as well); the block profile alone is noisier near the floor.
        const int g = f == 0 ? g_hat : static_cast<int>(std::max_element(work.begin(), work.end()) - work.begin());
        const double excess = work[g];
        if (f > 0 && (excess < 4.0 * spread || excess < 0.1 * strongest)) break;
        if (f == 0) strongest = std::max(excess, 0.0);  // the strongest is always a finger
        const int dl = kDelayLow + g * kDelayStep;
        bool near = false;
        for (int other : fingers) near = near || std::abs(other - dl) < 12;
        if (near) break;
        fingers.push_back(dl);
        for (int h = 0; h < grid; ++h) {
            const double r = pulseCorr(kDelayLow + h * kDelayStep - dl);
            work[h] -= excess * r * r;
        }
    }
    for (int& dl : fingers) {  // to the sample, by block energy
        double best = -1.0;
        int best_d = dl;
        for (int dd = dl - 1; dd <= dl + 1; ++dd) {
            double e = 0.0;
            for (std::size_t b = 0; b < blocks; ++b) {
                C s{};
                for (std::size_t p = b * per_block; p < (b + 1) * per_block; ++p)
                    s += slotCorr(mf, pilot_slots_[p], tau + dd) * rot[p];
                e += std::norm(s);
            }
            if (e > best) {
                best = e;
                best_d = dd;
            }
        }
        dl = best_d;
    }
    const int kf = static_cast<int>(fingers.size());
    std::vector<double> rmat(kf * kf);
    for (int i = 0; i < kf; ++i)
        for (int j = 0; j < kf; ++j) rmat[i * kf + j] = pulseCorr(fingers[i] - fingers[j]);
    std::vector<C> y(slots_ * kf), graw(slots_ * kf);
    for (std::size_t k = 0; k < slots_; ++k) {
        std::vector<C> b(kf);
        for (int i = 0; i < kf; ++i) {
            y[k * kf + i] = slotCorr(mf, k, tau + fingers[i]) * std::polar(1.0, -2.0 * kPi * f_hat * slotTime(k));
            b[i] = y[k * kf + i] / slot_energy_;
        }
        const std::vector<C> g = solve(rmat, b, kf);
        for (int i = 0; i < kf; ++i) graw[k * kf + i] = g[i];
    }
    std::vector<double> s2(kf);
    for (int i = 0; i < kf; ++i) {
        std::vector<C> e(kf, C{});
        e[i] = 1.0;
        s2[i] = std::real(solve(rmat, e, kf)[i]) * sigma_y2 / (slot_energy_ * slot_energy_);
    }
    // The Doppler the kernel needs, from the pilots' leave-one-out cross-validation.
    const double frame_s = slots_ * o_.sf / kChipRate;
    const double pilot_rate = static_cast<double>(np) / frame_s;
    std::vector<double> path_power(kf);
    int strong = 0;
    for (int i = 0; i < kf; ++i) {
        double p = 0.0;
        for (std::size_t q : pilot_slots_) p += std::norm(graw[q * kf + i]);
        path_power[i] = std::max(p / np - s2[i], 0.05 * s2[i]);
        if (path_power[i] > path_power[strong]) strong = i;
    }
    double sigma_f = 0.05;
    {
        // Leave-one-out error of each width; the widest whose error is within one standard error
        // of the least (the one-standard-error rule): near the floor the curve is flat past the
        // channel's coherence and its minimum lands on a narrow width by noise alone, and a width
        // the pilots cannot tell from the best costs the estimate its averaging.
        constexpr int kWidths = 41;
        std::vector<double> cv(kWidths), cv_sd(kWidths), widths(kWidths);
        std::vector<double> kern(np), terms;
        for (int c = 0; c < kWidths; ++c) {
            const double width = 0.01 * std::pow(10.0, c / 13.333);
            widths[c] = width;
            for (std::size_t l = 0; l < np; ++l) {
                const double dt = l * pilot_spacing;
                kern[l] = std::exp(-dt * dt / (2.0 * width * width));
            }
            terms.clear();
            for (std::size_t p = 0; p < np; ++p)
                for (int i = 0; i < kf; ++i) {
                    C num{};
                    double den = 0.0;
                    for (std::size_t p2 = 0; p2 < np; ++p2) {
                        if (p2 == p) continue;
                        const double w = kern[p2 > p ? p2 - p : p - p2];
                        if (w < 1e-6) continue;
                        num += w * graw[pilot_slots_[p2] * kf + i];
                        den += w;
                    }
                    terms.push_back(std::norm(graw[pilot_slots_[p] * kf + i] - (den > 1e-3 ? num / den : C{})));
                }
            double m = 0.0, m2 = 0.0;
            for (const double t : terms) {
                m += t;
                m2 += t * t;
            }
            const double nt = static_cast<double>(terms.size());
            m /= nt;
            cv[c] = m;
            cv_sd[c] = std::sqrt(std::max(0.0, m2 / nt - m * m) / nt);
        }
        const int c_min = static_cast<int>(std::min_element(cv.begin(), cv.end()) - cv.begin());
        int c_pick = c_min;
        if (!o_.cv_min_only)
            for (int c = kWidths - 1; c > c_min; --c)
                if (cv[c] <= cv[c_min] + cv_sd[c_min]) {
                    c_pick = c;
                    break;
                }
        const double best_w = widths[c_pick];
        double best_err = 1e300;
        for (int c = 0; c <= 140; ++c) {
            const double sf = 0.001 * std::pow(10.0, c / 40.0);
            const double w = kernelWidth(sf, path_power[strong], s2[strong], pilot_rate);
            const double err = std::abs(std::log(w / best_w));
            if (err < best_err) {
                best_err = err;
                sigma_f = sf;
            }
        }
    }
    if (std::getenv("ACK_DEBUG") != nullptr) {
        std::fprintf(stderr, "  timing %ld: g_hat %d (delay %d) fingers", tau, g_hat, kDelayLow + g_hat * kDelayStep);
        for (int i = 0; i < kf; ++i) std::fprintf(stderr, " %d(P %.3g s2 %.3g)", fingers[i], path_power[i], s2[i]);
        std::fprintf(stderr, " sigma_f %.4f sigma_y2 %.3g\n", sigma_f, sigma_y2);
    }
    // 3. Passes: smooth, combine, decode under the wire's check; then decision-directed.
    std::vector<double> soft(slots_, 0.0);
    for (std::size_t k : pilot_slots_) soft[k] = 1.0;
    std::vector<float> llrs(data_), posterior(data_);
    std::vector<C> ghat(slots_ * kf);
    const ultra::fec::InfoCheck info_check{.accepts = &checkThunk, .context = &check};
    for (int pass = 0; pass < std::max(1, o_.passes); ++pass) {
        double weight_sum = 0.0;
        for (double m : soft) weight_sum += m * m;
        const double rate = weight_sum / frame_s;
        for (int i = 0; i < kf; ++i) {
            const double width = kernelWidth(sigma_f, path_power[i], s2[i], rate);
            const long reach = std::min<long>(static_cast<long>(slots_), static_cast<long>(std::ceil(4.0 * width * kChipRate / o_.sf)));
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
        std::size_t a = 0;
        for (std::size_t k = 0; k < slots_; ++k) {
            if (isPilot(k)) continue;
            C s{};
            for (int i = 0; i < kf; ++i) s += std::conj(ghat[k * kf + i]) * y[k * kf + i];
            llrs[a++] = static_cast<float>(std::clamp(4.0 * slot_energy_ * s.real() / sigma_y2, -60.0, 60.0));
        }
        ++d.decodes;
        const bool last = pass + 1 >= std::max(1, o_.passes);
        const ultra::fec::DecodeOutcome out =
            codec.decode(llrs, info_check, info, {}, last ? std::span<float>{} : std::span<float>(posterior));
        if (std::getenv("ACK_DEBUG") != nullptr)
            std::fprintf(stderr, "tau %ld fingers %d f_hat %.3f score %.1f pass %d stop %d half %.3f\n", tau, kf,
                         f_hat, best_score, pass, static_cast<int>(out.stop), out.half_agreement);
        if (out.stop == ultra::fec::DecodeStop::Accepted) {
            d.start = static_cast<double>(tau + fingers[0] - kMargin);
            d.cfo_hz = f_hat;
            return true;
        }
        if (last || out.half_agreement < o_.dd_gate) break;
        a = 0;
        for (std::size_t k = 0; k < slots_; ++k) {
            if (isPilot(k)) continue;
            soft[k] = std::tanh(std::clamp(static_cast<double>(posterior[a++]), -30.0, 30.0) * 0.5);
        }
    }
    return false;
}

}  // namespace

std::unique_ptr<AckWave> makeDsssAck(const WaveOptions& options) {
    return std::make_unique<DsssAck>(options);
}

}  // namespace ackstudy
