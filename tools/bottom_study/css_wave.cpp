// M-ary orthogonal noncoherent signalling at a constant envelope, two shapes on one receiver:
//  css:  each symbol one of M cyclic shifts of a band-wide linear sweep (B = M / T): every
//        symbol spans the band, so a path tau later lands tau*B bins lower (a resolvable RAKE tap).
//  mfsk: each symbol one of M tones 1/T apart (the same M dimensions in the same band): a path
//        delay is a phase per tone, never a bin shift.
// The receiver correlates each symbol window with all M references (window at the frame timing),
// reads the noise from the median bin, the delay profile (bin offsets) from known pilot symbols,
// a Rician line fraction for the frame from the symbols' total energy moments, and gives each
// hypothesis the log-likelihood summed over the profile's taps.

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>

#include "phy/soft_bits.hpp"
#include "study.hpp"

namespace bs {

namespace {

constexpr double kCentreHz = 1500.0;
constexpr int kTapLow = -8;  // bin offsets searched: later paths and an early window land below
constexpr int kTapHigh = 5;

class CssWave final : public Waveform {
   public:
    explicit CssWave(const WaveOptions& o) : o_(o) {
        chirp_ = o.kind == "css";
        bits_ = static_cast<int>(std::lround(std::log2(o.m)));
        samples_ = static_cast<std::size_t>(std::lround(o.m * kFs / o.band_hz));
        total_ = static_cast<std::size_t>(std::lround(o.frame_s * kFs / samples_));
        pilots_ = o.pilot_period > 0 ? (total_ + o.pilot_period - 1) / o.pilot_period : 0;
        data_ = total_ - pilots_;
        sim::Random pn = sim::Random(0x5eed).child("css-pilots");
        for (std::size_t k = 0; k < total_; ++k) pilot_value_.push_back(static_cast<int>(pn.next() % o.m));
        ref_re_.resize(static_cast<std::size_t>(o.m) * samples_);
        ref_im_.resize(ref_re_.size());
        for (int s = 0; s < o.m; ++s) {
            double phase = 0.0;
            for (std::size_t n = 0; n < samples_; ++n) {
                ref_re_[s * samples_ + n] = static_cast<float>(std::cos(phase));
                ref_im_[s * samples_ + n] = static_cast<float>(std::sin(phase));
                phase += 2.0 * std::numbers::pi * frequency(s, n) / kFs;
            }
        }
    }
    std::string name() const override {
        std::string n = (chirp_ ? "chirp-" : "FSK-") + std::to_string(o_.m) + " B" +
                        std::to_string(static_cast<int>(o_.band_hz)) + " P" +
                        std::to_string(o_.pilot_period);
        if (o_.passes > 1) n += " BICM-ID x" + std::to_string(o_.passes);
        if (o_.genie_law) n += " genie-law";
        return n;
    }
    std::size_t airBits() const override { return data_ * bits_; }
    double airtimeS() const override { return total_ * samples_ / kFs; }

    std::vector<float> modulate(std::span<const std::uint8_t> bits) const override {
        std::vector<float> audio;
        audio.reserve(total_ * samples_);
        double phase = 0.0;
        std::size_t next_bit = 0;
        for (std::size_t k = 0; k < total_; ++k) {
            int s = pilot_value_[k];
            if (!isPilot(k)) {
                s = 0;
                for (int b = 0; b < bits_; ++b) s = (s << 1) | bits[next_bit++];
            }
            for (std::size_t n = 0; n < samples_; ++n) {
                audio.push_back(static_cast<float>(std::cos(phase)));
                phase = std::fmod(phase + 2.0 * std::numbers::pi * frequency(s, n) / kFs,
                                  2.0 * std::numbers::pi);
            }
        }
        return audio;
    }

    DecodeResult receive(const Reception& r, fec::Codec& codec, const Block& block,
                         const Trial& trial) const override {
        const std::size_t m = static_cast<std::size_t>(o_.m);
        std::vector<double> energy(total_ * m);
        correlate(r, energy);
        // Noise per bin: the median bin, corrected for the share of bins that carry signal.
        std::vector<double> sorted = energy;
        std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
        const double median = sorted[sorted.size() / 2];
        double noise = median / std::log(2.0);
        std::vector<double> tap(kTapHigh - kTapLow + 1, 0.0);
        for (int pass = 0; pass < 2; ++pass) {
            profile(energy, noise, tap);
            const double carrying = static_cast<double>(std::count_if(
                                        tap.begin(), tap.end(), [](double p) { return p > 0.0; })) /
                                    static_cast<double>(m);
            noise = -median / std::log(1.0 - 0.5 / (1.0 - std::min(carrying, 0.4)));
        }
        profile(energy, noise, tap);
        const double rho = o_.genie_law ? (trial.channel == ChannelKind::Awgn ? 1.0 : 0.0)
                                        : lineFraction(energy, noise, tap);
        std::vector<double> metric(data_ * m, 0.0);
        std::size_t g = 0;
        for (std::size_t k = 0; k < total_; ++k) {
            if (isPilot(k)) continue;
            const double* e = energy.data() + k * m;
            double* lam = metric.data() + g * m;
            for (int d = kTapLow; d <= kTapHigh; ++d) {
                const double p = tap[d - kTapLow];
                if (p <= 0.0) continue;
                const double a2 = rho * p;
                const double v = (1.0 - rho) * p + noise;
                for (std::size_t s = 0; s < m; ++s) {
                    const double x = e[(s + m + static_cast<std::size_t>(d + 64 * o_.m)) % m];
                    lam[s] += x * (1.0 / noise - 1.0 / v) +
                              ultra::phy::logBesselI0(2.0 * std::sqrt(a2 * x) / v);
                }
            }
            ++g;
        }
        return decodeMary(codec, metric, bits_, block, std::max(1, o_.passes));
    }

   private:
    bool isPilot(std::size_t k) const {
        return o_.pilot_period > 0 && k % static_cast<std::size_t>(o_.pilot_period) == 0;
    }
    double frequency(int s, std::size_t n) const {
        const double low = kCentreHz - o_.band_hz / 2.0;
        const double t = static_cast<double>(n) / static_cast<double>(samples_);
        if (!chirp_) return low + (s + 0.5) * o_.band_hz / o_.m;
        const double u = static_cast<double>(s) / o_.m + t;
        return low + o_.band_hz * (u - std::floor(u));
    }

    void correlate(const Reception& r, std::vector<double>& energy) const {
        const std::size_t m = static_cast<std::size_t>(o_.m);
        std::vector<float> xr(samples_), xi(samples_);
        for (std::size_t k = 0; k < total_; ++k) {
            const long w = std::lround(r.first + static_cast<double>(k * samples_));
            for (std::size_t n = 0; n < samples_; ++n) {
                const long at = w + static_cast<long>(n);
                std::complex<float> x{};
                if (at >= 0 && at < static_cast<long>(r.analytic.size())) {
                    const double ph = -2.0 * std::numbers::pi * r.cfo_hz * static_cast<double>(at) / kFs;
                    x = r.analytic[static_cast<std::size_t>(at)] *
                        std::complex<float>(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
                }
                xr[n] = x.real();
                xi[n] = x.imag();
            }
            for (std::size_t s = 0; s < m; ++s) {
                const float* rr = ref_re_.data() + s * samples_;
                const float* ri = ref_im_.data() + s * samples_;
                float re = 0.0F, im = 0.0F;
                for (std::size_t n = 0; n < samples_; ++n) {
                    re += xr[n] * rr[n] + xi[n] * ri[n];
                    im += xi[n] * rr[n] - xr[n] * ri[n];
                }
                energy[k * m + s] = static_cast<double>(re) * re + static_cast<double>(im) * im;
            }
        }
    }

    // Each tap's signal energy per symbol: from the pilots (bin offset d from the known shift),
    // kept only beyond three standard errors of the noise; without pilots one tap from the totals.
    void profile(const std::vector<double>& energy, double noise, std::vector<double>& tap) const {
        const std::size_t m = static_cast<std::size_t>(o_.m);
        std::fill(tap.begin(), tap.end(), 0.0);
        if (pilots_ == 0) {
            double total = 0.0;
            for (double e : energy) total += e;
            tap[-kTapLow] = std::max(0.0, total / static_cast<double>(total_) - noise * static_cast<double>(m));
            return;
        }
        for (int d = kTapLow; d <= kTapHigh; ++d) {
            double sum = 0.0;
            for (std::size_t k = 0; k < total_; ++k) {
                if (!isPilot(k)) continue;
                const std::size_t bin = (static_cast<std::size_t>(pilot_value_[k] + d + 64 * o_.m)) % m;
                sum += energy[k * m + bin];
            }
            const double p = sum / static_cast<double>(pilots_) - noise;
            tap[d - kTapLow] = p > 3.0 * noise / std::sqrt(static_cast<double>(pilots_)) ? p : 0.0;
        }
        if (!chirp_) {  // tones: a delay is no bin shift, only offset 0 carries the symbol
            const double keep = tap[-kTapLow];
            std::fill(tap.begin(), tap.end(), 0.0);
            tap[-kTapLow] = keep;
        }
    }

    // The frame's Rician line fraction from each symbol's total energy (decision-free): the sum
    // over every bin has variance M noise^2 plus (1 - rho^2) sum P_d^2 + 2 P noise from the taps.
    double lineFraction(const std::vector<double>& energy, double noise,
                        const std::vector<double>& tap) const {
        const std::size_t m = static_cast<std::size_t>(o_.m);
        double mean = 0.0, sq = 0.0;
        for (std::size_t k = 0; k < total_; ++k) {
            double t = 0.0;
            for (std::size_t s = 0; s < m; ++s) t += energy[k * m + s];
            mean += t;
            sq += t * t;
        }
        mean /= static_cast<double>(total_);
        const double var = sq / static_cast<double>(total_) - mean * mean;
        double p_sum = 0.0, p_sq = 0.0;
        for (double p : tap) {
            p_sum += p;
            p_sq += p * p;
        }
        if (p_sq <= 0.0) return 0.0;
        const double scatter = (var - static_cast<double>(m) * noise * noise - 2.0 * p_sum * noise) / p_sq;
        return std::sqrt(std::clamp(1.0 - scatter, 0.0, 1.0));
    }

    WaveOptions o_;
    bool chirp_ = true;
    int bits_ = 6;
    std::size_t samples_ = 1536;
    std::size_t total_ = 0, pilots_ = 0, data_ = 0;
    std::vector<int> pilot_value_;
    std::vector<float> ref_re_, ref_im_;
};

}  // namespace

std::unique_ptr<Waveform> makeCss(const WaveOptions& options) {
    return std::make_unique<CssWave>(options);
}

}  // namespace bs
