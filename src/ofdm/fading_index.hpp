#pragma once
// fading_index.hpp - the OFDM fading index (INV-OFDM-FADING-INDEX-001).
//
// WHAT IT MEASURES. The depth of the channel's frequency-selective fading across the occupied band,
// from the LTS channel estimates, on the amplitude-equivalent scale the MC-DPSK temporal index and the
// 16-FSK index already use (power coefficient of variation / 2): 0 on a channel that does not fade,
// ~0.2-0.35 on the ITU two-path channels, 0.5 on a Rayleigh-per-carrier channel.
//
// ESTIMATOR. X_k = H_k + e_k is a carrier's 2-LTS averaged estimate (e ~ CN(0, s2), independent
// between FFT bins). A frame's reading is the LAG-1 across-carrier autocovariance of the carrier powers
// P_k = |X_k|^2 over the squared mean signal power:
//
//     C1 = mean_k (P_k - Pbar)(P_{k+1} - Pbar),   m = Pbar - s2,   c = C1 / m^2,   index = sqrt(c) / 2
//
// Noise and every other per-carrier perturbation that is independent between adjacent bins (the
// peak-control clip distortion on the LTS, a white static ripple) have zero cross-covariance, so C1
// needs NO noise model: E[C1] = Cov_f(|H_k|^2, |H_{k+1}|^2) exactly, at any SNR (the magnitude-CV
// index it replaces subtracted a high-SNR approximation fed with the in-band SNR and read AWGN 5 dB as
// fading). Fading is smooth over a carrier spacing (two paths tau apart: rho(1) = cos(2 pi df tau) =
// 0.99 / 0.96 / 0.83 for ITU Good / Moderate / Poor on the 46.9 Hz wideband grid, >= 0.96 at 500 Hz),
// so C1 keeps the fading variance. s2 (the LTS pair difference with its common phase removed) sets the
// mean signal power m and the reading's noise variance: with v_k = Var(P_k) = 2 |H_k|^2 s2 + s2^2
// (plug-in 2 P_k s2 - s2^2), the pairs' products are zero-mean with variance v_k v_{k+1}, so
// Var(C1) = sum over pairs of v_k v_{k+1} / pairs^2.
//
// RESOLUTION. At the per-carrier SNRs OFDM runs at near its floor (0-5 dB single symbol) one frame's
// reading cannot tell AWGN from fading: its standard error is larger than the class boundary. The
// session index therefore pools the readings of the evidence frames inside a horizon (inverse-variance
// weights: the minimum-variance unbiased combination) and is published only when the pool resolves the
// boundary: c_boundary = (2 t)^2 >= z x SE (z the one-sided 95 % normal quantile). Otherwise it is
// NaN - unmeasured - and the consumers keep their last measurement (each treats NaN that way).
// EVIDENCE is a real LTS pair, not a decoded frame: at low SNR the frames that decode are the ones
// without deep notches, and a decoded-only pool read ITU Poor 3 dB as AWGN on every published frame.
//
// STATIC RESPONSE. A smooth static response - the transmitter's audio filter, a radio's IF filter
// skirt on the edge carriers - is as correlated across carriers as fading. A single frame cannot tell
// the two apart; time can: fading moves, the static response does not. SessionIndex keeps the session's
// mean normalized carrier power profile S_k over the evidence frames at least one ITU Good coherence
// time older than the frame being measured, and each reading is taken on P_k / S_k. Because those
// frames are decorrelated from the current one, dividing by their mean cannot cancel the current
// frame's fade: the profile's own residual fading (1/K of the fading variance after K decorrelated
// frames) only ADDS to the reading (conservative), and vanishes as the session accumulates frames.
// Until a decorrelated frame exists the frame is read on its own (a static response then reads as
// fading - conservative). The profile is itself an estimate: S_k, the mean of K frames' normalized
// powers q = (P - s2) / m, carries Var(S_k) = sum Var(q) / K^2 (Var(q) = (2 P s2 - s2^2) / m^2), which
// perturbs each carrier's weight 1/S_k independently between carriers. That adds no bias to C1 but adds
// variance: Var(w_k P_k) gains (m S_k)^2 Var(S_k) / S_k^2 (first order in S's relative error, the
// carrier's signal power m S_k times it). Without it a frame read against a 1-3 frame profile - every
// frame of a short session - reported z with sd 1.6-2.6 on a flat channel (BUG-OFDM-Z-PROFILE-VARIANCE).
// The first order holds where the relative error is small (>= 10 dB per carrier, or a longer
// profile); below, it overstates the variance (z conservative: sd 0.7-0.95). A carrier whose static
// response leaves it below the noise (S_k m / s2 < 1: outside a radio's passband) carries no
// information about fading and is left out.
//
// Blind by construction to FLAT fading (the whole band moving together: each frame is normalized by
// its own mean), which a 500 Hz channel mostly is; that is the coherence-time estimators' domain
// (DopplerCoherenceEstimator). The index is a ratio of the frames' own powers: level-invariant
// (INV-RX-LEVEL-001).

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <vector>

namespace ultra {
namespace ofdm {
namespace fading_index {

// One frame's LTS channel powers by LOGICAL carrier (NaN where the frame has no estimate) and the
// variance s2 of each carrier's estimate.
struct LtsPowers {
    std::vector<float> power;
    double noise_var = 0.0;
    // Each logical carrier's frequency (Hz): the design channel's two-path phase across the band
    // (carriers skip DC, so the grid is not uniform). Empty: no design reading.
    std::vector<float> freq_hz;
};

// A frame's reading: c = C1 / m^2 (power CV^2 x rho(1)) and the variance of c from the noise.
struct Reading {
    double c = std::numeric_limits<double>::quiet_NaN();
    double var = std::numeric_limits<double>::quiet_NaN();
    // What z = c / sqrt(var) reads on the design channel from this frame's geometry and noise, read
    // against a profile of the same frames (SessionIndex::designZ): mean, spread, skewness. NaN: none.
    double z_design = std::numeric_limits<double>::quiet_NaN();
    double z_design_sd = std::numeric_limits<double>::quiet_NaN();
    double z_design_skew = std::numeric_limits<double>::quiet_NaN();
    bool valid() const { return std::isfinite(c) && std::isfinite(var) && var >= 0.0; }
};

// Pairs (k, k+1) needed for a reading: fewer adjacent carriers measure nothing.
inline constexpr size_t kMinPairs = 4;
// One-sided 95 % quantile of the standard normal: a published index's boundary lies at least this many
// standard errors from zero (a channel that does not fade crosses it on <= 5 % of the readings).
inline constexpr double kResolveZ = 1.6449;

inline float indexOf(double c) {
    return std::isfinite(c) ? static_cast<float>(std::sqrt(std::max(0.0, c)) / 2.0)
                            : std::numeric_limits<float>::quiet_NaN();
}

// The frame's reading with an optional per-carrier inverse static profile (inv_profile[k] > 0 includes
// carrier k with weight inv_profile[k]; 0 or NaN leaves it out; nullptr = every carrier, weight 1).
inline Reading frameReading(const LtsPowers& f, const std::vector<double>* inv_profile = nullptr,
                            const std::vector<double>* profile_relvar = nullptr) {
    Reading r;
    const size_t n = f.power.size();
    if (n < kMinPairs + 1 || !(f.noise_var >= 0.0) || !std::isfinite(f.noise_var)) return r;
    const double s2 = f.noise_var;
    auto weight = [&](size_t k) -> double {
        if (!std::isfinite(f.power[k])) return 0.0;
        if (!inv_profile) return 1.0;
        if (k >= inv_profile->size()) return 0.0;
        const double w = (*inv_profile)[k];
        return (std::isfinite(w) && w > 0.0) ? w : 0.0;
    };
    double r_sum = 0.0, m_sum = 0.0;
    size_t used = 0;
    for (size_t k = 0; k < n; ++k) {
        const double w = weight(k);
        if (w <= 0.0) continue;
        r_sum += w * f.power[k];
        m_sum += w * (f.power[k] - s2);
        ++used;
    }
    if (used < kMinPairs + 1) return r;
    const double r_bar = r_sum / static_cast<double>(used);
    const double m = m_sum / static_cast<double>(used);
    if (!(m > 0.0)) return r;
    // Var(w P_k) = w^2 (2 |H_k|^2 s2 + s2^2), |H_k|^2 estimated by P_k - s2 (at least 0).
    auto noiseVar = [&](size_t k, double w) {
        double v = std::max(2.0 * f.power[k] * s2 - s2 * s2, s2 * s2);
        if (profile_relvar && k < profile_relvar->size() && std::isfinite((*profile_relvar)[k])) {
            const double signal = m / w;  // the carrier's signal power on the profile, m S_k
            v += signal * signal * (*profile_relvar)[k];
        }
        return w * w * v;
    };
    double c1 = 0.0, v = 0.0, v_pairs = 0.0, v_all = 0.0;
    size_t pairs = 0;
    for (size_t k = 0; k < n; ++k) {
        const double w = weight(k);
        if (w > 0.0) v_all += noiseVar(k, w);
    }
    for (size_t k = 0; k + 1 < n; ++k) {
        const double wa = weight(k), wb = weight(k + 1);
        if (wa <= 0.0 || wb <= 0.0) continue;
        c1 += (wa * f.power[k] - r_bar) * (wb * f.power[k + 1] - r_bar);
        const double va = noiseVar(k, wa), vb = noiseVar(k + 1, wb);
        v += va * vb;
        v_pairs += va + vb;
        ++pairs;
    }
    if (pairs < kMinPairs) return r;
    const double p = static_cast<double>(pairs);
    const double u = static_cast<double>(used);
    // Subtracting the sample mean biases each pair product by E[(e_a - ebar)(e_b - ebar)] =
    // -(v_a + v_b) / n + sum(v) / n^2 (the noise e independent between carriers): added back, so the
    // reading stays unbiased at the per-carrier SNRs where the noise dominates.
    const double mean_bias = -v_pairs / (p * u) + v_all / (u * u);
    r.c = (c1 / p - mean_bias) / (m * m);
    r.var = v / (p * p) / (m * m * m * m);
    return r;
}

// The single-frame index (no static profile, no pooling): the demodulator's own value.
inline float frameIndex(const LtsPowers& f, const std::vector<double>* inv_profile = nullptr) {
    return indexOf(frameReading(f, inv_profile).c);
}

// The session's fading index (see the header): the static profile and the pool of recent readings.
class SessionIndex {
public:
    struct Config {
        double decorrelation_s;  // frames this much older than the measured one enter its profile
        double horizon_s;        // the evidence readings younger than this are pooled
        double boundary;         // the class boundary the pool must resolve (index scale)
    };
    explicit SessionIndex(Config cfg) : cfg_(cfg) {}

    void reset() {
        pending_.clear();
        sum_.clear();
        var_sum_.clear();
        count_.clear();
        pool_.clear();
        folded_ = 0;
        fold_times_.clear();
    }

    // The frame's reading against the profile of the frames decorrelated from it (on its own while
    // there are none).
    Reading reading(const LtsPowers& f, double t_s) {
        if (!matchGeometry(f.power.size())) return frameReading(f);
        fold(t_s);
        if (folded_ == 0) return frameReading(f);
        const double m = meanSignal(f);
        if (!(m > 0.0)) return frameReading(f);
        std::vector<double> inv(f.power.size(), 0.0);
        std::vector<double> relvar(f.power.size(), 0.0);
        for (size_t k = 0; k < inv.size(); ++k) {
            if (count_[k] == 0) continue;
            const double cnt = static_cast<double>(count_[k]);
            const double s = sum_[k] / cnt;
            // Carriers the static response puts below the noise measure nothing.
            if (s > 0.0 && s * m >= f.noise_var) {
                inv[k] = 1.0 / s;
                relvar[k] = var_sum_[k] / (cnt * cnt) / (s * s);
            }
        }
        Reading r = frameReading(f, &inv, &relvar);
        if (r.valid()) designZ(f, t_s, inv, relvar, r);
        return r;
    }

    // THE DESIGN READING (INV-FADING-CFAR-001's z_design / z_sd / z_skew for OFDM). The design channel
    // is ITU-R F.1487 Good: two equal Rayleigh paths kDesignDelayS apart, each with a Gaussian Doppler
    // spectrum of kDesignDopplerSigmaHz (0.1 Hz spread; the MC-DPSK design's). Each draw is one
    // realisation of both paths' gain processes (a sum of kDesignSines sinusoids, the MC-DPSK design's
    // construction), read at the measured frame's time and at each profile frame's: the profile frames
    // are one design coherence time or more older, but not independent of it (a measured Watterson Good
    // channel read z at ~0.6 of an independent-frames design: such a design proved real Good AWGN in
    // ~15 frames). The draw fades this frame's signal part by its gain across the band (normalized to
    // the draw's band mean: the frame keeps its own power) over the frame's own noise, and the profile
    // by the mean of its frames' normalized gains; the same reading on that is one design z. Mean,
    // spread and skewness over kDesignDraws draws (a fixed, platform-independent stream: every frame of
    // a geometry and history reads the same draws). Profiles of more than kDesignProfileFrames frames
    // are sampled evenly.
    static constexpr int kDesignDraws = 200;
    static constexpr int kDesignSines = 32;
    static constexpr double kDesignDelayS = 0.5e-3;
    static constexpr double kDesignDopplerSigmaHz = 0.05;
    static constexpr size_t kDesignProfileFrames = 48;
    void designZ(const LtsPowers& f, double t_s, const std::vector<double>& inv,
                 const std::vector<double>& relvar, Reading& out) const {
        const size_t n = f.power.size();
        if (f.freq_hz.size() != n || fold_times_.empty()) return;
        std::vector<double> ages;  // the profile frames' ages at this frame, at most kDesignProfileFrames
        const size_t kt = fold_times_.size();
        const size_t kp = std::min(kt, kDesignProfileFrames);
        for (size_t j = 0; j < kp; ++j) ages.push_back(t_s - fold_times_[(j * kt) / kp]);
        uint64_t st = 0x0FD4E51Bull;  // splitmix64: the same stream on every platform
        auto next = [&st]() {
            uint64_t z = (st += 0x9E3779B97F4A7C15ull);
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
            return z ^ (z >> 31);
        };
        auto unit = [&next]() { return (static_cast<double>(next() >> 11) + 0.5) / 9007199254740992.0; };
        auto normal = [&unit]() { return std::sqrt(-2.0 * std::log(unit())) * std::cos(6.283185307179586 * unit()); };
        std::vector<double> rot_re(n), rot_im(n);
        for (size_t k = 0; k < n; ++k) {
            const double ph = -6.283185307179586 * static_cast<double>(f.freq_hz[k]) * kDesignDelayS;
            rot_re[k] = std::cos(ph);
            rot_im[k] = std::sin(ph);
        }
        double fm[2][kDesignSines], phm[2][kDesignSines];
        auto pathGain = [&](int path, double t, double& re, double& im) {
            re = im = 0.0;
            for (int m = 0; m < kDesignSines; ++m) {
                const double ph = 6.283185307179586 * fm[path][m] * t + phm[path][m];
                re += std::cos(ph);
                im += std::sin(ph);
            }
        };
        std::vector<double> g(n), prof(n);
        auto bandGain = [&](double t, std::vector<double>& gain) {  // normalized to its band mean
            double ar, ai, br, bi;
            pathGain(0, t, ar, ai);
            pathGain(1, t, br, bi);
            double sum = 0.0;
            size_t cnt = 0;
            for (size_t k = 0; k < n; ++k) {
                const double re = ar + br * rot_re[k] - bi * rot_im[k];
                const double im = ai + br * rot_im[k] + bi * rot_re[k];
                gain[k] = re * re + im * im;
                if (std::isfinite(f.power[k])) {
                    sum += gain[k];
                    ++cnt;
                }
            }
            const double mean = cnt ? sum / static_cast<double>(cnt) : 0.0;
            if (!(mean > 0.0)) return false;
            for (double& x : gain) x /= mean;
            return true;
        };
        LtsPowers faded;
        faded.noise_var = f.noise_var;
        faded.power.resize(n);
        std::vector<double> inv_d(n), relvar_d(n), zs;
        zs.reserve(kDesignDraws);
        const double s2 = f.noise_var;
        const double m = meanSignal(f);
        if (!(m > 0.0) || !(s2 >= 0.0)) return;
        const double noise_sd = std::sqrt(s2 / 2.0);
        for (int d = 0; d < kDesignDraws; ++d) {
            for (int path = 0; path < 2; ++path)
                for (int m = 0; m < kDesignSines; ++m) {
                    fm[path][m] = kDesignDopplerSigmaHz * normal();
                    phm[path][m] = 6.283185307179586 * unit();
                }
            std::fill(prof.begin(), prof.end(), 0.0);
            bool ok = true;
            for (size_t j = 0; j < ages.size() && ok; ++j) {
                ok = bandGain(-ages[j], g);
                for (size_t k = 0; k < n; ++k) prof[k] += g[k] / static_cast<double>(ages.size());
            }
            if (!ok || !bandGain(0.0, g)) continue;
            for (size_t k = 0; k < n; ++k) {
                // The design frame: the profile's static response (m S_k) faded by the draw, plus fresh
                // noise of the frame's variance. Not the frame's own P_k - s2 times the draw: on a fading
                // channel that is already faded, and a second fade on it read ~1.7x the design.
                if (!std::isfinite(f.power[k]) || !(inv[k] > 0.0)) {
                    faded.power[k] = f.power[k];
                    inv_d[k] = relvar_d[k] = 0.0;
                    continue;
                }
                const double amp = std::sqrt(std::max(0.0, m / inv[k] * g[k]));
                const double er = noise_sd * normal(), ei = noise_sd * normal();
                faded.power[k] = static_cast<float>((amp + er) * (amp + er) + ei * ei);
                // S'_k = S_k G_k: the weight divides by G, Var(S) (the noise's) is kept: relvar / G^2. A
                // carrier the faded profile puts below the noise is left out, as reading() does.
                const bool in = prof[k] > 0.0 && m * prof[k] / inv[k] >= s2;
                inv_d[k] = in ? inv[k] / prof[k] : 0.0;
                relvar_d[k] = in ? relvar[k] / (prof[k] * prof[k]) : 0.0;
            }
            const Reading r = frameReading(faded, &inv_d, &relvar_d);
            if (r.valid() && r.var > 0.0) zs.push_back(r.c / std::sqrt(r.var));
        }
        if (zs.size() < 3) return;
        const double nz = static_cast<double>(zs.size());
        double mz = 0.0;
        for (double z : zs) mz += z;
        mz /= nz;
        double m2 = 0.0, m3 = 0.0;
        for (double z : zs) {
            m2 += (z - mz) * (z - mz);
            m3 += (z - mz) * (z - mz) * (z - mz);
        }
        out.z_design = mz;
        out.z_design_sd = std::sqrt(m2 / (nz - 1.0));
        if (m2 > 0.0) out.z_design_skew = (m3 / nz) / std::pow(m2 / nz, 1.5);
    }

    // The published index at stream time t_s: the pooled readings of the evidence frames inside the
    // horizon; NaN when the pool does not resolve the boundary. Readings taken before the session had
    // a static profile measured the static response too: once readings against a profile exist, the
    // older ones are a different quantity and stay out.
    float published(double t_s) {
        prune(t_s);
        bool any_profiled = false;
        for (const auto& e : pool_) any_profiled = any_profiled || e.profiled;
        double wsum = 0.0, cw = 0.0;
        for (const auto& e : pool_) {
            if (!(e.profiled || !any_profiled) || !e.r.valid()) continue;
            const double w = 1.0 / std::max(e.r.var, kVarFloor);
            wsum += w;
            cw += w * e.r.c;
        }
        if (!(wsum > 0.0)) return std::numeric_limits<float>::quiet_NaN();
        const double c = cw / wsum;
        const double se = 1.0 / std::sqrt(wsum);
        const double c_boundary = 4.0 * cfg_.boundary * cfg_.boundary;
        if (c_boundary < kResolveZ * se) return std::numeric_limits<float>::quiet_NaN();
        return indexOf(c);
    }

    // Adds a frame that is channel evidence (a real LTS pair) at stream time t_s: its reading joins the
    // pool now, its normalized powers the profile once they are decorrelated. Returns that reading
    // (invalid if the frame measured none); *profiled says whether it was read against a profile.
    Reading add(const LtsPowers& f, double t_s, bool* profiled = nullptr) {
        if (profiled) *profiled = false;
        if (!matchGeometry(f.power.size())) return Reading{};
        const Reading r = reading(f, t_s);
        if (profiled) *profiled = folded_ > 0;
        if (r.valid()) pool_.push_back({t_s, r, folded_ > 0});
        while (pool_.size() > kMaxEntries) pool_.pop_front();
        const double m = meanSignal(f);
        if (!(m > 0.0) || !std::isfinite(m)) return r;
        Pending e;
        e.t_s = t_s;
        e.q.resize(f.power.size(), std::numeric_limits<double>::quiet_NaN());
        e.qv.resize(f.power.size(), 0.0);
        const double s2 = f.noise_var;
        for (size_t k = 0; k < f.power.size(); ++k) {
            if (!std::isfinite(f.power[k])) continue;
            e.q[k] = (f.power[k] - s2) / m;
            e.qv[k] = std::max(2.0 * f.power[k] * s2 - s2 * s2, s2 * s2) / (m * m);
        }
        pending_.push_back(std::move(e));
        // A stream clock that stood still must not grow the queue without bound.
        while (pending_.size() > kMaxEntries) pending_.pop_front();
        return r;
    }

private:
    struct Pending {
        double t_s = 0.0;
        std::vector<double> q;
        std::vector<double> qv;  // Var(q_k) from the frame's noise
    };
    struct Pooled {
        double t_s = 0.0;
        Reading r;
        bool profiled = false;  // read against a static profile
    };
    static constexpr size_t kMaxEntries = 256;
    // A reading's variance is never taken below this (a noiseless frame must not take all the weight).
    static constexpr double kVarFloor = 1.0e-12;

    static double meanSignal(const LtsPowers& f) {
        double m_sum = 0.0;
        size_t used = 0;
        for (float p : f.power) {
            if (!std::isfinite(p)) continue;
            m_sum += p - f.noise_var;
            ++used;
        }
        return used ? m_sum / static_cast<double>(used) : 0.0;
    }
    bool matchGeometry(size_t carriers) {
        if (carriers == 0) return false;
        if (sum_.size() != carriers) {
            reset();
            sum_.assign(carriers, 0.0);
            var_sum_.assign(carriers, 0.0);
            count_.assign(carriers, 0);
        }
        return true;
    }
    void fold(double t_s) {
        while (!pending_.empty() && t_s - pending_.front().t_s >= cfg_.decorrelation_s) {
            const auto& e = pending_.front();
            for (size_t k = 0; k < e.q.size() && k < sum_.size(); ++k) {
                if (!std::isfinite(e.q[k])) continue;
                sum_[k] += e.q[k];
                if (k < e.qv.size()) var_sum_[k] += e.qv[k];
                ++count_[k];
            }
            ++folded_;
            fold_times_.push_back(e.t_s);
            pending_.pop_front();
        }
    }
    void prune(double t_s) {
        while (!pool_.empty() && t_s - pool_.front().t_s > cfg_.horizon_s) pool_.pop_front();
    }

    Config cfg_;
    std::deque<Pending> pending_;
    std::vector<double> sum_;
    std::vector<double> var_sum_;
    std::vector<size_t> count_;
    std::deque<Pooled> pool_;
    size_t folded_ = 0;
    std::vector<double> fold_times_;  // the profile frames' stream times (the design reading's ages)
};

}  // namespace fading_index
}  // namespace ofdm
}  // namespace ultra
