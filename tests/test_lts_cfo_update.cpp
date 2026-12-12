// LTS-pair frame CFO update (src/ofdm/lts_cfo_update.hpp): the derived quantities match their
// stated laws.
//  1. residualSigmaHz: the circular-mean standard error from the coherence matches a Monte
//     Carlo of n unit phasors with wrapped-normal per-carrier phase noise (within 12 %);
//  2. evidence: on pure-noise unit phasors chi = |S|^2/n exceeds ln(1000) with probability
//     ~1e-3 (Exp(1) law);
//  3. uncertifiedPriorSigmaHz: the production chirp (300->2700 Hz, 500 ms) with the MEDIUM CP
//     (96 samples) gives CP/(2 kappa sqrt 3) = 96/(20 sqrt 3) = 2.771 Hz;
//  4. gain: certified prior -> 0, no-information prior -> 1, uncertified chirp vs a typical
//     LTS sigma -> > 0.95 (the LTS takes over), and a noisy LTS shrinks the gain.
//  5. cpe_cfo (frame CFO from the common-phase trajectory, BUG-CONTROL-CFO-CERT-PRECISION): the
//     slope is unbiased, its stated sigma is calibrated (|err| > 3 sigma on ~0.3-1 % of frames
//     with the t threshold), < 4 symbols give no estimate, and a frame certifies only when its
//     sigma is no coarser than the LTS pair's.
//  6. phantom bound (BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA): the prior's support B, the chirp's phantom
//     bound over delays <= CP (INV-CFO-PHANTOM-001: ~4.9 Hz wideband MEDIUM CP = the 2 ms ITU Poor
//     design delay; ~2.3 Hz on the 500 Hz grid); a
//     residual at B + 1 sigma_r on the 2 ms geometry is applied (and the GUI's r = -6.44 Hz at coh
//     0.85); flat-fade readings carrying the channel's Doppler (-5.69 Hz wideband, +2.55 Hz at
//     500 Hz) are applied, a 500 Hz reading beyond the support's reach is refused; a 15 Hz residual on a flat channel
//     is refused; a certified prior is never moved; Monte Carlo: a true phantom AT the bound is
//     corrected on > 99.5 % of frames (the hard |r| < 5 Hz test: ~70 %), a true 15 Hz offset never.
//  7. CFO-step hypothesis (BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION): a certified prior, or a reading
//     beyond an uncertified prior's support, offers r for one re-demodulation of a FAILED frame
//     only when r is a real pair's (chi), significant and beyond the prior's explanation (support +
//     t sqrt(sigma_r^2 + sigma_D^2)); never when the LTS applied r. Monte Carlo at 500 Hz: a right
//     certified prior with Gaussian Doppler fires on <= 0.5 % of frames, a true 4 Hz step on > 99.5 %.
#include "ofdm/cfo_step_hypothesis.hpp"
#include "ofdm/lts_cfo_update.hpp"
#include "ofdm/cpe_cfo.hpp"
#include "sync/chirp_phantom.hpp"
#include "sync/chirp_sync.hpp"
#include "ultra/band_plan.hpp"

#include <cmath>
#include <complex>
#include <cstdio>
#include <limits>
#include <random>
#include <string>
#include <vector>

using namespace ultra;

namespace {
// The uncertified prior of the two production OFDM geometries: each chirp's multipath phantom bound
// over the delays its CP decodes (INV-CFO-PHANTOM-001). Wideband: 300 -> 2700 Hz in 500 ms (kappa
// 10 samples/Hz), MEDIUM CP 96 = 2 ms. 500 Hz: 1250 -> 1750 Hz in 500 ms (kappa 48), CP 192.
double widePhantomBoundHz() {
    return ultra::sync::chirpPhantomBoundHz(ultra::sync::ChirpConfig{}, 96.0 / 48000.0);
}
double narrowPhantomBoundHz() {
    ultra::sync::ChirpConfig c;
    c.f_start = ultra::band_plan::kNarrowChirp.low_hz;
    c.f_end = ultra::band_plan::kNarrowChirp.high_hz;
    c.duration_ms = 500.0f;
    return ultra::sync::chirpPhantomBoundHz(c, 192.0 / 48000.0);
}
double widePrior() { return ultra::lts_cfo::uncertifiedPriorSigmaHz(widePhantomBoundHz()); }
double narrowPrior() { return ultra::lts_cfo::uncertifiedPriorSigmaHz(narrowPhantomBoundHz()); }

int g_fail = 0;
void check(bool ok, const char* msg) {
    std::printf("%s %s\n", ok ? "ok:  " : "FAIL:", msg);
    if (!ok) ++g_fail;
}
}  // namespace

int main() {
    const double T = 1120.0 / 48000.0;  // production symbol period (1024 + MEDIUM CP 96)
    std::mt19937_64 rng(2026);

    // 1. Standard error vs Monte Carlo.
    for (double phase_sigma : {0.15, 0.35, 0.7}) {
        const int n = 47;
        const int trials = 4000;
        std::normal_distribution<double> nd(0.0, phase_sigma);
        double sum_sq_err = 0.0, sum_pred = 0.0;
        for (int t = 0; t < trials; ++t) {
            std::complex<double> S(0, 0);
            for (int l = 0; l < n; ++l) S += std::polar(1.0, nd(rng));
            const double c = std::abs(S) / n;
            const double est_hz = std::arg(S) / (2.0 * M_PI * T);
            sum_sq_err += est_hz * est_hz;
            sum_pred += lts_cfo::residualSigmaHz(c, n, T);
        }
        const double mc = std::sqrt(sum_sq_err / trials);
        const double pred = sum_pred / trials;
        char m[160];
        std::snprintf(m, sizeof(m), "phase sigma %.2f rad: predicted SE %.3f Hz vs Monte Carlo %.3f Hz",
                      phase_sigma, pred, mc);
        check(std::abs(pred - mc) / mc < 0.12, m);
    }

    // 2. Evidence threshold false-alarm rate on noise.
    {
        const int n = 47;
        const int trials = 200000;
        std::uniform_real_distribution<double> ud(-M_PI, M_PI);
        int over = 0;
        for (int t = 0; t < trials; ++t) {
            std::complex<double> S(0, 0);
            for (int l = 0; l < n; ++l) S += std::polar(1.0, ud(rng));
            if (std::norm(S) / n >= lts_cfo::kEvidenceChi) ++over;
        }
        const double p = static_cast<double>(over) / trials;
        char m[128];
        std::snprintf(m, sizeof(m), "noise chi >= ln(1000): P = %.5f (expected 0.001)", p);
        check(p > 0.0006 && p < 0.0015, m);
    }

    // 3. Uncertified (dual-chirp) prior sigma: uniform over the chirp's phantom bound B, B / sqrt 3;
    //    no bound, no information.
    {
        const double B = widePhantomBoundHz();
        const double s = widePrior();
        char m[128];
        std::snprintf(m, sizeof(m), "uncertified prior sigma = %.3f Hz = B / sqrt 3, B %.3f Hz", s, B);
        check(std::abs(s - B / std::sqrt(3.0)) < 1e-12 && B > 4.8 && B < 5.0, m);
        check(std::isinf(lts_cfo::uncertifiedPriorSigmaHz(0.0)) &&
                  std::isinf(lts_cfo::uncertifiedPriorSigmaHz(NAN)),
              "no phantom bound: the prior carries no information");
    }

    // 4. Gain limits.
    {
        const double chirp = widePrior();
        check(lts_cfo::gain(0.0, 0.2) == 0.0, "certified prior: K = 0 (frame keeps the certified CFO)");
        check(lts_cfo::gain(INFINITY, 0.2) == 1.0, "no prior information: K = 1");
        check(lts_cfo::gain(chirp, 0.2) > 0.99, "uncertified chirp vs LTS sigma 0.2 Hz: K > 0.99");
        check(lts_cfo::gain(chirp, 0.5) > 0.96, "uncertified chirp vs LTS sigma 0.5 Hz: K > 0.96");
        check(lts_cfo::gain(chirp, 3.0) < 0.5, "a very noisy LTS (sigma 3 Hz) gets less than half the weight");
        check(lts_cfo::gain(chirp, INFINITY) == 0.0, "undefined LTS sigma: K = 0");
    }

    // 5. The full decision on simulated LTS pairs (47 carriers, 0.35 rad per-carrier noise):
    //    a right prior (true residual 0) is almost never corrected; a 2.5 Hz chirp phantom is
    //    always corrected to within 3 sigma; a certified prior is never corrected.
    {
        const double chirp = widePrior();
        std::normal_distribution<double> nd(0.0, 0.35);
        const int n = 47, trials = 20000;
        auto measure = [&](double true_hz, double& r, double& sig) {
            std::complex<double> S(0, 0);
            const double rot = 2.0 * M_PI * true_hz * T;
            for (int l = 0; l < n; ++l) S += std::polar(1.0, rot + nd(rng));
            r = std::arg(S) / (2.0 * M_PI * T);
            sig = lts_cfo::residualSigmaHz(std::abs(S) / n, n, T);
        };
        int false_corr = 0, phantom_fixed = 0, certified_moved = 0;
        for (int t = 0; t < trials; ++t) {
            double r, sig;
            measure(0.0, r, sig);
            if (lts_cfo::frameCorrectionHz(r, sig, chirp, n) != 0.0) ++false_corr;
            if (lts_cfo::frameCorrectionHz(r, sig, 0.0, n) != 0.0) ++certified_moved;
            measure(2.5, r, sig);
            const double c = lts_cfo::frameCorrectionHz(r, sig, chirp, n);
            if (std::abs(c - 2.5) < 3.0 * sig) ++phantom_fixed;
        }
        char m[160];
        std::snprintf(m, sizeof(m), "right prior: corrected on %.3f %% of frames (expected 0.27 %%)",
                      100.0 * false_corr / trials);
        check(false_corr > trials * 0.0012 && false_corr < trials * 0.0045, m);
        std::snprintf(m, sizeof(m), "2.5 Hz chirp phantom: corrected on %.2f %% of frames", 100.0 * phantom_fixed / trials);
        check(phantom_fixed > trials * 0.99, m);
        check(certified_moved == 0, "certified prior: never corrected");
    }

    // 5. CPE-trajectory frame CFO.
    {
        for (int K : {7, 28}) {
            const double true_hz = 1.9;
            const double phase_sigma = 0.1;  // 12 pilots at ~6 dB
            const int trials = 4000;
            std::normal_distribution<double> nd(0.0, phase_sigma);
            double sum_err = 0.0, sum_sq_err = 0.0, sum_sigma = 0.0;
            int beyond = 0, significant = 0;
            for (int t = 0; t < trials; ++t) {
                std::vector<float> theta(K);
                for (int k = 0; k < K; ++k) {
                    theta[k] = static_cast<float>(0.4 + 2.0 * M_PI * true_hz * T * k + nd(rng));
                }
                const auto e = cpe_cfo::fromTrajectory(theta, T);
                const double err = e.cfo_hz - true_hz;
                sum_err += err;
                sum_sq_err += err * err;
                sum_sigma += e.sigma_hz;
                if (std::abs(err) > lts_cfo::significanceThreshold(K - 1) * e.sigma_hz) ++beyond;
                if (cpe_cfo::significant(e, lts_cfo::significanceThreshold(K - 1))) ++significant;
            }
            const double rms = std::sqrt(sum_sq_err / trials);
            const double pred = phase_sigma * std::sqrt(12.0 / (K * (double(K) * K - 1.0))) /
                                (2.0 * M_PI * T);
            char m[200];
            std::snprintf(m, sizeof(m),
                          "cpe K=%d: bias %.4f Hz, rms %.3f Hz vs law %.3f, mean stated sigma %.3f, "
                          "beyond t*sigma %.2f %%",
                          K, sum_err / trials, rms, pred, sum_sigma / trials, 100.0 * beyond / trials);
            check(std::abs(sum_err / trials) < 3.0 * rms / std::sqrt(double(trials)) &&
                      std::abs(rms / pred - 1.0) < 0.1 && std::abs(sum_sigma / trials / pred - 1.0) < 0.15 &&
                      beyond < trials * 0.012,
                  m);
            check(significant > trials * 0.99, "cpe: a 1.9 Hz error is significant on every frame");
        }
        // The unwrap (cpe_cfo::kMaxExpectedSlips). 500 Hz grid, 4 Hz error: T = 2240 / 48000 s, an
        // increment of 1.17 rad per symbol over 72 symbols. The trajectory is built the way the
        // demodulator builds it: each phase observed wrapped, unwrapped against the previous one.
        {
            const double Tn = 2240.0 / 48000.0;
            const double f = 4.0;
            auto unwrapped = [&](double noise, int K, std::mt19937& g) {
                std::normal_distribution<double> n(0.0, noise);
                std::vector<float> th;
                for (int k = 0; k < K; ++k) {
                    float obs = static_cast<float>(
                        std::remainder(0.3 + 2.0 * M_PI * f * Tn * k + n(g), 2.0 * M_PI));
                    if (!th.empty()) {
                        const float prev = th.back();
                        obs = prev + std::remainder(obs - prev, 2.0f * static_cast<float>(M_PI));
                    }
                    th.push_back(obs);
                }
                return th;
            };
            std::mt19937 g(5);
            int clean_ok = 0, faded_kept = 0, faded_kept_biased = 0;
            double clean_worst = 0.0;
            for (int t = 0; t < 500; ++t) {
                const auto c = cpe_cfo::fromTrajectory(unwrapped(0.1, 72, g), Tn);
                if (std::isfinite(c.sigma_hz)) {
                    ++clean_ok;
                    clean_worst = std::max(clean_worst, std::abs(c.cfo_hz - f));
                }
                const auto d = cpe_cfo::fromTrajectory(unwrapped(1.0, 72, g), Tn);
                if (std::isfinite(d.sigma_hz)) {
                    ++faded_kept;
                    if (std::abs(d.cfo_hz - f) > 3.0 * d.sigma_hz) ++faded_kept_biased;
                }
            }
            char m[220];
            std::snprintf(m, sizeof(m),
                          "cpe unwrap: 4 Hz at 500 Hz, phase noise 0.1 rad: %d of 500 kept (worst error "
                          "%.3f Hz); 1.0 rad (a fade): %d kept, %d of them biased beyond 3 sigma",
                          clean_ok, clean_worst, faded_kept, faded_kept_biased);
            check(clean_ok == 500 && clean_worst < 0.05 && faded_kept_biased == 0, m);
            // One slip, low noise: the increment that wrapped is an outlier of the scatter.
            std::vector<float> slipped;
            for (int k = 0; k < 72; ++k) {
                slipped.push_back(static_cast<float>(2.0 * M_PI * f * Tn * k -
                                                     (k >= 36 ? 2.0 * M_PI : 0.0) +
                                                     0.05 * std::sin(1.7 * k)));
            }
            const auto s1 = cpe_cfo::fromTrajectory(slipped, Tn);
            std::snprintf(m, sizeof(m), "cpe unwrap: one 2 pi slip mid-frame (slope reads %.2f Hz, "
                          "expected slips %.2f) is no measurement", s1.cfo_hz, s1.expected_slips);
            check(!std::isfinite(s1.sigma_hz) && !cpe_cfo::certifies(cpe_cfo::FrameMeasurement{s1, 1.0, 0.0}), m);
        }
        const auto short_e = cpe_cfo::fromTrajectory({0.0f, 0.1f, 0.2f}, T);
        check(!std::isfinite(short_e.cfo_hz) && !std::isfinite(short_e.sigma_hz),
              "cpe: fewer than 4 symbols give no estimate");
        cpe_cfo::FrameMeasurement fine, coarse, exact, none;
        fine.cpe.sigma_hz = 0.1;   fine.lts_sigma_hz = 0.4;
        coarse.cpe.sigma_hz = 0.9; coarse.lts_sigma_hz = 0.4;
        exact.cpe.sigma_hz = 1e-6; exact.lts_sigma_hz = 0.0;
        check(cpe_cfo::certifies(fine), "cpe: a frame measured finer than its LTS certifies");
        check(!cpe_cfo::certifies(coarse), "cpe: a coarser frame does not certify");
        check(cpe_cfo::certifies(exact), "cpe: a noise-free frame certifies");
        check(!cpe_cfo::certifies(none), "cpe: no measurement, no certificate");
        cpe_cfo::Estimate ambiguous;
        ambiguous.cfo_hz = -0.60; ambiguous.sigma_hz = 0.16;  // 3.75 sigma, below t(5) = 5.2
        check(!cpe_cfo::significant(ambiguous, lts_cfo::significanceThreshold(6)) &&
                  !cpe_cfo::confirms(ambiguous, false, lts_cfo::kSignificanceSigmas),
              "cpe: a reading between 3 sigma and the t threshold neither corrects nor confirms");
        cpe_cfo::Estimate quiet;
        quiet.cfo_hz = 0.2; quiet.sigma_hz = 0.16;
        check(cpe_cfo::confirms(quiet, false, lts_cfo::kSignificanceSigmas) &&
                  cpe_cfo::confirms(ambiguous, true, lts_cfo::kSignificanceSigmas),
              "cpe: a reading inside 3 sigma, or an applied one, confirms");
    }

    // 5b. The step hypothesis is the frame's finest reading (cfo_step::finest, INV-CFO-007).
    // The measured case (BUG-CFO-STEP-COARSE-READING-ADOPTED): a QPSK R1/4 frame at AWGN 3 dB ran
    // at a certified 5.3 Hz on a 7.3 Hz link; its LTS pair read a step to 8.81 Hz (sigma 1.3), its
    // pilots +2.0 +- 0.05 Hz over 28 symbols. The pair's reading decodes too (inside the CPE
    // capture) and was adopted 1.5 Hz off the link; the slope's is the link.
    {
        auto frame = [](double lts_step, double lts_sigma, double cpe, double cpe_sigma, int K) {
            cpe_cfo::FrameMeasurement m;
            m.lts_step_cfo_hz = lts_step;
            m.lts_sigma_hz = lts_sigma;
            m.cpe.cfo_hz = cpe;
            m.cpe.sigma_hz = cpe_sigma;
            m.cpe.symbols = K;
            return m;
        };
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();
        const auto both = cfo_step::finest(frame(8.81, 1.3, 2.0, 0.05, 28), 5.3, false);
        check(both.valid() && both.from_slope && std::abs(both.cfo_hz - 7.3) < 1e-9,
              "step: the slope is the hypothesis when it is finer than the pair and agrees with it");
        // The pair read a step its slope does not see (a false pair on a frame that failed for
        // another reason): the finer reading says the frame ran at the right CFO.
        const auto quiet = cfo_step::finest(frame(8.81, 1.3, 0.02, 0.05, 28), 7.3, false);
        check(!quiet.valid(), "step: a slope that reads no error and agrees with the pair: no step");
        // A 4 Hz step on the 500 Hz grid at 10 dB: both read it, the slope finer.
        const auto narrow = cfo_step::finest(frame(11.25, 0.15, 3.98, 0.03, 20), 7.3, false);
        check(narrow.from_slope && std::abs(narrow.cfo_hz - 11.28) < 1e-9,
              "step: a real step both readings see is taken at the slope's reading");
        // Disagreement beyond the joint error: an alias of a step past half the symbol rate (the
        // slope is ambiguous modulo 1/T_sym = 20.8 Hz at 500 Hz), or a bent slope - the pair stays.
        const auto alias = cfo_step::finest(frame(18.3, 0.3, 11.0 - 20.8, 0.05, 20), 7.3, false);
        check(alias.valid() && !alias.from_slope && std::abs(alias.cfo_hz - 18.3) < 1e-9,
              "step: a slope that disagrees with the pair (an alias) leaves the pair's step");
        // A slope coarser than the pair (a short frame) never overrules it.
        const auto coarse = cfo_step::finest(frame(9.3, 0.2, 0.5, 0.4, 5), 7.3, false);
        check(coarse.valid() && !coarse.from_slope && std::abs(coarse.cfo_hz - 9.3) < 1e-9,
              "step: a slope coarser than the pair leaves the pair's step");
        // No pair step: only a lone frame asks its slope alone.
        const auto lone = cfo_step::finest(frame(nan, 1.3, 2.0, 0.05, 28), 5.3, true);
        const auto member = cfo_step::finest(frame(nan, 1.3, 2.0, 0.05, 28), 5.3, false);
        check(lone.from_slope && std::abs(lone.cfo_hz - 7.3) < 1e-9 && !member.valid(),
              "step: without a pair step the slope asks only for a lone frame");
        const auto unmeasured = cfo_step::finest(frame(nan, 1.3, nan, inf, 2), 5.3, true);
        check(!unmeasured.valid(), "step: nothing measured, no hypothesis");
        check(std::string(both.readingName()) == "pilot phase slope" &&
                  std::string(alias.readingName()) == "LTS",
              "step: the hypothesis names its reading");
    }

    // 6. The phantom bound: the prior's support, tested with the reading's own errors.
    {
        using lts_cfo::Decision;
        const int n = 47;
        // Wideband: chirp 300 -> 2700 Hz in 500 ms (kappa 10 samples/Hz), MEDIUM CP 96 = 2 ms, the
        // ITU Poor design delay. 500 Hz: chirp 1250 -> 1750 Hz in 500 ms (kappa 48), CP 192. The
        // supports are the chirps' computed bounds (test_chirp_phantom): ~4.9 and ~2.3 Hz, above
        // the old CP / (2 kappa) 4.8 and 2.0 by the overlapping main lobes.
        const double chirp = widePrior();
        const double narrow = narrowPrior();
        const double B = lts_cfo::phantomBoundHz(chirp);
        char m[200];
        std::snprintf(m, sizeof(m), "phantom bound: wideband %.3f Hz (chirp bound %.3f), 500 Hz %.3f Hz (chirp bound %.3f)",
                      B, widePhantomBoundHz(), lts_cfo::phantomBoundHz(narrow), narrowPhantomBoundHz());
        check(std::abs(B - widePhantomBoundHz()) < 1e-9 &&
                  std::abs(lts_cfo::phantomBoundHz(narrow) - narrowPhantomBoundHz()) < 1e-9 &&
                  B >= 4.8 && narrowPhantomBoundHz() >= 2.0, m);
        check(lts_cfo::phantomBoundHz(0.0) == 0.0 && std::isinf(lts_cfo::phantomBoundHz(INFINITY)),
              "phantom bound: certified prior 0, no-information prior unbounded");

        // A residual at the bound + 1 sigma_r on the 2 ms geometry: the true phantom at the bound
        // read one sigma high. The hard |r| < 5 Hz test refused it; it is applied (K r, sign kept).
        const double sig = lts_cfo::residualSigmaHz(0.85, n, T);
        for (double sign : {1.0, -1.0}) {
            const double r = sign * (B + sig);
            const auto d = lts_cfo::frameCorrection(r, sig, chirp, n);
            std::snprintf(m, sizeof(m),
                          "r = %+.2f Hz (bound %.1f + sigma_r %.2f): applied %+.2f Hz", r, B, sig,
                          d.correction_hz);
            check(d.decision == Decision::Applied &&
                      std::abs(d.correction_hz - lts_cfo::gain(chirp, sig) * r) < 1e-12,
                  m);
        }
        // The GUI case (ITU Poor 15 dB, first descriptor): r = -6.44 Hz at coh 0.85.
        {
            const auto d = lts_cfo::frameCorrection(-6.44, sig, chirp, n);
            std::snprintf(m, sizeof(m), "GUI Poor 15 dB r = -6.44 Hz coh 0.85 (sigma %.2f): applied %+.2f Hz",
                          sig, d.correction_hz);
            check(d.decision == Decision::Applied && d.correction_hz < -5.5, m);
        }
        // The reading also carries the channel's own frequency (design Doppler sigma_D 0.5 Hz):
        // a flat fade's common Doppler leaves the coherence at ~1. Measured cases: wideband ITU
        // Poor 18 dB r = -5.69 Hz at coh 0.97 (sigma_r 0.22 Hz, truth -4.8 Hz) and 500 Hz Moderate
        // 20 dB r = +2.55 Hz at coh 1.00 (sigma_r 0.07 Hz, truth +2.0 Hz) - both applied; a 500 Hz
        // reading beyond the support plus its errors (~4.4 Hz at sigma_r 0.15 Hz) is no phantom of
        // that grid and is refused.
        {
            const double s97 = lts_cfo::residualSigmaHz(0.97, n, T);
            const auto d = lts_cfo::frameCorrection(-5.69, s97, chirp, n);
            std::snprintf(m, sizeof(m), "wideband flat-ish fade r = -5.69 Hz (sigma_r %.2f): applied %+.2f Hz",
                          s97, d.correction_hz);
            check(d.decision == Decision::Applied, m);
            const int n500 = 18;
            const auto d2 = lts_cfo::frameCorrection(2.55, 0.07, narrow, n500);
            check(d2.decision == Decision::Applied, "500 Hz flat fade r = +2.55 Hz (sigma_r 0.07): applied");
            const double r3 = lts_cfo::phantomBoundHz(narrow) +
                              lts_cfo::significanceThreshold(n500) *
                                  std::sqrt(0.15 * 0.15 + lts_cfo::kDesignDopplerSigmaHz * lts_cfo::kDesignDopplerSigmaHz) +
                              0.3;
            const auto d3 = lts_cfo::frameCorrection(r3, 0.15, narrow, n500);
            std::snprintf(m, sizeof(m), "500 Hz r = %.2f Hz (sigma_r 0.15): beyond the support's reach, refused", r3);
            check(d3.decision == Decision::BeyondPhantomBound, m);
        }
        // Just past bound + t sqrt(sigma_r^2 + sigma_D^2): refused.
        {
            const double sd = lts_cfo::kDesignDopplerSigmaHz;
            const double r = B + lts_cfo::significanceThreshold(n) * std::sqrt(sig * sig + sd * sd) + 0.01;
            check(lts_cfo::frameCorrection(r, sig, chirp, n).decision == Decision::BeyondPhantomBound &&
                      lts_cfo::frameCorrectionHz(r, sig, chirp, n) == 0.0,
                  "r = bound + t sqrt(sigma_r^2 + sigma_D^2) + 0.01 Hz: beyond the phantom bound, refused");
        }
        // 15 Hz on a flat channel (coherence 0.99: sigma_r ~0.1 Hz) and on a noisy pair (0.85).
        for (double coh : {0.99, 0.85}) {
            const double s = lts_cfo::residualSigmaHz(coh, n, T);
            const auto d = lts_cfo::frameCorrection(15.0, s, chirp, n);
            std::snprintf(m, sizeof(m), "15 Hz residual at coh %.2f (sigma %.2f Hz): refused", coh, s);
            check(d.decision == Decision::BeyondPhantomBound && d.correction_hz == 0.0, m);
        }
        // A certified prior is untouched whatever r reads.
        for (double r : {B + sig, -6.44, 15.0}) {
            const auto d = lts_cfo::frameCorrection(r, sig, 0.0, n);
            std::snprintf(m, sizeof(m), "certified prior, r = %+.2f Hz: untouched", r);
            check(d.decision == Decision::CertifiedPrior && d.correction_hz == 0.0, m);
        }
        // Within the noise: not significant.
        check(lts_cfo::frameCorrection(0.5 * sig, sig, chirp, n).decision == Decision::NotSignificant,
              "r = 0.5 sigma_r: not significant");

        // Monte Carlo (47 carriers, 0.35 rad per-carrier phase noise, sigma_r ~0.35 Hz): a true
        // phantom exactly at the bound, and a true 15 Hz offset on a flat channel (0.1 rad).
        const int trials = 20000;
        auto measure = [&](double true_hz, double phase_sigma, double& r, double& s) {
            std::normal_distribution<double> nd(0.0, phase_sigma);
            std::complex<double> S(0, 0);
            const double rot = 2.0 * M_PI * true_hz * T;
            for (int l = 0; l < n; ++l) S += std::polar(1.0, rot + nd(rng));
            r = std::arg(S) / (2.0 * M_PI * T);
            s = lts_cfo::residualSigmaHz(std::abs(S) / n, n, T);
        };
        int at_bound_applied = 0, at_bound_old_rule = 0, at_bound_close = 0, far_applied = 0;
        for (int t = 0; t < trials; ++t) {
            const double truth = (t % 2 == 0) ? -B : B;
            double r, s;
            measure(truth, 0.35, r, s);
            const auto d = lts_cfo::frameCorrection(r, s, chirp, n);
            if (d.decision == Decision::Applied) {
                ++at_bound_applied;
                if (std::abs(d.correction_hz - truth) < 3.0 * s + (1.0 - lts_cfo::gain(chirp, s)) * B) {
                    ++at_bound_close;
                }
            }
            if (lts_cfo::frameCorrectionHz(r, s, chirp, n) != 0.0 && std::abs(r) < 5.0) ++at_bound_old_rule;
            measure(15.0, 0.1, r, s);
            if (lts_cfo::frameCorrectionHz(r, s, chirp, n) != 0.0) ++far_applied;
        }
        std::snprintf(m, sizeof(m),
                      "true phantom at the bound: applied on %.2f %% of frames (hard 5 Hz test: %.1f %%), "
                      "%.2f %% of those within 3 sigma",
                      100.0 * at_bound_applied / trials, 100.0 * at_bound_old_rule / trials,
                      at_bound_applied ? 100.0 * at_bound_close / at_bound_applied : 0.0);
        check(at_bound_applied > trials * 0.995 && at_bound_close > at_bound_applied * 0.99 &&
                  at_bound_old_rule < trials * 0.85,
              m);
        std::snprintf(m, sizeof(m), "true 15 Hz on a flat channel: applied on %d of %d frames", far_applied, trials);
        check(far_applied == 0, m);
    }

    // 7. The CFO-step hypothesis (BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION): a failed frame is
    //    demodulated again at prior + r only when r is evidence of a real pair, significant, and
    //    beyond what the prior explains (its support B, 0 when certified, plus t sqrt(sigma_r^2 +
    //    sigma_D^2)); never when the LTS stage applied r.
    {
        const double chirp = widePrior();
        const double narrow = narrowPrior();
        const double T500 = 2240.0 / 48000.0;  // 500 Hz symbol period (2048 + CP 192)
        const int n500 = 16;                   // the 500 Hz descriptor's LTS carriers
        const double chi_ok = 15.8;            // the GUI descriptor's pair chi
        char m[200];
        // The GUI case: certified prior, r = +3.96 Hz, sigma_r 0.10 Hz, 16 carriers.
        {
            const double h = lts_cfo::stepHypothesisHz(3.96, 0.10, 0.0, n500, chi_ok);
            std::snprintf(m, sizeof(m), "step: certified prior, 500 Hz r = +3.96 Hz sigma 0.10: hypothesis %+.2f Hz", h);
            check(h == 3.96, m);
        }
        // An uncertified 500 Hz prior off by more than its support explains (~2.3 Hz + t sqrt(sigma_r^2 +
        // sigma_D^2) = ~4.1 Hz at sigma_r 0.15, 18 carriers): the frame correction refuses it; the
        // step hypothesis takes it. (4.0 Hz was refused on the old 2.0 Hz support; the computed one
        // explains it, and the LTS stage applies it.)
        {
            const double sd = lts_cfo::kDesignDopplerSigmaHz;
            const double r = lts_cfo::phantomBoundHz(narrow) +
                             lts_cfo::significanceThreshold(18) * std::sqrt(0.15 * 0.15 + sd * sd) + 0.3;
            const double h = lts_cfo::stepHypothesisHz(r, 0.15, narrow, 18, chi_ok);
            std::snprintf(m, sizeof(m), "step: uncertified 500 Hz prior, r = %.2f Hz refused by the correction, hypothesis %.2f Hz", r, h);
            check(lts_cfo::frameCorrection(r, 0.15, narrow, 18).decision ==
                          lts_cfo::Decision::BeyondPhantomBound && h == r,
                  m);
            check(lts_cfo::frameCorrection(4.0, 0.15, narrow, 18).decision == lts_cfo::Decision::Applied &&
                      std::isnan(lts_cfo::stepHypothesisHz(4.0, 0.15, narrow, 18, chi_ok)),
                  "step: uncertified 500 Hz prior, r = 4.0 Hz inside the computed support: applied, no hypothesis");
        }
        // Applied by the LTS stage (an uncertified wideband prior, r inside the support): no hypothesis.
        check(std::isnan(lts_cfo::stepHypothesisHz(4.0, 0.15, chirp, 47, chi_ok)),
              "step: r applied by the LTS stage -> no hypothesis");
        // Not significant, inside the certified prior's explanation, or no pair evidence: none.
        check(std::isnan(lts_cfo::stepHypothesisHz(0.3, 0.15, 0.0, n500, chi_ok)),
              "step: certified prior, r = 0.3 Hz (2 sigma) -> no hypothesis");
        {
            const double t = lts_cfo::significanceThreshold(n500);
            const double edge = t * std::sqrt(0.10 * 0.10 + lts_cfo::kDesignDopplerSigmaHz *
                                                                lts_cfo::kDesignDopplerSigmaHz);
            std::snprintf(m, sizeof(m),
                          "step: certified prior, r just inside t sqrt(sigma_r^2 + sigma_D^2) = %.2f Hz -> "
                          "none, just beyond -> hypothesis", edge);
            check(std::isnan(lts_cfo::stepHypothesisHz(edge - 0.01, 0.10, 0.0, n500, chi_ok)) &&
                      lts_cfo::stepHypothesisHz(edge + 0.01, 0.10, 0.0, n500, chi_ok) == edge + 0.01,
                  m);
            check(std::isnan(lts_cfo::stepHypothesisHz(1.0, 0.10, 0.0, n500, chi_ok)),
                  "step: certified prior, r = 1.0 Hz at sigma 0.10 (10 sigma, but inside the channel's "
                  "own Doppler) -> no hypothesis");
        }
        check(std::isnan(lts_cfo::stepHypothesisHz(3.96, 0.10, 0.0, n500, lts_cfo::kEvidenceChi - 0.1)),
              "step: chi below ln(1000) (no real pair) -> no hypothesis");
        check(std::isnan(lts_cfo::stepHypothesisHz(3.96, INFINITY, 0.0, n500, chi_ok)) &&
                  std::isnan(lts_cfo::stepHypothesisHz(NAN, 0.1, 0.0, n500, chi_ok)),
              "step: undefined sigma or reading -> no hypothesis");
        // Sign kept.
        check(lts_cfo::stepHypothesisHz(-4.2, 0.12, 0.0, n500, chi_ok) == -4.2,
              "step: certified prior, r = -4.2 Hz -> hypothesis -4.2 Hz");

        // Monte Carlo, 500 Hz geometry: a certified prior that is RIGHT on a channel whose own
        // frequency over the pair scatters by sigma_D (Gaussian), flat (0.1 rad per-carrier noise):
        // the hypothesis fires on <= 0.5 % of frames (the 3-sigma level's one-sided tail is
        // 0.135 %); a true 4 Hz step fires on > 99.5 % and the hypothesis lands within t sigma_r
        // (sigma_r estimated from the same 16 phasors: a t statistic, as in the significance test).
        const int trials = 20000;
        std::normal_distribution<double> dop(0.0, lts_cfo::kDesignDopplerSigmaHz);
        auto measure = [&](double true_hz, double phase_sigma, int n, double Ts, double& r, double& s,
                           double& chi) {
            std::normal_distribution<double> nd(0.0, phase_sigma);
            std::complex<double> S(0, 0);
            const double rot = 2.0 * M_PI * true_hz * Ts;
            for (int l = 0; l < n; ++l) S += std::polar(1.0, rot + nd(rng));
            r = std::arg(S) / (2.0 * M_PI * Ts);
            s = lts_cfo::residualSigmaHz(std::abs(S) / n, n, Ts);
            chi = std::norm(S) / n;
        };
        int false_steps = 0, true_steps = 0, true_close = 0;
        for (int t = 0; t < trials; ++t) {
            double r, s, chi;
            measure(dop(rng), 0.1, n500, T500, r, s, chi);
            if (std::isfinite(lts_cfo::stepHypothesisHz(r, s, 0.0, n500, chi))) ++false_steps;
            measure(4.0, 0.1, n500, T500, r, s, chi);
            const double h = lts_cfo::stepHypothesisHz(r, s, 0.0, n500, chi);
            if (std::isfinite(h)) {
                ++true_steps;
                if (std::abs(h - 4.0) < lts_cfo::significanceThreshold(n500) * s) ++true_close;
            }
        }
        std::snprintf(m, sizeof(m),
                      "step, 500 Hz certified prior: Doppler-only frames %.3f %%, true 4 Hz step %.2f %% "
                      "(%.2f %% within t sigma_r)",
                      100.0 * false_steps / trials, 100.0 * true_steps / trials,
                      true_steps ? 100.0 * true_close / true_steps : 0.0);
        check(false_steps <= trials / 200 && true_steps > trials * 0.995 &&
                  true_close > true_steps * 0.99,
              m);
        // Wideband geometry (47 carriers, T = 1120 / 48000), 4 Hz: the same rule fires.
        int wide_steps = 0;
        for (int t = 0; t < 2000; ++t) {
            double r, s, chi;
            measure(4.0, 0.2, 47, T, r, s, chi);
            if (std::isfinite(lts_cfo::stepHypothesisHz(r, s, 0.0, 47, chi))) ++wide_steps;
        }
        std::snprintf(m, sizeof(m), "step, wideband certified prior, true 4 Hz: hypothesis on %d of 2000", wide_steps);
        check(wide_steps > 1990, m);
    }

    if (g_fail == 0) {
        std::printf("PASS: LTS CFO update\n");
        return 0;
    }
    std::printf("%d FAILURE(S)\n", g_fail);
    return 1;
}
