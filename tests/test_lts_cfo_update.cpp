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
//  6. phantom bound (BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA): the prior's support B = CP/(2 kappa)
//     (4.8 Hz wideband MEDIUM CP = the 2 ms ITU Poor design delay; 2.0 Hz on the 500 Hz grid); a
//     residual at B + 1 sigma_r on the 2 ms geometry is applied (and the GUI's r = -6.44 Hz at coh
//     0.85); flat-fade readings carrying the channel's Doppler (-5.69 Hz wideband, +2.55 Hz at
//     500 Hz) are applied, a 4 Hz reading at 500 Hz is refused; a 15 Hz residual on a flat channel
//     is refused; a certified prior is never moved; Monte Carlo: a true phantom AT the bound is
//     corrected on > 99.5 % of frames (the hard |r| < 5 Hz test: ~70 %), a true 15 Hz offset never.
#include "ofdm/lts_cfo_update.hpp"
#include "ofdm/cpe_cfo.hpp"

#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>

using namespace ultra;

namespace {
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

    // 3. Uncertified (dual-chirp) prior sigma from geometry.
    {
        const double s = lts_cfo::uncertifiedPriorSigmaHz(96.0, 48000.0, 300.0, 2700.0, 0.5);
        char m[96];
        std::snprintf(m, sizeof(m), "uncertified prior sigma = %.3f Hz (expected 2.771)", s);
        check(std::abs(s - 96.0 / (20.0 * std::sqrt(3.0))) < 1e-9, m);
    }

    // 4. Gain limits.
    {
        const double chirp = lts_cfo::uncertifiedPriorSigmaHz(96.0, 48000.0, 300.0, 2700.0, 0.5);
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
        const double chirp = lts_cfo::uncertifiedPriorSigmaHz(96.0, 48000.0, 300.0, 2700.0, 0.5);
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

    // 6. The phantom bound: the prior's support, tested with the reading's own errors.
    {
        using lts_cfo::Decision;
        const int n = 47;
        // Wideband: chirp 300 -> 2700 Hz in 500 ms (kappa 10 samples/Hz), MEDIUM CP 96 = 2 ms, the
        // ITU Poor design delay. 500 Hz: chirp 1250 -> 1750 Hz in 500 ms (kappa 48), CP 192.
        const double chirp = lts_cfo::uncertifiedPriorSigmaHz(96.0, 48000.0, 300.0, 2700.0, 0.5);
        const double narrow = lts_cfo::uncertifiedPriorSigmaHz(192.0, 48000.0, 1250.0, 1750.0, 0.5);
        const double B = lts_cfo::phantomBoundHz(chirp);
        char m[200];
        std::snprintf(m, sizeof(m), "phantom bound: wideband %.3f Hz (expected 4.8), 500 Hz %.3f Hz (expected 2.0)",
                      B, lts_cfo::phantomBoundHz(narrow));
        check(std::abs(B - 4.8) < 1e-9 && std::abs(lts_cfo::phantomBoundHz(narrow) - 2.0) < 1e-9, m);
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
        // reading of 4 Hz (sigma_r 0.15 Hz) is no phantom of that grid and is refused.
        {
            const double s97 = lts_cfo::residualSigmaHz(0.97, n, T);
            const auto d = lts_cfo::frameCorrection(-5.69, s97, chirp, n);
            std::snprintf(m, sizeof(m), "wideband flat-ish fade r = -5.69 Hz (sigma_r %.2f): applied %+.2f Hz",
                          s97, d.correction_hz);
            check(d.decision == Decision::Applied, m);
            const int n500 = 18;
            const auto d2 = lts_cfo::frameCorrection(2.55, 0.07, narrow, n500);
            check(d2.decision == Decision::Applied, "500 Hz flat fade r = +2.55 Hz (sigma_r 0.07): applied");
            const auto d3 = lts_cfo::frameCorrection(4.0, 0.15, narrow, n500);
            check(d3.decision == Decision::BeyondPhantomBound, "500 Hz r = 4.0 Hz (sigma_r 0.15): refused");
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

    if (g_fail == 0) {
        std::printf("PASS: LTS CFO update\n");
        return 0;
    }
    std::printf("%d FAILURE(S)\n", g_fail);
    return 1;
}
