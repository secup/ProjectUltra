#pragma once

// Frame-constant CFO update from the LTS pair. NEVER gate it on |CFO| magnitude or channel
// flatness (BUG-LTS-CFO-SEED-GATE): the prior's magnitude says nothing about its error (when the
// gate was written the decoder pre-corrected every frame and handed the demod 0 Hz, so a |CFO|
// test never held), and a flatness test is false on every Rayleigh channel — on fading the LTS
// then never corrects a wrong chirp CFO. Measured
// (measure_ack_fer, production geometry, ITU Moderate, 3 seeds x 48 frames): QPSK R1/2 14.6 % /
// 17.4 % FER at 20 / 26 dB under such a gate, 0.0 % / 0.0 % with the sync CFO forced to the
// simulator's true value.
//
// Model. Each frame starts from a PRIOR CFO (the tracked value, applied by pre-correction).
// The LTS pair (two identical training symbols one symbol period T apart) measures the
// residual r = arg(sum_l unit(H2_l H1_l*)) / (2 pi T) with standard error sigma_r (below).
// The prior's error is SPARSE, not Gaussian: an uncertified dual-chirp CFO is accurate almost
// always (every AWGN frame; every multipath frame whose dominant path did not change between
// the two chirps) and occasionally carries a large phantom (below). Under such a two-component
// prior the posterior-mean correction is ~0 while |r| is within the LTS's own noise and ~r once
// |r| is clearly beyond it, so the frame correction is:
//     significant = |r| > t sigma_r                             (is the prior wrong?)
//     consistent  = |r| - t sqrt(sigma_r^2 + sigma_D^2) <= B    (by a phantom? Support, below)
//     correction  = significant && consistent ? K r : 0,   K = P / (P + R)   (MMSE given that)
// t = significanceThreshold(n), the t_(n-1) quantile of the kSignificanceSigmas level.
// MEASURED why the test is needed: applying K r unconditionally (K ~ 1) took AWGN QPSK R1/2 at
// 6 dB from 0 % to 36.5 % FER — a 0.7 Hz-sigma LTS estimate replaced a chirp estimate that is
// accurate to << 0.1 Hz on a single-path channel (time-bandwidth product 1200).
//
// R. r is the circular mean of n unit phasors with mean resultant length c. For wrapped-normal
//   per-carrier phase noise the variance of the mean direction is (1 - c^4) / (2 n c^2) rad^2
//   (standard circular statistics: rho_2 = rho^4), converted to Hz^2 by 1 / (2 pi T)^2.
//
// P. The receiver knows which of two situations it is in.
//   - CERTIFIED (CFOTracker::pilotSeeded(): a decoded frame proved the tracked CFO since the
//     last reset/revoke; pilot-refined to < 0.1 Hz): P << R on any fading channel, K -> 0. The
//     frame keeps the certified prior; the pilots track the rest and the per-frame feedback
//     carries oscillator drift. (This is also exactly the pre-existing behaviour on fading.)
//   - UNCERTIFIED (a fresh dual-chirp estimate, or a revoked / rolled-back value): the
//     dual-chirp gap estimator reads CFO from the up- and down-chirp correlation-peak
//     POSITIONS. On multipath the dominant path can differ between the two chirps (they are
//     ~0.6 s apart, longer than the coherence time on ITU Moderate), moving one peak by about
//     the delay spread tau - a phantom of about tau / (2 kappa) Hz, kappa = fs / chirp_rate
//     samples per Hz, more where the two paths' main lobes overlap (their sum peaks outside the
//     paths). Any link OFDM can decode has tau <= CP, so the phantom is bounded by
//     B = sync::chirpPhantomBoundHz(chirp, CP) (INV-CFO-PHANTOM-001, computed from the chirp's
//     autocorrelation); a uniform (maximum-entropy) prior over that bound has sigma = B / sqrt 3.
//     Wideband CP 96, kappa 10: bound 4.9 Hz, sigma 2.83 Hz (measured phantoms: 2.4-3.1 Hz on ITU
//     Moderate, 1 ms = 48 samples -> 2.4 Hz).
//     With R of order 0.1-0.5 Hz, K = 0.97-0.999: the LTS measurement takes over.
//
// Support (BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA, 2026-12-05). The uncertified prior is uniform on
// [-B, B], B = sqrt(3) x its sigma (phantomBoundHz): the largest dominant-path switch of any
// channel this waveform decodes. On the design channel, ITU Poor (two equal paths 2 ms = CP apart),
// a switch is about the bound: the peak jumps ~96 samples, 96 / 20 = 4.8 Hz (4.9 the worst). The
// LTS does not read the CFO error alone: r = e + d + noise, with e the phantom (|e| <= B), d the
// channel's own frequency over the pair - a fading path's phase moves by its Doppler between the two
// LTS symbols - and noise of sigma_r. sigma_r comes from the spread ACROSS carriers, so it sees d
// only where the channel is frequency-selective; on a flat fade (every 500 Hz frame; a two-path
// wideband frame whose one path dominates) d is common to all carriers and coherence stays ~1.
// For a Gaussian Doppler spectrum of standard deviation sigma_D the pair's correlation is
// rho(T) = exp(-2 pi^2 sigma_D^2 T^2), so its phase step scatters by sqrt(1 - rho^2) ~ 2 pi sigma_D T
// rad: sigma_D in Hz, whatever T. sigma_D is the design channel's: ITU-R F.1487 Poor, spread
// 2 sigma_D = 1 Hz (kDesignDopplerSpreadHz; the channel the 2 ms CP is built for). A true phantom
// at the bound reads beyond it half the time either way: a test on |r| alone (the hard |r| < 5 Hz
// before 2026-12-05) left those frames 4.8 Hz off (an ITU Poor descriptor read r = -6.44 Hz at coh
// 0.85; one read -5.69 Hz at coh 0.97, sigma_r 0.22 Hz: d ~ -0.9 Hz). The test is whether r is
// consistent with SOME residual inside the support, given both errors:
//     consistent = |r| - t sqrt(sigma_r^2 + sigma_D^2) <= B,   t = significanceThreshold(n)
// the same t_(n-1) quantile of the 3-sigma level the significance test uses (one level): a phantom
// exactly at the bound is refused with the one-sided tail probability (0.135 % for Gaussian d; d of
// a Rayleigh fade has heavier tails, at most ~2.3 % at t = 3.17 on a flat channel). A reading beyond
// that is no phantom - a false pair, an acquisition error, a real step of the link's frequency (the
// chirp tracker's business, INV-CFO-007) - and is refused (15 Hz on a flat channel: limit 6.4 Hz).
// (The significance test keeps sigma_r alone: d is real frequency the frame sees, so correcting
// it is not an error.)
// Why B is not taken from the frame's MEASURED delay spread (the LTS coherence bandwidth this
// stage computes below): (1) the phantom was made by the chirp pair, possibly seconds before this
// frame; the path delays persist, which path dominates does not; (2) one snapshot of a two-path
// Rayleigh channel splits its power uniformly between the paths, so in half the frames one path
// holds > 3/4 of it, |rho| never falls to 0.5 and the snapshot reads flat - measured ITU Poor 15 dB
// (measure_ack_fer desc_light, 3 seeds x 40): 59 of 124 snapshots read tau_rms 0.11 ms (the
// coherence-bandwidth ceiling) on a 2 ms channel. A bound from it would refuse the phantom there: a
// channel-flatness gate, which BUG-LTS-CFO-SEED-GATE forbids. (3) tau_rms is not the maximum excess
// delay the phantom scales with; their ratio depends on the unknown power-delay profile. So B is
// the waveform's own decodability bound, tau <= CP: wideband CP 96 (= the ITU Poor design delay)
// -> 4.9 Hz, 500 Hz CP 192 -> 2.3 Hz. (Until 2026-12-12 B was CP / (2 kappa), 4.8 and 2.0 Hz: it
// left out the main lobes' overlap, which at 500 Hz - a 96-sample lobe - is most of a lobe.)
//
// Evidence. On noise the unit-phasor sum is complex Gaussian, so chi = |S|^2 / n ~ Exp(1); a
// correction is only made when chi >= ln(1000) (false-correction probability 1e-3 per frame),
// a probability-derived threshold, not a fixed coherence threshold. It is the
// same frame-evidence threshold the turbo re-anchor exemption uses.

#include <algorithm>
#include <cmath>
#include <limits>

namespace ultra {
namespace lts_cfo {

// chi = |sum of n unit phasors|^2 / n ~ Exp(1) on noise; ln(1000) => P_fa = 1e-3.
constexpr double kEvidenceChi = 6.907755278982137;

// "The prior is wrong" test at a two-sided false-correction probability of 0.27 % per frame
// when the prior is right (the normal 3-sigma level; a probability constant). sigma_r is
// estimated from the SAME n phasors, so r / sigma_r is a t-statistic with n - 1 degrees of
// freedom: the threshold is the matching t quantile (Cornish-Fisher expansion of the normal
// quantile z = 3; at n = 47 it is 3.17). Measured without the t correction: 0.51 % instead of
// 0.27 % (test LtsCfoUpdate §5).
constexpr double kSignificanceSigmas = 3.0;

inline double significanceThreshold(int n) {
    const double z = kSignificanceSigmas;
    if (n <= 2) return std::numeric_limits<double>::infinity();
    const double df = static_cast<double>(n - 1);
    return z + (z * z * z + z) / (4.0 * df) +
           (5.0 * z * z * z * z * z + 16.0 * z * z * z + 3.0 * z) / (96.0 * df * df);
}

// Doppler spread (2 sigma_D, Hz) of the design channel, ITU-R F.1487 Poor: the channel whose 2 ms
// delay the CP covers. Its sigma_D is the scatter of the channel's own frequency in an LTS reading
// (Support, above).
constexpr double kDesignDopplerSpreadHz = 1.0;
constexpr double kDesignDopplerSigmaHz = kDesignDopplerSpreadHz / 2.0;

// Standard error (Hz) of the LTS-pair residual CFO from the across-carrier coherence c of n
// unit phasors, one symbol period `symbol_seconds` apart. +inf when undefined.
inline double residualSigmaHz(double coherence, int n, double symbol_seconds) {
    if (n <= 0 || !(coherence > 0.0) || !(symbol_seconds > 0.0)) {
        return std::numeric_limits<double>::infinity();
    }
    const double c = std::min(coherence, 1.0);
    const double c2 = c * c;
    const double var_rad2 = std::max(0.0, (1.0 - c2 * c2) / (2.0 * n * c2));
    return std::sqrt(var_rad2) / (2.0 * M_PI * symbol_seconds);
}

// Prior sigma (Hz) of an UNCERTIFIED, dual-chirp-derived CFO: uniform over the chirp's multipath
// phantom bound B (sync::chirpPhantomBoundHz over delays <= CP, INV-CFO-PHANTOM-001), B / sqrt 3.
// No bound (a chirp that measures nothing): no information, +inf.
inline double uncertifiedPriorSigmaHz(double phantom_bound_hz) {
    if (!(phantom_bound_hz > 0.0) || !std::isfinite(phantom_bound_hz)) {
        return std::numeric_limits<double>::infinity();
    }
    return phantom_bound_hz / std::sqrt(3.0);
}

// MMSE gain K = P / (P + R). prior 0 (certified) -> 0; prior +inf (no information) -> 1.
inline double gain(double prior_sigma_hz, double residual_sigma_hz) {
    if (!(prior_sigma_hz > 0.0) || !std::isfinite(residual_sigma_hz)) {
        return 0.0;
    }
    if (!std::isfinite(prior_sigma_hz)) {
        return 1.0;
    }
    const double P = prior_sigma_hz * prior_sigma_hz;
    const double R = residual_sigma_hz * residual_sigma_hz;
    return P / (P + R);
}

// Support of the prior (Hz): the phantom bound B = sqrt(3) x prior sigma (= CP / (2 kappa) for the
// uncertified dual-chirp prior). 0 for a certified prior; +inf for a no-information prior.
inline double phantomBoundHz(double prior_sigma_hz) {
    if (!(prior_sigma_hz > 0.0)) {
        return 0.0;
    }
    return std::sqrt(3.0) * prior_sigma_hz;
}

// The frame's decision, in the order the model takes it.
enum class Decision {
    CertifiedPrior,      // prior certified: the frame keeps it
    NotSignificant,      // |r| <= t sigma_r (or sigma_r undefined): the prior is not shown wrong
    BeyondPhantomBound,  // |r| - t sqrt(sigma_r^2 + sigma_D^2) > B: no phantom explains r
    Applied,             // correction K r
};

struct FrameCorrection {
    Decision decision = Decision::CertifiedPrior;
    double correction_hz = 0.0;  // K r when Applied, else 0
    double bound_hz = 0.0;       // the prior's support B
};

// Frame correction for residual r with standard error sigma_r (from n phasors) and prior sigma:
// none unless the prior is uncertified (prior > 0), r is significant and r is consistent with a
// phantom inside the support; then the MMSE K r.
inline FrameCorrection frameCorrection(double residual_hz, double residual_sigma_hz,
                                       double prior_sigma_hz, int n) {
    FrameCorrection out;
    out.bound_hz = phantomBoundHz(prior_sigma_hz);
    if (!(prior_sigma_hz > 0.0)) {
        out.decision = Decision::CertifiedPrior;
        return out;
    }
    const double t = significanceThreshold(n);
    const double magnitude = std::abs(residual_hz);
    if (!(magnitude > t * residual_sigma_hz)) {
        out.decision = Decision::NotSignificant;
        return out;
    }
    // The bound applies to the CFO error; the reading also carries the channel's own frequency.
    const double reading_sigma_hz =
        std::sqrt(residual_sigma_hz * residual_sigma_hz +
                  kDesignDopplerSigmaHz * kDesignDopplerSigmaHz);
    if (magnitude - t * reading_sigma_hz > out.bound_hz) {
        out.decision = Decision::BeyondPhantomBound;
        return out;
    }
    out.decision = Decision::Applied;
    out.correction_hz = gain(prior_sigma_hz, residual_sigma_hz) * residual_hz;
    return out;
}

inline double frameCorrectionHz(double residual_hz, double residual_sigma_hz,
                                double prior_sigma_hz, int n) {
    return frameCorrection(residual_hz, residual_sigma_hz, prior_sigma_hz, n).correction_hz;
}

// Step hypothesis (INV-CFO-007; BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION, 2026-12-05).
// The frame correction leaves the prior alone in two cases where the reading may be the link's
// real frequency: the prior is CERTIFIED (a decoded group proved it), or the reading is beyond an
// uncertified prior's phantom support. A significant reading that the prior cannot explain is then
// either a false pair or the link's frequency MOVED after the prior was measured (rig drift, a
// clarifier touch, a receiver's clock correction). One LTS pair cannot tell those apart; the
// frame's CRC can. So a frame that FAILED its CRC is demodulated once more at prior + r, and a CRC
// pass there proves the step (CFOTracker::adoptDecodedStep). The test is the frame correction's,
// with the prior's support B (phantomBoundHz: 0 for a certified prior, whose own error is < 0.1 Hz):
//     step = chi >= kEvidenceChi && |r| > t sigma_r && |r| - t sqrt(sigma_r^2 + sigma_D^2) > B
// i.e. r is no noise reading, no Doppler excursion of the channel over the pair and no phantom of
// the prior. The hypothesis is r itself (K = 1): if the link moved, the old value says nothing
// about the new one. Returns NaN when there is no hypothesis (including every frame whose
// correction was Applied: the LTS stage already took r).
// Why it is needed: a certified prior is never corrected, the chirp step tracker needs chirps, and a
// warm 500 Hz burst carries none (its groups are found by frame structure, which reports the value
// it searched at). After a 4 Hz step - 17 % of the 23.4 Hz carrier spacing, ICI ~10 dB below the
// signal - no frame decoded, so no CRC was ever asked about the new CFO and the session died while
// every frame's LTS read the step at 25-40 sigma.
// Cost: one extra demodulation and decode of a frame that already failed, at most once per frame;
// a frame that decoded never asks.
inline double stepHypothesisHz(double residual_hz, double residual_sigma_hz,
                               double prior_sigma_hz, int n, double pair_chi) {
    const double none = std::numeric_limits<double>::quiet_NaN();
    if (!std::isfinite(residual_hz) || !(pair_chi >= kEvidenceChi)) return none;
    const FrameCorrection fc =
        frameCorrection(residual_hz, residual_sigma_hz, prior_sigma_hz, n);
    if (fc.decision == Decision::Applied || fc.decision == Decision::NotSignificant) return none;
    const double t = significanceThreshold(n);
    const double magnitude = std::abs(residual_hz);
    if (!(magnitude > t * residual_sigma_hz)) return none;
    const double reading_sigma_hz =
        std::sqrt(residual_sigma_hz * residual_sigma_hz +
                  kDesignDopplerSigmaHz * kDesignDopplerSigmaHz);
    if (!(magnitude - t * reading_sigma_hz > fc.bound_hz)) return none;
    return residual_hz;
}

}  // namespace lts_cfo
}  // namespace ultra
