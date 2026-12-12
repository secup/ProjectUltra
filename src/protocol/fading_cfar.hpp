#pragma once
// The channel class, AWGN or fading, from the frames' own temporal-fading evidence
// (INV-FADING-CFAR-001, docs/INVARIANTS.md).
//
// Each measured frame brings three numbers on ONE scale, whatever its waveform:
//   z         its temporal statistic over the statistic's own standard error under no fading:
//             ~N(0, 1) on a channel that does not fade (any SNR, filter, frame length);
//   z_design  what that z would read on the design fading channel (ITU-R F.1487 Good), from the
//             frame's own geometry, span and noise;
//   z_sd      the spread of that reading over the design channel's realisations (a Rayleigh frame's
//             statistic scatters ~45 % about its mean; the null's unit variance included);
//   z_skew    that spread's skewness: a Rayleigh frame can sit on a near-steady stretch, so the lower
//             tail is heavy (MC-DPSK on Good: -0.8 to -1.35). NaN = treat as 0 (only frames that
//             carry z_design and z_sd count toward AWGN at all);
//   above_knee the frame's SNR clears its rung's decode knee. Evidence rides decoded frames only,
//             and below the knee the frames that decode are the ones that did not fade (survivor
//             bias; the OFDM index's decoded-only pool read ITU Poor 3 dB as AWGN). Such a frame
//             still counts toward FADING, never toward AWGN. Default false: a source must vouch.
//             Removed when the receiver sends evidence from every present frame, CRC or not
//             (receiver slice 5, one event per frame).
// The source computes them (MC-DPSK: the demodulator's lagged power products,
// INV-MCDPSK-TEMPORAL-Z-001; OFDM: the LTS's across-carrier covariance against its static
// profile), so the noise law lives in one place and this function knows no waveform.
//
//   z_floor  the EFFECT-SIZE floor: what z reads on the smallest temporal variation that costs the
//             receiver anything, rho z_design (z is linear in the channel's temporal power variance,
//             so any variation reads z_design times its variance over the design's). The smallest
//             variation that costs is the frame's own EVM noise: the rate selector cannot see a power
//             variation below 4.343 / sqrt(N) dB (N the decision cells behind the frame's EVM; the same
//             yardstick as steadyEvmSpreadBoundDb), CV = (4.343 / sqrt(N)) ln10 / 10 = 1 / sqrt(N),
//             against the design's CV^2 = 1 (Rayleigh): rho = 1 / N. 0 where unknown (no design or no N).
//             Without it, a strong clean link read FADING on any variation at all: the TX's folded
//             sidelobes rotate against the carriers under a dial offset, 0.1-0.3 dB on the lowest
//             carriers at 35 dB (BUG-OFDM-Z-HIGH-SNR-FLOOR); an ALC that pumps 0.5-1 dB still reads
//             FADING, rightly: that costs margin. Under H0 at a variation of the floor's size var(z)
//             exceeds 1 by a variation x noise term, negligible at rho ~ 1e-3.
// Three verdicts, pooled over the frames given (Stouffer: evidence grows with their number):
//   FADING   sum (z - z_floor) / sqrt(N) > 3: a channel whose variation is no larger than the floor
//            reads this at most 0.13 % of the time;
//   AWGN     sum z < the pooled design reading's 0.13 % point: mean sum z_design, variance
//            V = sum z_sd^2, skewness g = sum z_skew z_sd^3 / V^1.5, point mean + sqrt(V) (-3 + 4 g / 3)
//            (Cornish-Fisher, first order: z_q + (z_q^2 - 1) g / 6; g clamped to [-1, 1], where the
//            first-order term holds). Fading is ruled out, not merely
//            undetected. Without the skew term 2 % of Good frames fell below "3 sd" (lowsnr_floor
//            --connect, seed base 21); with it none of 677.
//   UNKNOWN  neither. Consumers treat it as fading (the unmeasured rule): at low SNR one frame
//            cannot rule fading out, and reading a fading channel as AWGN is the costly error.
// The frequency term is never read here: a static response (an IF filter, a still multipath)
// cannot be told from frequency-selective fading in one frame, and real fading moves in time.

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ultra::protocol::fading_cfar {

constexpr double kSigmas = 3.0;  // one-sided 0.13 %, the CFAR rule of the LTS significance tests

struct Evidence {
    float z = NAN;
    float z_design = NAN;
    float z_sd = NAN;
    float z_skew = NAN;
    bool above_knee = false;
    float z_floor = 0.0f;  // NaN or <= 0: none (after above_knee: aggregate initializers keep their order)
};

enum class Verdict { Unknown, Awgn, Fading };

struct Result {
    Verdict verdict = Verdict::Unknown;
    int frames = 0;              // measured frames pooled (finite z)
    double z_pooled = NAN;       // sum (z - z_floor) / sqrt(frames)
    double awgn_margin = NAN;    // the pooled design reading's 0.13 % point minus sum z, over the frames
                                 // with a design; > 0: AWGN
};

inline Result classify(const Evidence* ev, std::size_t n) {
    Result r;
    double z_sum = 0.0, zd_z_sum = 0.0, zd_sum = 0.0, sd_sq = 0.0, k3 = 0.0;
    int design_frames = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const Evidence& e = ev[i];
        if (!std::isfinite(e.z)) continue;  // unmeasured: no evidence either way
        z_sum += e.z - (std::isfinite(e.z_floor) && e.z_floor > 0.0f ? e.z_floor : 0.0f);
        ++r.frames;
        if (e.above_knee && std::isfinite(e.z_design) && std::isfinite(e.z_sd) && e.z_sd > 0.0f) {
            zd_z_sum += e.z;
            zd_sum += e.z_design;
            const double sd = e.z_sd;
            sd_sq += sd * sd;
            if (std::isfinite(e.z_skew)) k3 += static_cast<double>(e.z_skew) * sd * sd * sd;
            ++design_frames;
        }
    }
    if (r.frames == 0) return r;
    r.z_pooled = z_sum / std::sqrt(static_cast<double>(r.frames));
    if (design_frames > 0) {
        // First-order Cornish-Fisher holds to |g| ~ 1; beyond it the term overshoots (clean DBPSK
        // frames bootstrap g -1.7..-2.1 at 15-20 dB and lost half their AWGN verdicts), so g is
        // clamped to [-1, 1].
        const double skew = std::clamp(k3 / std::pow(sd_sq, 1.5), -1.0, 1.0);
        const double q = -kSigmas + (kSigmas * kSigmas - 1.0) / 6.0 * skew;  // Cornish-Fisher
        r.awgn_margin = (zd_sum + std::sqrt(sd_sq) * q) - zd_z_sum;
    }
    if (r.z_pooled > kSigmas) {
        r.verdict = Verdict::Fading;
    } else if (std::isfinite(r.awgn_margin) && r.awgn_margin > 0.0) {
        r.verdict = Verdict::Awgn;
    }
    return r;
}

// Every consumer's reading of a verdict: only a proven AWGN channel takes the AWGN branch.
inline bool treatAsFading(Verdict v) { return v != Verdict::Awgn; }

}  // namespace ultra::protocol::fading_cfar
