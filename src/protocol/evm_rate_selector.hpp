#pragma once
// ============================================================================
// EFFECTIVE-SNR RATE SELECTION  (ULTRA_RATE_EVM=climb is the default, =1 FULL is an experiment,
// =0 off)
// ============================================================================
//
// WHAT WAS MEASURED. Every burst data frame carries the demodulator's decision-directed,
// gain-corrected EVM SNR (demodulator_impl.hpp "Radio-agnostic decision-directed EVM SNR"):
// the scatter of the equalized constellation around its own decisions, pooled over the
// frame's data cells. Pairing it with the frame's decode verdict over 7131 GUI-gate frames
// (OTASim, ITU Good / Moderate / AWGN, 7.3 Hz dial offset) shows that a frame decodes iff its
// EVM clears a per-rung threshold, and that the threshold DOES NOT DEPEND ON THE CHANNEL:
//
//     rung        Good     Moderate   (EVM SNR at 50 % frame success; 10-90 % in ~1-1.5 dB)
//     QPSK R2/3   6.5 dB   6.3 dB
//     8PSK R2/3   9.55     9.45
//     QPSK R1/2   5.85     (no failures above 4 dB)
//
// That is the effective-SNR link abstraction: fading, Doppler-induced estimation error and
// implementation loss are all already inside the EVM, so what remains is the code's own
// waterfall: per-frame measured SNR against per-level thresholds plus an outer-loop margin
// (standard outer-loop link adaptation), with no channel classifier.
//
// WHY IT REPLACES THE OUTCOME-ONLY DECISION. The latent controller sees only k-of-M per group
// on the rung in use. A rung that always decodes saturates its likelihood, so the controller
// cannot see how much margin it has (it needed a startup probe to leave QPSK R1/2, never
// climbed to 16QAM R2/3 on AWGN@20 where every frame would decode, and after one fade crater
// on Good@20 it sat on QPSK R2/3 for the rest of the transfer). And a channel-SNR model
// predicts a lower rung far more robust than it is inside a fade, because deep fades kill
// every rung. The EVM sees both: a frame
// in a deep fade has a low EVM and is predicted to fail on every rung.
//
// THE SELECTOR. For every rung, the counterfactual success over the last kWindowFrames frames:
//     P_r = mean_f logistic(s * (e_f,r - eta_r - m))
// e_f,r is frame f as rung r's code would see it: the frame's multi-carrier effective SNR for r's
// constellation (ofdm/effective_snr.hpp, the mean BICM mutual information of its carriers) on the
// frame's reading scale (INV-RATE-EVM-003). On a flat channel it IS the frame's pooled EVM; across
// carriers of different SNR (a frequency-selective fade, an SSB filter's edges, erased deep nulls)
// the pooled EVM is a harmonic-style mean the weak carriers dominate and the erased ones escape.
// Measured on burst-group outcomes (AWGN/Good/Moderate): the effective SNR predicts them better
// (log-loss QPSK R1/2 267 -> 197, 8PSK R2/3 486 -> 471, 16QAM R2/3 299 -> 276) at the same thresholds.
// i.e. the fraction of what was just received that rung r WOULD have decoded. The window
// (~4 groups ~ 35 s) spans several coherence times on Good (Tc 4.2 s) while tracking
// propagation change over half a minute. The value is the same delivered-bytes-per-cycle
// pricing, dead/cap clamps and operator ceiling as the latent controller; only the success
// probability changes.
//
// OUTER LOOP (calibration, not fade tracking). m_r is a margin on rung r's threshold, moved by
// the residual between rung r's delivered frames and the success their own EVMs predicted - only
// by rung r's own groups. ONE common-mode margin cannot hold two rungs whose table errors point
// opposite ways: at AWGN 3 dB (peak-limited TX) QPSK R1/4 and R1/2 frames read the same EVM
// (~4.85 dB), R1/4 decodes every frame and R1/2 none; R1/4's groups drive a shared margin down
// (the climb fires), R1/2's drive it back up (vetoed down), and the link flaps every two groups
// (BUG-LATENT-RATE-CLIMB-NO-BACKOFF). A rung with no groups of its own takes the mean of the
// observed rungs' margins - the common-mode estimate.
// The margin is an EVM-to-decode calibration, not an SNR, so it persists within a
// session: a rung learned to need +1.7 dB is climbed to again as soon as the frames' EVM clears
// its threshold by that much. A fade does not move it — the faded frames' EVMs predicted the losses — only
// a mismatch between this radio's EVM and the measured thresholds does (non-Gaussian
// impairments, an estimator scale shift). On the simulator it stays near zero.
//
// SCOPE. Pure logic, no I/O, no clock, no RNG. Decides only when it holds kMinFrames measured
// frames; otherwise the caller keeps the latent decision.

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "frame_v2.hpp"
#include "ofdm/dd_evm_model.hpp"
#include "ofdm/effective_snr.hpp"
#include "ultra/peak_control.hpp"
#include "latent_rate_controller.hpp"
#include "waveform_selection.hpp"

namespace ultra {
namespace protocol {

inline std::atomic<int>& evmRateSelectionFlag() {
    static std::atomic<int> flag{-1};
    return flag;
}
// ULTRA_RATE_EVM: read once, with a test override. Wire-invisible: it runs on the receiver
// (rate authority) only, but set it on both stations so either can lead.
//   =1      FULL: the effective-SNR selector decides every rung.
//   =climb  CLIMB: the latent controller decides; the selector may only lift its pick to a
//           higher rung whose predicted success is at least LatentRateController::kCapProb
//           (the most the controller ever credits any rung) — an upward move that costs no
//           reliability. Demotions stay with the outcome-fitted posterior, except that a
//           pick its window's frames predict DEAD (p < LatentRateController::kDeadProb) is
//           vetoed down to the best rung they do not rule out (connection.cpp).
enum class EvmRateMode : int { Off = 0, Full = 1, Climb = 2 };
inline EvmRateMode evmRateSelectionMode() {
    int v = evmRateSelectionFlag().load(std::memory_order_relaxed);
    if (v < 0) {
        // Explicit ULTRA_RATE_EVM wins; unset, CLIMB (default since 2026-11-09).
        const char* e = std::getenv("ULTRA_RATE_EVM");
        v = 2;
        if (e != nullptr) {
            v = 0;
            if (std::strcmp(e, "1") == 0) v = 1;
            if (std::strcmp(e, "climb") == 0) v = 2;
        }
        evmRateSelectionFlag().store(v, std::memory_order_relaxed);
    }
    return static_cast<EvmRateMode>(v);
}
inline bool evmRateSelectionEnabled() { return evmRateSelectionMode() != EvmRateMode::Off; }
inline void setEvmRateSelectionModeForTesting(EvmRateMode mode) {
    evmRateSelectionFlag().store(static_cast<int>(mode), std::memory_order_relaxed);
}
inline void setEvmRateSelectionForTesting(bool on) {
    setEvmRateSelectionModeForTesting(on ? EvmRateMode::Full : EvmRateMode::Off);
}

// eta_r: the EVM SNR (dB) at which a frame of rung r decodes with probability 1/2.
//
// Measured first on the LDPC data frame (deleted 2026-12-04), per frame: tools/measure_ack_fer
// --frame-log (production geometry, 7.3 Hz dial offset, ITU Good, 3 SNR points x 3 seeds x 24
// frames around each waterfall) and the GUI gate's own frames for the rungs the controller visits
// (docs/EVM_RATE_SELECTION_2026_11_08.md):
//
//     rung        harness Good   GUI Good / Moderate    (LDPC data frames)
//     QPSK R1/4      4.8            -
//     QPSK R1/2      5.5            5.85 / -
//     QPSK R2/3      6.5            6.5 / 6.3
//     QPSK R3/4      7.1            -
//     8PSK R2/3      9.6            9.55 / 9.45
//     8PSK R3/4     10.5            -
//     16QAM R1/2    11.4            -
//     16QAM R2/3    12.55          12.1 (10-12 dB: 5 %, 12-14 dB: 96 %)
//     16QAM R3/4    13.9            -
//
// The turbo data frame (the only OFDM data-frame code) moves the same waterfalls by the code's
// measured gain. GUI gate frames give 8PSK R2/3 -0.44 dB and 16QAM R2/3 -0.52 dB in the EVM
// domain, matching the measured AWGN FER-10 % gains (8PSK R2/3 0.69, 16QAM R2/3 0.55, QPSK R1/2
// 0.88, R2/3 0.45, R1/4 > 1 dB); the unmeasured R3/4 rungs take their modulation's R2/3 shift.
// (The classic-path harness emits no result for a failed turbo frame, so it cannot fit these.)
//
// 16QAM R3/4 and 32QAM R2/3: measure_ack_fer AWGN, production geometry (both cw16), 3 seeds x 40
// frames per dB; a failed turbo frame reports no EVM, so eta is the decoded frames' EVM
// interpolated at the 50 %-FER SNR, taken RELATIVE to 16QAM R2/3 measured the same way (11.38
// there): 16QAM R3/4 +0.55 dB, 32QAM R2/3 +3.76 dB.
//
// CROSS-RUNG USE. The EVM a frame reads also depends on the rung it was sent on: each rung's
// pilot/codeword geometry sets its own channel-estimation ceiling (AWGN fits: QPSK ~21.7 dB,
// 16QAM ~24.7 dB, QPSK R1/4 ~17.7 dB), so on a strong channel 16QAM frames read up to ~1.3 dB
// higher than QPSK frames. Below ~15 dB thermal noise dominates and the rungs agree to within
// 0.1-0.3 dB — and every threshold above sits there — so a frame measured on one rung predicts
// another's waterfall without a per-rung correction where the decision is made.
inline float evmDecodeThresholdDb(uint8_t rung) {
    switch (rung) {
        case kRungIdxQpskR14: return 3.8f;
        case kRungIdxQpskR12: return 4.7f;
        case kRungIdxQpskR23: return 6.05f;
        case kRungIdxQpskR34: return 6.65f;
        case kRungIdxQam8R23: return 9.1f;
        case kRungIdxQam8R34: return 10.0f;
        case kRungIdxQam16R12: return 10.85f;
        case kRungIdxQam16R23: return 11.75f;
        case kRungIdxQam16R34: return 12.3f;   // 16QAM R2/3 + 0.55, measured
        case kRungIdxQam32R23: return 15.5f;   // 16QAM R2/3 + 3.76, measured
        // 64QAM, measured the same way (decoded frames' EVM at the 50 %-FER SNR,
        // relative to 16QAM R2/3; that sweep reproduces 32QAM's +3.76 exactly): +5.65 / +6.20.
        case kRungIdxQam64R23: return 17.4f;
        case kRungIdxQam64R34: return 17.95f;
        default: return 99.0f;
    }
}

// CROSS-CONSTELLATION THRESHOLDS. Each eta_r above is measured on rung r's OWN frames,
// but the selector reads the window's frames, sent on whatever rung the link was on. The
// decision-directed EVM reads high by an amount that depends on the constellation
// (ofdm/dd_evm_model.hpp): on one channel at a true 12 dB, QPSK frames read 12.3 dB, 16QAM 13.0 and
// 32QAM 15.2. So eta is carried to the frames' constellation at the same true SNR:
//     eta_r(on frames of m) = reading_m(true SNR at which rung r's own frames read eta_r).
// Identity for frames of the rung's own constellation, i.e. every same-modulation decision is
// unchanged. Without it, 16QAM frames on a channel where 32QAM R2/3 loses no frame (AWGN 18 dB:
// 16QAM frames read ~15.2, 32QAM frames ~16.3) never clear 32QAM's own 15.5 by the climb margin.
// Measured check: on AWGN the model predicts 8PSK and 32QAM frames' EVM from 16QAM frames' within
// 0.3 dB wherever a threshold can sit (EVM <= 16 dB).
inline float evmThresholdOnFramesDb(uint8_t rung, Modulation frame_mod) {
    const float own = evmDecodeThresholdDb(rung);
    if (rung < kRungIdxQpskR14 || rung >= kRungIdxCount) return own;
    const Modulation rung_mod = coherentRungFromIndex(rung).mod;
    if (frame_mod == rung_mod) return own;
    const double carried = dd_evm::translateReadingDb(rung_mod, own, frame_mod);
    return std::isfinite(carried) ? static_cast<float>(carried) : own;
}
// Logistic slope around eta: the measured 10-90 % widths are 1-1.5 dB (fits 3-4 /dB); 3 /dB
// keeps a little width for the estimator's own per-frame noise.
inline constexpr float kEvmDecodeSlopePerDb = 3.0f;

// THE DECODE MODEL ON A FRAME'S MUTUAL INFORMATION (INV-RATE-EVM-003). Rung r = (constellation m,
// code rate R) decodes a frame whose carriers carry a mean I_m per coded bit (its multi-carrier
// effective SNR, ofdm/effective_snr.hpp) with probability
//     P = logistic((I_m - R - gap_r) / kMiWaterfallBits)
// gap_r is the turbo data frame's distance from the constellation's capacity at that rate, measured
// over every condition at once (measure_ack_fer burst groups, 3 seeds, 3861 groups, 2026-12-04: AWGN,
// ITU Good, ITU Moderate on the rungs marked M, and a 300-2700 Hz IF filter on those marked F):
//     QPSK R1/4 0.090 (1.7 dB above capacity: the low-SNR end), QPSK R1/2 0.050 F, R2/3 0.040 F,
//     R3/4 0.035 F, 8PSK R2/3 0.055 F M, 16QAM R2/3 0.040 F M, R3/4 0.035, 32QAM R2/3 0.050 F,
//     64QAM R2/3 0.030, 64QAM R3/4 0.030 (R2/3's value: its AWGN-only fit, -0.005, sits below
//     capacity - an estimation bias at the top end - and fading adds gap on every other rung).
// Per condition, fading needs 0.02-0.05 bit more than AWGN (Good and Moderate alike) and the filter
// moves no rung's gap by more than 0.02; the session's outer-loop margin absorbs the rest. A rung not
// measured takes the joint fit, 0.045.
// In this domain the IF filter moves no rung's threshold by more than 0.2 dB (the pooled EVM's moved up
// to 1.2), and the group outcomes' log-loss over the five F rungs is 2252 with per-rung pooled-EVM
// thresholds, 1550 with one joint gap and 1504 per rung.
inline constexpr double kMiCodeGapJointBits = 0.045;
inline constexpr double kMiWaterfallBits = 0.012;
inline double miCodeGapBits(uint8_t rung) {
    switch (rung) {
        case kRungIdxQpskR14: return 0.090;
        case kRungIdxQpskR12: return 0.050;
        case kRungIdxQpskR23: return 0.040;
        case kRungIdxQpskR34: return 0.035;
        case kRungIdxQam8R23: return 0.055;
        case kRungIdxQam16R23: return 0.040;
        case kRungIdxQam16R34: return 0.035;
        case kRungIdxQam32R23: return 0.050;
        case kRungIdxQam64R23: return 0.030;
        case kRungIdxQam64R34: return 0.030;
        default: return kMiCodeGapJointBits;
    }
}
inline double exactCodeRate(CodeRate rate) {
    switch (rate) {
        case CodeRate::R1_4: return 0.25;
        case CodeRate::R1_2: return 0.5;
        case CodeRate::R2_3: return 2.0 / 3.0;
        case CodeRate::R3_4: return 0.75;
        case CodeRate::R5_6: return 5.0 / 6.0;
        default: return static_cast<double>(getCodeRateValue(rate));
    }
}
inline float miDecodeProbability(uint8_t rung, double effective_snr_db) {
    if (rung < kRungIdxQpskR14 || rung >= kRungIdxCount) return 0.0f;
    const CoherentPick cp = coherentRungFromIndex(rung);
    const double mi = effective_snr::miPerBit(cp.mod, effective_snr_db);
    if (!std::isfinite(mi)) return 0.0f;
    const double z = (mi - exactCodeRate(cp.rate) - miCodeGapBits(rung)) / kMiWaterfallBits;
    return static_cast<float>(1.0 / (1.0 + std::exp(-std::clamp(z, -40.0, 40.0))));
}

class EvmRateSelector {
public:
    static constexpr size_t kWindowFrames = 20;
    static constexpr size_t kMinFrames = 4;
    // A group's frames are adjacent in time - one fade realization on Good (Tc ~4 s against a
    // 5-8 s group) - so a window holding one group cannot tell a fade crest from the channel's
    // level. A climb of more than one rung needs frames from this many groups; with fewer, the
    // caller climbs at most to the next enabled rung (multiRungClimbReady). One group certified
    // 8PSK R2/3 -> 32QAM R2/3 after a waveform crossing reset the window, and the next 32QAM
    // group failed whole (GUI, ITU Good 20 dB, two seeds: ~13 s each).
    static constexpr size_t kMinGroupsForMultiRungClimb = 2;
    // The same bar for a DEMOTION against the latent posterior (dead-rung veto, hold-must-pay)
    // on a FLAT-FADING link. A wideband group spans 59 carriers over 2.8 kHz - several coherence
    // bandwidths - so even one group averages over many fades. A 500 Hz group does not: the whole
    // band fades together, and a group's four frames are one or two fade realizations. One lossy
    // 500 Hz group then priced 8PSK R2/3 at its own 3/4 (P 0.71) against QPSK R3/4 at 0.90 and
    // demoted - on a channel where 8PSK R2/3 loses 9-12 % of frames and carries 1.5x the bits per
    // second (GUI, Good 15 dB, 500 Hz IF filter). The posterior, fitted on the 500 Hz link model,
    // already weighs one group; the window overrides it only once it holds two.
    void setFlatFadingLink(bool flat) { flat_fading_link_ = flat; }
    bool flatFadingLink() const { return flat_fading_link_; }
    bool demotionReady() const {
        return !flat_fading_link_ || groupsInWindow() >= kMinGroupsForMultiRungClimb;
    }
    // Outer-loop step: dB of margin per unit of per-frame residual (predicted - delivered)/M.
    // A group whose EVMs predicted 5/5 that delivers 0/5 moves the margin by this much; a
    // perfectly calibrated link moves it by zero on average.
    static constexpr float kMarginStepDb = 2.0f;
    static constexpr float kMarginMinDb = -3.0f;
    static constexpr float kMarginMaxDb = 6.0f;

    EvmRateSelector() { reset(); }

    void reset() {
        ring_.fill(0.0f);
        ring_eff_.fill(effective_snr::unmeasured());
        ring_mod_.fill(Modulation::AUTO);
        ring_rung_.fill(kRungIdxNone);
        ring_group_.fill(0);
        next_ = 0;
        count_ = 0;
        margin_db_ = 0.0f;
        rung_margin_db_.fill(0.0f);
        rung_margin_seen_.fill(false);
        groups_ = 0;
        flat_fading_link_ = false;
    }

    // Rung r's success on one received frame. With the frame's multi-carrier effective SNR for r's
    // constellation: the code family's mutual-information model (miDecodeProbability), the SNR shifted
    // by r's calibration margin and by the peak-control carry between the frame's rung and r (both dB).
    // Without it: the pooled reading against r's threshold on the frame's reading scale.
    float frameSuccessOn(float pooled_db, Modulation frame_mod, const effective_snr::Readings& eff,
                         uint8_t rung, uint8_t frame_rung, float margin_db) const {
        const float eta_on_frames = thresholdOnFrames(rung, frame_mod);
        const float eta_peak = peakAdjusted(eta_on_frames, rung, frame_rung);
        if (rung >= kRungIdxQpskR14 && rung < kRungIdxCount) {
            const CoherentPick cp = coherentRungFromIndex(rung);
            const int m = effective_snr::indexOf(cp.mod);
            if (m >= 0 && std::isfinite(eff[static_cast<size_t>(m)])) {
                const double snr = static_cast<double>(eff[static_cast<size_t>(m)]) - margin_db -
                                   (eta_peak - eta_on_frames);
                return miDecodeProbability(rung, snr);
            }
        }
        return successAt(pooled_db, eta_peak, margin_db);
    }
    static float successAt(float evm_db, float eta_db, float margin_db) {
        const float z = kEvmDecodeSlopePerDb * (evm_db - eta_db - margin_db);
        return 1.0f / (1.0f + std::exp(-std::clamp(z, -40.0f, 40.0f)));
    }

    // One received group: its rung, each data frame's EVM (non-finite = not measured), and how
    // many of its `frames` decoded. Unmeasured frames are skipped, not counted as fades.
    // eff_db: the same frames' multi-carrier effective readings (empty or NaN where unmeasured).
    void observeGroup(uint8_t rung, const std::vector<float>& evm_db, int delivered, int frames,
                      const std::vector<effective_snr::Readings>& eff_db = {}) {
        int measured = 0;
        float predicted = 0.0f;
        const bool coherent_rung = rung >= kRungIdxQpskR14 && rung < kRungIdxCount;
        const Modulation frame_mod =
            coherent_rung ? coherentRungFromIndex(rung).mod : Modulation::AUTO;
        for (size_t f = 0; f < evm_db.size(); ++f) {
            const float e = evm_db[f];
            if (!std::isfinite(e)) continue;
            ++measured;
            const effective_snr::Readings eff =
                f < eff_db.size() ? eff_db[f] : effective_snr::unmeasured();
            if (rung < kRungIdxCount) {
                predicted += frameSuccessOn(e, frame_mod, eff, rung, coherent_rung ? rung : kRungIdxNone,
                                            marginFor(rung));
            }
            ring_eff_[next_] = eff;
            ring_[next_] = e;
            ring_mod_[next_] = frame_mod;
            ring_rung_[next_] = coherent_rung ? rung : kRungIdxNone;
            ring_group_[next_] = groups_;
            next_ = (next_ + 1) % kWindowFrames;
            if (count_ < kWindowFrames) ++count_;
        }
        // Calibrate only on groups whose every frame was measured, so delivered and predicted
        // count the same frames.
        if (rung < kRungIdxCount && frames > 0 && measured == frames) {
            const float residual =
                (predicted - static_cast<float>(std::clamp(delivered, 0, frames))) /
                static_cast<float>(frames);
            rung_margin_db_[rung] = std::clamp(marginFor(rung) + kMarginStepDb * residual,
                                               kMarginMinDb, kMarginMaxDb);
            rung_margin_seen_[rung] = true;
            margin_db_ = rung_margin_db_[rung];  // the incumbent's, for the log
        }
        ++groups_;
    }

    bool ready() const { return count_ >= kMinFrames; }
    size_t frames() const { return count_; }
    // STEADY CHANNEL (500 Hz dense-rung gate, 2026-12-03): the window's frames of one constellation
    // spread no more than max_spread_db over at least min_groups groups. A frame's EVM SNR is an
    // estimate from its N data cells with a relative power error ~1/sqrt(N) (4.34/sqrt(N) dB: 0.10 dB at
    // the 1728 cells of a 500 Hz 8-codeword 8PSK frame); a channel that holds still spreads its frames
    // by that alone - measured 0.09-0.17 dB on AWGN at 10 and 20 dB - while a fading 500 Hz channel moves
    // them 1.0-2.8 dB group to group (GUI, Good 10-20 and Moderate 20). Each constellation is judged
    // about its own mean (each reads its own DD-EVM bias); requiring the INCUMBENT's frames alone
    // closed the ceiling one group after every climb (GUI AWGN 20: 16QAM R3/4 adopted at 71.8 s, the
    // ceiling "fading" at 81.2 s on its first, clean group, back to 8PSK).
    bool steadyChannel(float max_spread_db, size_t min_groups) const {
        // Each constellation's frames about their OWN mean (a climb shifts the EVM by the rungs'
        // clipping/geometry difference, not by the channel), pooled: the deviations of every
        // constellation with >= 2 frames, over (n - constellations) degrees of freedom. A climb keeps
        // the window's earlier groups as evidence; a fade spreads the frames of whatever constellation
        // it hits.
        std::array<Modulation, kWindowFrames> mods{};
        std::array<double, kWindowFrames> sum{}, sumsq{};
        std::array<size_t, kWindowFrames> cnt{};
        size_t n_mods = 0;
        for (size_t i = 0; i < count_; ++i) {
            size_t m = 0;
            while (m < n_mods && mods[m] != ring_mod_[i]) ++m;
            if (m == n_mods) mods[n_mods++] = ring_mod_[i];
            sum[m] += ring_[i];
            sumsq[m] += static_cast<double>(ring_[i]) * ring_[i];
            ++cnt[m];
        }
        double ss = 0.0;
        size_t dof = 0;
        std::array<int, kWindowFrames> seen_groups{};
        size_t distinct = 0;
        for (size_t m = 0; m < n_mods; ++m) {
            if (cnt[m] < 2) continue;
            ss += std::max(0.0, sumsq[m] - sum[m] * sum[m] / static_cast<double>(cnt[m]));
            dof += cnt[m] - 1;
            for (size_t i = 0; i < count_; ++i) {
                if (ring_mod_[i] != mods[m]) continue;
                bool seen = false;
                for (size_t g = 0; g < distinct && !seen; ++g) seen = seen_groups[g] == ring_group_[i];
                if (!seen && distinct < seen_groups.size()) seen_groups[distinct++] = ring_group_[i];
            }
        }
        if (distinct < min_groups || dof == 0) return false;
        return std::sqrt(ss / static_cast<double>(dof)) <= static_cast<double>(max_spread_db);
    }
    // Distinct groups among the window's frames (independent fade realizations, at most).
    size_t groupsInWindow() const {
        size_t distinct = 0;
        for (size_t i = 0; i < count_; ++i) {
            bool seen = false;
            for (size_t j = 0; j < i && !seen; ++j) seen = ring_group_[j] == ring_group_[i];
            if (!seen) ++distinct;
        }
        return distinct;
    }
    bool multiRungClimbReady() const { return groupsInWindow() >= kMinGroupsForMultiRungClimb; }
    float marginDb() const { return margin_db_; }
    // Rung r's own margin, or the common-mode estimate (mean of the observed rungs') without one.
    float marginFor(uint8_t rung) const {
        if (rung < kRungIdxCount && rung_margin_seen_[rung]) return rung_margin_db_[rung];
        float sum = 0.0f;
        int n = 0;
        for (size_t r = 0; r < kRungIdxCount; ++r) {
            if (rung_margin_seen_[r]) {
                sum += rung_margin_db_[r];
                ++n;
            }
        }
        return n > 0 ? sum / static_cast<float>(n) : 0.0f;
    }

    // Counterfactual success of rung r over the window.
    float successProb(uint8_t rung) const {
        if (count_ == 0) return 0.0f;
        float s = 0.0f;
        for (size_t i = 0; i < count_; ++i) {
            s += frameSuccessOn(ring_[i], ring_mod_[i], ring_eff_[i], rung, ring_rung_[i],
                                marginFor(rung));
        }
        return s / static_cast<float>(count_);
    }

    // CLIMB mode: the best-value rung among those predicted to decode at least `min_success`
    // of the recent frames (none if no rung qualifies).
    uint8_t bestReliable(const LatentRateController::RungGeometryTable& geometry,
                         uint8_t ceiling, float min_success) const {
        uint8_t pick = kRungIdxNone;
        float best_g = 0.0f;
        for (uint8_t r = kRungIdxQpskR14; r < kRungIdxCount; ++r) {
            const CoherentPick cp = coherentRungFromIndex(r);
            if (!coherentRungLocallyEnabled(cp.mod, cp.rate)) continue;
            if (ceiling != kRungIdxNone && r > ceiling) continue;
            const auto& physical = geometry[r];
            if (!physical.valid()) continue;
            const float p = successProb(r);
            if (p < min_success) continue;
            const float g = physical.useful_bytes_per_frame *
                            static_cast<float>(physical.frames_per_cycle) *
                            std::min(p, LatentRateController::kCapProb) / physical.cycle_s;
            if (g > best_g) {
                best_g = g;
                pick = r;
            }
        }
        return pick;
    }

    // HOLD MUST PAY: the rung below `incumbent` that the window predicts to deliver MORE than
    // the incumbent (long-run rate, success capped at kCapProb, dead rungs excluded), or
    // kRungIdxNone. The mirror of the climb rule, on the same metric, so the two cannot flap.
    uint8_t demoteIfLowerPays(const LatentRateController::RungGeometryTable& geometry,
                              uint8_t incumbent) const {
        if (incumbent <= kRungIdxQpskR14 || incumbent >= kRungIdxCount ||
            !geometry[incumbent].valid()) {
            return kRungIdxNone;
        }
        const auto goodput = [&](uint8_t r) {
            return geometry[r].useful_bytes_per_frame *
                   static_cast<float>(geometry[r].frames_per_cycle) *
                   std::min(successProb(r), LatentRateController::kCapProb) / geometry[r].cycle_s;
        };
        const auto lower = best(geometry, static_cast<uint8_t>(incumbent - 1), 0.0f);
        if (lower.rung == kRungIdxNone || lower.rung >= incumbent) return kRungIdxNone;
        return goodput(lower.rung) > goodput(incumbent) ? lower.rung : kRungIdxNone;
    }

    // EXPECTED TIME TO DELIVER n FRAMES at success p, `per_round` frames per round, each round
    // lasting round_s(m) for its m frames. Exact for independent frame outcomes:
    //     T(n) = [ round_s(m) + sum_{k=1..m} Binom(k; m, p) T(n-k) ] / (1 - (1-p)^m),
    //     m = min(n, per_round).
    // The tail is in it: the last frames of a transfer go in short rounds that still pay the
    // round's fixed overhead, and every frame lost near the end costs another round.
    static float expectedTimeToDeliver(int n_frames, int per_round, float p, float full_round_s,
                                       float frame_airtime_s) {
        if (n_frames <= 0 || per_round <= 0 || !(full_round_s > 0.0f)) return 0.0f;
        const float fixed_s =
            std::max(0.0f, full_round_s - static_cast<float>(per_round) * frame_airtime_s);
        auto round_s = [&](int m) {
            return frame_airtime_s > 0.0f ? fixed_s + static_cast<float>(m) * frame_airtime_s
                                          : full_round_s;
        };
        const double q = 1.0 - static_cast<double>(std::clamp(p, 1.0e-3f, 1.0f));
        std::vector<double> t(static_cast<size_t>(n_frames) + 1, 0.0);
        for (int n = 1; n <= n_frames; ++n) {
            const int m = std::min(n, per_round);
            double acc = round_s(m);
            double b = std::pow(q, m);          // Binom(0; m, p)
            const double b0 = b;
            for (int k = 1; k <= m; ++k) {
                // Binom(k) = Binom(k-1) * (m-k+1)/k * p/q, written to stay finite as q -> 0.
                b = std::exp(std::lgamma(m + 1.0) - std::lgamma(k + 1.0) -
                             std::lgamma(m - k + 1.0) + k * std::log(1.0 - q) +
                             (m - k) * std::log(std::max(q, 1e-300)));
                acc += b * t[static_cast<size_t>(n - k)];
            }
            t[static_cast<size_t>(n)] = acc / std::max(1.0 - b0, 1e-12);
        }
        return static_cast<float>(t[static_cast<size_t>(n_frames)]);
    }

    // remaining_bytes > 0 (the receiver knows what is left of the transfer): choose the rung
    // that delivers it soonest. Otherwise the long-run delivered rate, with Minstrel's cap.
    LatentRateController::Pick best(const LatentRateController::RungGeometryTable& geometry,
                                    uint8_t ceiling = kRungIdxNone,
                                    float remaining_bytes = 0.0f) const {
        LatentRateController::Pick out;
        uint8_t robust = kRungIdxNone;
        float robust_p = -1.0f, robust_g = 0.0f;
        float best_time = 0.0f;
        for (uint8_t r = kRungIdxQpskR14; r < kRungIdxCount; ++r) {
            const CoherentPick cp = coherentRungFromIndex(r);
            if (!coherentRungLocallyEnabled(cp.mod, cp.rate)) continue;
            if (ceiling != kRungIdxNone && r > ceiling) continue;
            const auto& physical = geometry[r];
            if (!physical.valid()) continue;
            float p = successProb(r);
            const float bytes = physical.useful_bytes_per_frame *
                                static_cast<float>(physical.frames_per_cycle);
            if (p > robust_p) {
                robust_p = p;
                robust = r;
                robust_g = bytes * p / physical.cycle_s;
            }
            if (p < LatentRateController::kDeadProb) continue;
            if (remaining_bytes > 0.0f) {
                const int frames_needed = static_cast<int>(
                    std::ceil(remaining_bytes / physical.useful_bytes_per_frame));
                const float t = expectedTimeToDeliver(
                    std::min(frames_needed, 4096), physical.frames_per_cycle, p,
                    physical.cycle_s, physical.frame_airtime_s);
                if (t > 0.0f && (out.rung == kRungIdxNone || t < best_time)) {
                    best_time = t;
                    out.rung = r;
                    out.goodput = remaining_bytes / t;
                }
                continue;
            }
            p = std::min(p, LatentRateController::kCapProb);
            const float g = bytes * p / physical.cycle_s;
            if (g > out.goodput) {
                out.goodput = g;
                out.rung = r;
            }
        }
        if (out.rung == kRungIdxNone && robust != kRungIdxNone) {
            out.rung = robust;
            out.goodput = robust_g;
        }
        out.x_used = margin_db_;
        return out;
    }

private:
    // Peak control (ULTRA_PEAK_CONTROL, lockstep): the sender clips each rung at its own headroom,
    // so a frame of rung a was sent at a different average power (per PEP) and with a different
    // distortion floor than rung r would be. Carry r's threshold onto rung a's frames
    // (peak_control::thresholdOnFramesOfRungDb, design §4.2.3). Off: unchanged.
    static float peakAdjusted(float eta_db, uint8_t target, uint8_t frame_rung) {
        if (!peak_control::enabled() || frame_rung == kRungIdxNone || frame_rung == target ||
            target >= kRungIdxCount || frame_rung >= kRungIdxCount) {
            return eta_db;
        }
        const auto a = peak_control::chooseHeadroom(evmDecodeThresholdDb(frame_rung));
        const auto b = peak_control::chooseHeadroom(evmDecodeThresholdDb(target));
        return peak_control::thresholdOnFramesOfRungDb(eta_db, a, b);
    }
    // evmThresholdOnFramesDb, cached per (rung, frame constellation): the PSK model integrates
    // numerically, and successProb runs for every rung at every decision. Keyed on the own
    // threshold too, so a FEC switch (tests) recomputes.
    float thresholdOnFrames(uint8_t rung, Modulation frame_mod) const {
        const int slot = frameModSlot(frame_mod);
        if (slot < 0 || rung >= kRungIdxCount) return evmDecodeThresholdDb(rung);
        const float own = evmDecodeThresholdDb(rung);
        CrossThreshold& c = cross_[rung][static_cast<size_t>(slot)];
        if (!c.valid || c.own_db != own) {
            c = {true, own, evmThresholdOnFramesDb(rung, frame_mod)};
        }
        return c.eta_db;
    }
    static int frameModSlot(Modulation m) {
        switch (m) {
            case Modulation::QPSK: return 0;
            case Modulation::QAM8: return 1;
            case Modulation::QAM16: return 2;
            case Modulation::QAM32: return 3;
            case Modulation::QAM64: return 4;
            default: return -1;  // not a coherent data rung: its frames keep the own threshold
        }
    }
    struct CrossThreshold {
        bool valid = false;
        float own_db = 0.0f;
        float eta_db = 0.0f;
    };
    mutable std::array<std::array<CrossThreshold, 5>, kRungIdxCount> cross_{};

    std::array<float, kWindowFrames> ring_{};
    // Each frame's multi-carrier effective SNR per constellation (effective_snr.hpp, true dB; NaN
    // where not measured): what rung r's code would see of that frame's carriers.
    std::array<effective_snr::Readings, kWindowFrames> ring_eff_{};
    std::array<Modulation, kWindowFrames> ring_mod_{};
    std::array<uint8_t, kWindowFrames> ring_rung_{};  // coherent rung each frame was sent on
    std::array<int, kWindowFrames> ring_group_{};  // observeGroup ordinal of each frame
    size_t next_ = 0;
    size_t count_ = 0;
    bool flat_fading_link_ = false;
    float margin_db_ = 0.0f;
    std::array<float, kRungIdxCount> rung_margin_db_{};
    std::array<bool, kRungIdxCount> rung_margin_seen_{};
    int groups_ = 0;
};

}  // namespace protocol
}  // namespace ultra
