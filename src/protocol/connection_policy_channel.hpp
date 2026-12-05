#pragma once

// connection_policy_channel.hpp - channel class, design Doppler, coherence time.

#include "waveform_selection.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ultra {
namespace protocol {
namespace connection_policy {

// ITU-R F.1487 design Doppler spreads, keyed to the channel class the link is
// actually operating on (itu_r_f1487::good 0.1 Hz, ::moderate 0.5 Hz, ::poor 1.0 Hz;
// models.cpp). The CW cap derives its Doppler from the measured fading_index
// (designDopplerForFadingIndex): a cw=8 frame (1392 ms) fits the Good coherence time
// (Tc≈4230 ms), while Moderate (Tc≈846 ms) keeps its protective cw=4 cap.
inline constexpr float kGoodHFDesignDopplerHz = 0.1f;
inline constexpr float kModerateHFDesignDopplerHz = 0.5f;
inline constexpr float kPoorHFDesignDopplerHz = 1.0f;

// Map the measured combined fading_index (same scale/boundaries as
// waveform_selection.hpp: kFadingAwgnMax / kFadingGoodMax / kFadingModerateMax:
// AWGN and Good, Moderate, Poor) to the channel class's design Doppler, so the coherence-time CW cap
// reflects the channel actually in use rather than a fixed worst-case constant.
inline float designDopplerForFadingIndex(float fading_index) {
    if (fading_index < kFadingGoodMax) return kGoodHFDesignDopplerHz;
    if (fading_index < kFadingModerateMax) return kModerateHFDesignDopplerHz;
    return kPoorHFDesignDopplerHz;
}
inline constexpr float kClarkeCoherenceNumerator = 0.423f;

inline const char* fadingLabel(float fading) {
    if (fading < kFadingAwgnMax) return "AWGN";
    if (fading < kFadingGoodMax) return "Good";
    if (fading < kFadingModerateMax) return "Moderate";
    return "Poor";
}

enum class ChannelClassification {
    AWGN,
    GOOD,
    MODERATE,
    POOR,
};

inline ChannelClassification classifyChannel(float fading) {
    if (fading < kFadingAwgnMax) return ChannelClassification::AWGN;
    if (fading < kFadingGoodMax) return ChannelClassification::GOOD;
    if (fading < kFadingModerateMax) return ChannelClassification::MODERATE;
    return ChannelClassification::POOR;
}

// Good/Moderate discriminator constants (docs/CHANNEL_DISCRIMINATOR_DESIGN_2026_06_15.md).
// fading_index (fade DEPTH) cannot tell Good from Moderate; the Doppler coherence score
// (per-frame pilot |H|^2 autocorrelation @~1.5 s inter-frame cadence) can. It refines ONLY
// the Good<->Moderate boundary when valid; AWGN and Poor stay driven by fade depth.
//
// TWO-THRESHOLD DEAD ZONE. coherenceScore is the CUMULATIVE MEAN of the per-frame lag-1
// autocorrelation (a single 40-snapshot read has ~0.16 SE — Moderate single-reads scatter to
// ~0.45 — too noisy; the transfer mean separates cleanly). On a 12-seed x 2-channel GUI sweep,
// Good read >= 0.50 and Moderate <= 0.30 in 11/12 seeds each; the marginal seeds (Good 0.421,
// Moderate 0.359) fall in the dead zone, which DEFERS to the raw fading_index. No Moderate
// reached the Good threshold (margin 0.09), so a Moderate channel is not read as Good.
inline constexpr float kCoherenceGoodThreshold = 0.45f;      // confident Good (lag-1 score; SIM-scale)
inline constexpr float kCoherenceModerateThreshold = 0.30f;  // confident Moderate (lag-1 score; SIM-scale)
inline constexpr float kRepresentativeGoodFadingIndex = 0.40f;      // mid-Good (< kFadingGoodMax)
inline constexpr float kRepresentativeModerateFadingIndex = 0.85f;  // mid-Moderate (kFadingGoodMax..kFadingModerateMax)

// RADIO-AGNOSTIC coherence-AREA thresholds (docs/SCALE_INVARIANT_COHERENCE_DISC_2026_06_20.md).
// The lag-1 score above is SIM-calibrated and platform-dependent (needs ~0.045 on the rig,
// ~0.30 on sim — a flat re-base would break sim). The coherence-AREA (cumulative-mean of the sliding-
// window Sum_{lag=1..5} normalized |H|^2 autocov, DopplerCoherenceEstimator::coherenceArea) separates
// Good from Moderate on a SINGLE dimensionless threshold across BOTH audio paths. Cross-platform
// validation (sim + rig, 7 transfers): Good {rig +0.09,
// +0.11; sim +0.66} vs Moderate {rig −0.10, −0.10, −0.18; sim −0.12} -> worst-Good +0.091 vs best-Mod
// −0.100, gap 0.19, midpoint ~0. (The sliding-window LOCAL demean compresses Good toward 0 but rejects
// a Moderate transfer's transient Good-like patch — "Mod-b" reads −0.10 here vs +0.08 single-window.)
// Hysteresis (enter > exit): enter is above max-Mod by 0.15 (a Moderate misread needs a +0.15 jump =
// safe), and Good clearing enter by only ~0.04 fails SAFE (a benign Good->uncertain just keeps the
// conservative no-skip). The consumer ALSO has a REACTIVE override (escalations/resends/backlog/cold-
// start) so a momentarily-wrong label cannot strand a frame.
inline constexpr float kCoherenceAreaEnterGood = 0.05f;  // climb into confident-Good (clear of max Mod −0.10 by 0.15)
inline constexpr float kCoherenceAreaExitGood  = 0.00f;  // drop out of confident-Good (hysteresis floor; Mod sits <0)

// What the fading index alone can say about the class: AWGN or fading - not Good, Moderate or Poor.
// Measured 2026-12-06 on the current estimators (tools/lowsnr_floor --connect, 40 frames per cell,
// -4..20 dB in-band): the 16-FSK CONNECT reads ITU Good 0.47-0.64 (sd 0.15-0.24), Moderate 0.58-0.68
// (sd 0.10-0.20), Poor 0.60-0.71, AWGN 0.06-0.08; the DBPSK CONNECT Good 0.39-0.53, Moderate
// 0.48-0.57; the OFDM index reads all three fading presets alike (medians 0.27-0.30). The
// Good/Moderate centers the boundary was derived from (0.62 / 0.90, kFadingCenterModerate) belong to
// the July estimator: a reading above kFadingGoodMax is the upper tail of any fading channel (~25 % of
// single 16-FSK readings on Good), not evidence of Moderate. It is read as the representative Good
// channel; Moderate is the Doppler-coherence verdict's alone. (Until then one faded 16-FSK CONNECT
// reading 0.99 held a Good 5 dB session on MC-DPSK for its whole 600 s, BUG-FOLLOW-STAYS-MCDPSK-ON-GOOD-10DB.)
inline float fadingIndexClassInput(float fading_index) {
    return fading_index >= kFadingGoodMax ? kRepresentativeGoodFadingIndex : fading_index;
}

// The fading index the class-keyed decisions use: AWGN by fade depth; on a fading channel the
// Doppler-coherence verdict when it is valid and confident (Good or Moderate), else Good
// (fadingIndexClassInput: the index alone cannot place it further).
inline float coherenceAdjustedFadingIndex(float fading_index, float coherence_score,
                                          bool coherence_valid) {
    if (fading_index < kFadingAwgnMax) return fading_index;
    if (coherence_valid) {
        if (coherence_score >= kCoherenceGoodThreshold) return kRepresentativeGoodFadingIndex;
        if (coherence_score <= kCoherenceModerateThreshold) return kRepresentativeModerateFadingIndex;
    }
    return fadingIndexClassInput(fading_index);  // no confident verdict: the index alone
}

inline bool isNearAwgnOFDM(float fading_index, float snr_db) {
    return fading_index < kFadingAwgnMax && snr_db >= 25.0f;
}

inline uint32_t coherenceTimeMsForDoppler(float doppler_hz) {
    if (!std::isfinite(doppler_hz) || doppler_hz <= 0.0f) {
        return UINT32_MAX;
    }
    // Clarke/Jakes 50%-correlation coherence-time approximation: Tc ~= 0.423/fD.
    const float tc_ms = (kClarkeCoherenceNumerator * 1000.0f) / doppler_hz;
    return static_cast<uint32_t>(std::max(1.0f, tc_ms) + 0.5f);
}

}  // namespace connection_policy
}  // namespace protocol
}  // namespace ultra
