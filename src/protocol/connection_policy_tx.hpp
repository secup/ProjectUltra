#pragma once

// connection_policy_tx.hpp - TX key-down guards (lead-in/tail), T/R release, software ALC.

#include "connection_policy_timing.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdlib>

namespace ultra {
namespace protocol {
namespace connection_policy {

// ModemEngine::postProcessTx() wraps every ordinary DATA waveform in these
// configurable zero-sample guards.  Keep the defaults and the sample rounding in
// this protocol-neutral timing helper so the audio producer and Connection's
// half-duplex play-head cannot acquire two different definitions of key-down.
inline constexpr int kDefaultTxLeadInMs = 150;
inline constexpr int kDefaultTxTailMs = 50;
// Leading part of the lead-in that always stays ZERO, even when the rest carries a settling
// fill (chirp-less burst start): the slowest common transceiver T/R relay (IC-7300 ~15 ms,
// FT-891 ~20 ms; 5-30 ms range) must never switch under RF.
inline constexpr int kTxRelaySilentFloorMs = 30;
// This station's transmit release (INV-TX-RELEASE-001): how long after its audio ends its receiver
// is deaf. A radio keyed by VOX holds TX for its VOX delay, then switches T/R (the same slowest
// common relay as above). PTT keying (vox_delay_ms 0) announces 0: the modem's own tail and the
// peer's lead-in already cover a PTT release.
inline uint32_t ownTxReleaseMs(int vox_delay_ms) {
    return vox_delay_ms > 0 ? static_cast<uint32_t>(vox_delay_ms + kTxRelaySilentFloorMs) : 0u;
}

inline int configuredTxLeadInMs() {
    static const int value = [] {
        const char* e = std::getenv("ULTRA_TX_LEADIN_MS");
        return (e && *e) ? std::max(0, std::atoi(e)) : kDefaultTxLeadInMs;
    }();
    return value;
}

inline int configuredTxTailMs() {
    static const int value = [] {
        const char* e = std::getenv("ULTRA_TX_TAIL_MS");
        return (e && *e) ? std::max(0, std::atoi(e)) : kDefaultTxTailMs;
    }();
    return value;
}

inline uint64_t txGuardSamplesForMs(
        int duration_ms,
        uint32_t sample_rate = kOFDMSampleRate) {
    return static_cast<uint64_t>(sample_rate) *
           static_cast<uint64_t>(std::max(0, duration_ms)) / 1000u;
}

inline uint64_t txPostProcessGuardSamples(
        int lead_in_ms = -1,
        int tail_ms = -1,
        uint32_t sample_rate = kOFDMSampleRate) {
    const int lead = lead_in_ms >= 0 ? lead_in_ms : configuredTxLeadInMs();
    const int tail = tail_ms >= 0 ? tail_ms : configuredTxTailMs();
    // This deliberately matches ModemEngine's integer sample arithmetic exactly.
    return txGuardSamplesForMs(lead, sample_rate) +
           txGuardSamplesForMs(tail, sample_rate);
}

inline uint32_t sampleDurationCeilMs(
        uint64_t samples,
        uint32_t sample_rate = kOFDMSampleRate) {
    return static_cast<uint32_t>(std::min<uint64_t>(
        (samples * 1000u + sample_rate - 1u) / sample_rate,
        0xFFFFFFFFull));
}

inline uint64_t postProcessedTxSamples(
        uint64_t waveform_samples,
        int lead_in_ms = -1,
        int tail_ms = -1,
        uint32_t sample_rate = kOFDMSampleRate) {
    return waveform_samples +
           txPostProcessGuardSamples(lead_in_ms, tail_ms, sample_rate);
}

inline uint32_t postProcessedTxDurationFromSamplesMs(
        uint64_t waveform_samples,
        int lead_in_ms = -1,
        int tail_ms = -1,
        uint32_t sample_rate = kOFDMSampleRate) {
    return sampleDurationCeilMs(
        postProcessedTxSamples(
            waveform_samples, lead_in_ms, tail_ms, sample_rate),
        sample_rate);
}

// ═════════════════════ Software-ALC (closed-loop TX-drive control) ═════════════════════
// BUG-QAM16-RIG-LEVEL-BUDGET: a link can be dominated by the receiver's chain noise while the
// sender still has unused TX level headroom, which the sender cannot see. The RECEIVER measures, per
// decoded burst: (a) data-segment RMS over the group's kept data frames, (b) its idle
// chain-noise floor (the receiver noise floor, INV-NOISE-FLOOR-001), (c) the burst crest factor CF = peak/RMS (clip
// signature). It derives a verdict — LOW (headroom available), CLIPPED (upstream clipping),
// OK — and feeds a 2-bit drive advisory back on the tone-burst ACK (bits [30..31]); the
// SENDER walks its per-burst peak target (tx_drive) within [configured baseline, 0.85].
//
// ULTRA_SOFTWARE_ALC=0 disables the LOOP on both ends (receiver always advises hold, sender
// ignores advisories); the receiver-side LEVEL ADVISORY log line stays active either way.
inline bool softwareAlcEnabled() {
    static const bool enabled = [] {
        const char* e = std::getenv("ULTRA_SOFTWARE_ALC");
        return !(e && e[0] == '0');  // default ON
    }();
    return enabled;
}

// Per-burst RX level verdict (receiver-side measurement, decoder-computed).
enum class RxLevelVerdict : int {
    OK = 0,       // healthy level, no advisory
    LOW = 1,      // data rides < kAlcLowHeadroomDb over the chain-noise floor
    CLIPPED = 2,  // crest factor collapsed below kAlcClipCfDb (upstream clipping)
};

// LOW threshold: burst data RMS over the idle chain-noise floor, in dB (env
// ULTRA_ALC_LOW_DB). Default 12 dB, derived from three anchors:
//  1. MEASURED separation: the level-limited rig state reads ~6-7 dB (wire captures,
//     BUG-QAM16-RIG-LEVEL-BUDGET), a healthy sim-reference link at Good@20 reads ~20 dB
//     — 12 splits them with >=5 dB margin each side.
//  2. FIRST PRINCIPLES: with data >=12 dB above the noise floor, the floor degrades a
//     channel-noise-limited link by <= 10*log10(1+10^-1.2) ~= 0.27 dB — the chain has
//     stopped being the bottleneck, so no drive-up is warranted; below it, the arriving
//     level itself caps the dense-constellation rungs (16QAM R1/2 needs ~11-13 dB eff.).
//  3. LOOP GEOMETRY: the full ALC walk (0.5 -> 0.85 peak target) is +4.6 dB — from the
//     measured 6-7 dB it reaches ~11-12 dB, i.e. the loop converges AT this threshold
//     (or at the digital ceiling), never chasing an unreachable target.
inline float alcLowHeadroomDb() {
    static const float v = [] {
        if (const char* e = std::getenv("ULTRA_ALC_LOW_DB")) {
            const float f = static_cast<float>(std::atof(e));
            if (f > 0.0f && f < 40.0f) return f;
        }
        return 12.0f;
    }();
    return v;
}

// CLIPPED threshold: burst data crest factor (peak/RMS) in dB below which upstream
// clipping is assumed (env ULTRA_ALC_CLIP_CF_DB). Default 6.5 dB:
//  - healthy OFDM data arrives at CF ~9-14 dB (near-Gaussian sum of ~59 carriers:
//    max|x| over an N-sample burst ~ sqrt(2 ln N)*sigma ~= 12-13 dB at N~3e4; wire
//    captures measured 9-14);
//  - a noise-dominated segment (the LOW case) is itself Gaussian -> CF ~10-12 dB, so
//    a buried burst can NOT false-trigger CLIPPED;
//  - hard upstream clipping collapses CF toward 0-6 dB (a square-waved rig chain
//    measured CF=1.01 ~= 0.1 dB).
//  6.5 dB sits >=2.5 dB below the healthy floor and >=3 dB above the collapse signature.
inline float alcClipCrestFactorDb() {
    static const float v = [] {
        if (const char* e = std::getenv("ULTRA_ALC_CLIP_CF_DB")) {
            const float f = static_cast<float>(std::atof(e));
            if (f > 0.0f && f < 12.0f) return f;
        }
        return 6.5f;
    }();
    return v;
}

// Advisory hysteresis: consecutive LOW bursts required before advising "up". A single
// LOW can be a deep-fade artifact (the burst-average is fade-averaged over ~1-2 Tc,
// but a whole-burst trough remains possible); two consecutive multi-second bursts
// decorrelate across Tc. CLIPPED advises "down" IMMEDIATELY (clipping destroys frames
// now; asymmetric fast-attack/slow-release is classic ALC).
inline constexpr int kAlcLowStreakForUp = 2;

// Sender step sizes: +0.5 dB per advised-up ACK (slow release), -2 dB per advised-down
// (fast attack). One adjustment per ACKed group (repeat-ACK detections are deduped).
inline constexpr float kAlcUpStepFactor = 1.0593f;    // 10^(0.5/20)
inline constexpr float kAlcDownStepFactor = 0.7943f;  // 10^(-2/20)

}  // namespace connection_policy
}  // namespace protocol
}  // namespace ultra
