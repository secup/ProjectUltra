#pragma once

// connection_policy_timing.hpp - PHY geometry, frame/burst airtime, CW counts, session data rate.

#include "connection_policy_channel.hpp"
#include "frame_v2.hpp"
#include "mcdpsk_frame.hpp"
#include "waveform_selection.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>

namespace ultra {
namespace protocol {
namespace connection_policy {

inline constexpr uint32_t kOFDMSampleRate = 48000;
// Hard production ceiling for one OFDM key-down. The configured base ceiling is
// lower (and may be streak-escalated), but ULTRA_MAX_BURST_AIRTIME_MS is clamped
// to this value. Decoder-side half-duplex guards use the same ceiling when the
// burst descriptor was lost and exact group geometry is therefore unavailable.
inline constexpr uint32_t kMaxBurstAirtimeCeilingMs = 12000;

inline constexpr uint32_t kWideOFDMFFTSamples = 1024;
inline constexpr uint32_t kWideOFDMLongCPSamples = 128;
inline constexpr uint32_t kWideOFDMSymbolSamples = kWideOFDMFFTSamples + kWideOFDMLongCPSamples;
// The production ModemEngine installs presets::balanced() in StreamingEncoder:
// 1024 FFT + the live MEDIUM CP (96 samples).  kWideOFDMSymbolSamples above is
// used by the conservative airtime-ceiling policy; physical play-head
// accounting must use the samples the encoder actually returns.
inline constexpr uint32_t kWideOFDMWireCPSamples = 96;
inline constexpr uint32_t kWideOFDMWireSymbolSamples =
    kWideOFDMFFTSamples + kWideOFDMWireCPSamples;
inline constexpr uint32_t kWideOFDMCarriers = 59;
inline constexpr uint32_t kWideOFDMChirpDurationMs = 500;
inline constexpr uint32_t kWideOFDMChirpGapMs = 100;
inline constexpr uint32_t kWideOFDMFullAnchorExtraSamples =
    2 * ((kOFDMSampleRate * kWideOFDMChirpDurationMs) / 1000) +
    2 * ((kOFDMSampleRate * kWideOFDMChirpGapMs) / 1000);
inline constexpr uint32_t kWideOFDMFullAnchorExtraMs =
    (kWideOFDMFullAnchorExtraSamples * 1000 + kOFDMSampleRate - 1) / kOFDMSampleRate;

inline constexpr uint32_t kNarrowOFDMSymbolSamples = 2240;
inline constexpr uint32_t kNarrowOFDMCarriers = 21;
// The narrowband burst anchor: a dual chirp of two 500 ms sweeps with two 100 ms gaps
// (presets::narrowbandOFDM chirp, OFDMChirpWaveform::getChirpConfig gap), counted the way
// kWideOFDMFullAnchorExtraSamples counts the wideband one. OFDM_NARROW sends it at connect, on
// resends and switches and after an unclean group; warm groups go chirp-less
// (sync/acquisition_mode.hpp). The narrowband ACK timeout always prices it (the longer case).
inline constexpr uint32_t kNarrowOFDMChirpDurationMs = 500;  // = presets::narrowbandOFDM() (test-pinned)
inline constexpr uint32_t kNarrowOFDMChirpGapMs = 100;
// A narrowband burst's DATA: 16 codewords, on every rung, in frames of 8. A
// 500 Hz data frame is ONE turbo codeword of cw x 648 bits, and a longer codeword decodes lower and
// averages over more of a fade: measure_ack_fer (narrow, production TX, 7.3 Hz) at 4 / 8 / 16
// codewords per frame - AWGN waterfalls ~1-1.5 dB lower (64QAM R2/3 at 15 dB 83 / 12 / 0 % FER,
// 32QAM R2/3 at 12 dB 100 / 62 / 4 %), ITU Good FER down at every SNR (8PSK R2/3 at 14 dB 23 / 10 / 8 %,
// 16QAM R3/4 at 18 dB 31 / 23 / 21 %, 32QAM R2/3 at 22 dB 27 / 19 %), and two LTS symbols per frame
// instead of per four codewords. At a fixed 16 codewords per burst the frame length leaves the
// burst's airtime and the round's fixed cost (anchor, descriptor, tone ACK) unchanged.
inline constexpr int kNarrowOFDMBurstCodewords = 16;
inline constexpr int kNarrowOFDMFrameCodewords = 8;
// A narrowband burst's frames: what one key-down carries (prepareUnifiedBurstWindow, the timeout
// repair cap) and what the rate selector prices per cycle (latentRateCandidateGeometryFor), for
// frames of cw codewords. Two at the default 8: every burst is a group, so it carries the descriptor.
inline constexpr size_t narrowOFDMBurstFrames(int cw_count) {
    // Two frames from the default size up (the dense rungs' longer frames keep ~9 s of data per
    // burst); a smaller forced frame keeps the burst's 16 codewords.
    return cw_count >= kNarrowOFDMFrameCodewords ? size_t{2}
           : cw_count > 0 ? static_cast<size_t>(kNarrowOFDMBurstCodewords / cw_count)
                          : size_t{1};
}

inline constexpr uint32_t kNarrowOFDMFullAnchorExtraMs =
    2 * kNarrowOFDMChirpDurationMs + 2 * kNarrowOFDMChirpGapMs;
// Coded bits per LDPC codeword (802.11n, Z=27: n=648). Airtime scales with the TOTAL
// coded bits of a frame (cw x 648).
inline constexpr uint32_t kLDPCBitsPerCodeword = 648;

inline constexpr uint32_t kMCDPSKDualChirpPreambleMs = 1200;
// The 500 Hz handshake profile (mc_dpsk_presets::narrowband(), test-pinned): 4 carriers, 1024-sample
// symbols, two 1000 ms chirps with the same 100 ms gaps - a 2200 ms preamble. Its CONNECT is 9.3 s of
// air against the wideband's ~5 s, so the handshake timers price it on its own geometry
// (BUG-NARROW-HANDSHAKE-AIRTIME-MODEL).
inline constexpr int kNarrowMCDPSKControlCarriers = 4;
inline constexpr int kNarrowMCDPSKControlSamplesPerSymbol = 1024;
inline constexpr uint32_t kNarrowMCDPSKChirpMs = 1000;
inline constexpr uint32_t kNarrowMCDPSKDualChirpPreambleMs =
    2 * kNarrowMCDPSKChirpMs + (kMCDPSKDualChirpPreambleMs - 2 * 500);
inline constexpr uint32_t kMCDPSKInterFrameGuardMs = 100;

struct OFDMFrameTiming {
    uint32_t data_symbols = 0;
    uint32_t ack_symbols = 0;
    uint32_t data_ms = 0;
    uint32_t ack_ms = 0;
};

struct MCDPSKFrameTiming {
    uint32_t overhead_symbols = 0;
    uint32_t data_only_symbols = 0;
    uint32_t data_symbols = 0;
    uint32_t ack_symbols = 0;
    uint32_t overhead_ms = 0;
    uint32_t data_only_ms = 0;
    uint32_t data_ms = 0;
    uint32_t ack_ms = 0;
};

inline uint32_t bitsPerOFDMSymbol(uint32_t carriers,
                                  bool include_pilots,
                                  int pilot_spacing,
                                  Modulation mod) {
    return static_cast<uint32_t>(ofdm_link_adaptation::bitsPerOFDMSymbol(
        static_cast<int>(carriers), include_pilots, pilot_spacing, mod));
}

inline uint32_t wideOFDMSymbolsForCodewords(Modulation mod, CodeRate rate, int codewords) {
    const int pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(mod, rate);
    const uint32_t bits_per_symbol = bitsPerOFDMSymbol(
        kWideOFDMCarriers, true, pilot_spacing, mod);
    const uint32_t frame_bits =
        static_cast<uint32_t>(codewords) * kLDPCBitsPerCodeword;
    const uint32_t data_symbols = (frame_bits + bits_per_symbol - 1) / bits_per_symbol;
    return 2 + data_symbols;
}

// Sample-exact counterpart to wideOFDMFrameTimingForCodewords() for the live
// ModemEngine/StreamingEncoder geometry.  The returned extent includes the two
// LTS symbols that connectedDataPreambleForFrame() emits, but not a chirp.
inline uint64_t wideOFDMWireFrameSamplesForCodewords(
        Modulation mod,
        CodeRate rate,
        int codewords) {
    return static_cast<uint64_t>(wideOFDMSymbolsForCodewords(
               mod, rate, std::clamp(codewords, 1, 255))) *
           kWideOFDMWireSymbolSamples;
}

// Exact default descriptor-bearing burst shape emitted by encodeBurstLight().
// A singleton has no descriptor and goes through encodeFrame().  Every
// multi-frame turn has one full QPSK-R1/4 descriptor; a repair/mode-switch can
// additionally replace the DATA group-start's light LTS with a full chirp.
inline uint64_t wideOFDMWireBurstSamples(
        Modulation data_mod,
        CodeRate data_rate,
        size_t frame_count,
        int cw_count = v2::kDefaultFixedFrameCodewords,
        bool force_full_group_start = false,
        Modulation control_mod = Modulation::QPSK) {
    if (frame_count == 0) return 0;

    uint64_t samples = kWideOFDMFullAnchorExtraSamples;
    if (frame_count > 1) {
        samples += wideOFDMWireFrameSamplesForCodewords(
            control_mod, CodeRate::R1_4, 1);
    }
    samples += static_cast<uint64_t>(frame_count) *
               wideOFDMWireFrameSamplesForCodewords(
                   data_mod, data_rate, cw_count);
    if (frame_count > 1 && force_full_group_start) {
        samples += kWideOFDMFullAnchorExtraSamples;
    }
    return samples;
}

// The receiver's full-anchor chirp search window (StreamingDecoder CHIRP_MAX_SEARCH, 120000
// samples at 48 kHz): an anchor that straddles one window is found in the next.
inline constexpr uint32_t kFullAnchorSearchWindowMs = 2500;

// Exact physical timing for a serialized DATA frame. Unlike wideOFDMFrameTiming(),
// this does not sanitize to the fixed-frame range: it times whatever total_cw the
// frame's own header carries (1..255, the uint8_t wire range). No sender emits a DATA
// frame past the fixed 16-CW ceiling, so production counts are 1..16.
inline OFDMFrameTiming wideOFDMFrameTimingForCodewords(Modulation mod,
                                                       CodeRate rate,
                                                       int cw_count) {
    cw_count = std::clamp(cw_count, 1, 255);
    constexpr float symbol_ms =
        (1000.0f * static_cast<float>(kWideOFDMSymbolSamples)) /
        static_cast<float>(kOFDMSampleRate);

    OFDMFrameTiming timing;
    // The ACK/control frame is ALWAYS a 1-CW frame.
    timing.data_symbols = wideOFDMSymbolsForCodewords(mod, rate, cw_count);
    timing.ack_symbols = wideOFDMSymbolsForCodewords(mod, rate, 1);
    timing.data_ms = static_cast<uint32_t>(timing.data_symbols * symbol_ms + 0.5f);
    timing.ack_ms = static_cast<uint32_t>(timing.ack_symbols * symbol_ms + 0.5f);
    return timing;
}

inline OFDMFrameTiming wideOFDMFrameTiming(Modulation mod,
                                           CodeRate rate,
                                           int cw_count = v2::kDefaultFixedFrameCodewords) {
    return wideOFDMFrameTimingForCodewords(
        mod, rate, v2::sanitizeFixedFrameCodewords(cw_count));
}

// The connected wideband receiver's frame-structure acquisition window
// (SyncController::structureSearchWindowSamples(OFDMChirpWaveform::frameStructureSpanSamples())):
// the one-codeword QPSK R1/4 control frame's template plus one symbol of timing refinement, the
// search backtrack (9600 samples) and the RMS probe (1000). A connected wideband receiver acquires
// every group start and lone frame this way (sync/acquisition_mode.hpp), not on the 2.5 s chirp
// search (kFullAnchorSearchWindowMs); a frame is wholly inside the first two windows that see it.
// Priced on the long-CP symbol, so never shorter than the live window (CTest FrameStructureDetector).
inline uint32_t wideOFDMStructureWindowMs() {
    constexpr uint32_t kSearchBacktrackAndRmsProbeSamples = 9600 + 1000;
    const uint32_t template_samples =
        (wideOFDMSymbolsForCodewords(Modulation::QPSK, CodeRate::R1_4, 1) + 1) *
        kWideOFDMSymbolSamples;
    const uint32_t samples = template_samples + kSearchBacktrackAndRmsProbeSamples;
    return (samples * 1000 + kOFDMSampleRate - 1) / kOFDMSampleRate;
}

// Conservative receiver-side extent after accepting the training position of
// an expected full OFDM anchor. In the longest wire shape that anchor belongs to
// the BURST_HEADER descriptor; the descriptor's remaining QPSK-R1/4 LTS+payload
// precedes a DATA burst that may consume the entire production airtime ceiling.
// A group-start anchor without a descriptor is shorter, so this remains safe.
inline uint32_t maxWideOFDMPhysicalTurnAfterAnchorTrainingMs() {
    const OFDMFrameTiming descriptor =
        wideOFDMFrameTiming(Modulation::QPSK, CodeRate::R1_4, 1);
    return kMaxBurstAirtimeCeilingMs + descriptor.ack_ms;
}

inline uint32_t wideOFDMBurstAirtimeMs(Modulation mod,
                                       CodeRate rate,
                                       size_t frame_count,
                                       int cw_count = v2::kDefaultFixedFrameCodewords) {
    if (frame_count == 0) {
        return 0;
    }

    const OFDMFrameTiming timing =
        wideOFDMFrameTiming(mod, rate, cw_count);
    // Every nonempty physical OFDM turn has one full chirp+LTS anchor. In
    // particular, encodeBurstLight({one frame}) deliberately calls encodeFrame()
    // rather than encodeFrameLight(), so omitting this term for a singleton makes
    // its play-head and retry deadline 1.2 seconds early.
    // Continuations use light LTS-only preambles (no per-frame re-anchor).
    const uint64_t burst_ms = static_cast<uint64_t>(frame_count) * timing.data_ms +
                              kWideOFDMFullAnchorExtraMs;
    return static_cast<uint32_t>(std::min<uint64_t>(burst_ms, 0xFFFFFFFFull));
}

// Derive the number of DATA frames that fit in one physical OFDM key-down.
// This is deliberately a pure geometry function: both the transmitter's burst
// builder and any rate selector comparing candidate rungs must use the same
// calculation.  In particular, an observed five-frame group says nothing about
// how many frames a different modulation/rate/CW candidate would fit.
inline size_t wideOFDMBurstFrameBudget(Modulation mod,
                                       CodeRate rate,
                                       int cw_count,
                                       size_t max_frames,
                                       uint32_t ceiling_ms,
                                       uint32_t group_start_extra_ms = 0) {
    if (max_frames <= 1) {
        return std::max<size_t>(1, max_frames);
    }
    size_t frames = 1;
    while (frames < max_frames) {
        const uint32_t airtime_ms = wideOFDMBurstAirtimeMs(
            mod, rate, frames + 1, cw_count);
        const uint64_t physical_signal_ms =
            static_cast<uint64_t>(airtime_ms) + group_start_extra_ms;
        if (physical_signal_ms > ceiling_ms) {
            break;
        }
        ++frames;
    }
    return frames;
}

inline uint32_t configuredBaseBurstAirtimeMs() {
    static const uint32_t value = [] {
        uint32_t configured = 8600;
        if (const char* env = std::getenv("ULTRA_MAX_BURST_AIRTIME_MS")) {
            const long parsed = std::strtol(env, nullptr, 10);
            if (parsed >= 5000 && parsed <= kMaxBurstAirtimeCeilingMs) {
                configured = static_cast<uint32_t>(parsed);
            }
        }
        return configured;
    }();
    return value;
}

// Production ceiling for a candidate rung after the clean-delivery evidence
// available at this decision.  Keeping this alongside the pure frame-budget
// function prevents the selector and sender from silently acquiring different
// definitions of a physical cycle.
inline uint32_t burstAirtimeCeilingMs(Modulation mod,
                                      CodeRate rate,
                                      int clean_group_streak) {
    // Dense rungs (>= 8PSK R2/3) escalate the key-down after two clean groups; the
    // robust rungs keep the base ceiling.
    constexpr uint32_t kEscalatedBurstAirtimeMs = 11500;
    const bool dense_rung =
        coherentRungIndexFor(mod, rate) >= kRungIdxQam8R23;
    const bool streak_proven = dense_rung && clean_group_streak >= 2;
    const uint32_t base = configuredBaseBurstAirtimeMs();
    return streak_proven ? std::max(base, kEscalatedBurstAirtimeMs) : base;
}

// Recommend fixed-frame CW count for a given OFDM data rate + waveform.
// Inputs are deterministic and shared by both peers (rate is negotiated;
// waveform is negotiated too) so both peers compute the same CW count
// without risk of one reading a different SNR/fading and picking a
// different CW geometry.
//
// Wide OFDM (OFDM_CHIRP):
//   R1/2, R2/3, R3/4 → 8 (hardware, 5KB R1/2 SNR=15 Good fading: CW=8
//   delivered +50 % over CW=4 with fewer retransmissions: per-frame
//   preamble/header overhead amortized over twice the payload).
//   R1/4 stays at default 4 (low-SNR robustness, no measured win wider).
//
// Narrow OFDM (OFDM_NARROW): kNarrowOFDMFrameCodewords (8) on every rung, two frames per burst
// (narrowOFDMBurstFrames): the burst's 16 codewords in longer turbo codewords - measured lower FER
// on AWGN and ITU Good alike (kNarrowOFDMBurstCodewords). The burst stays at 16 codewords: THREE
// CW=8 frames (~18 s of data at QPSK R1/2) fail one seed in three (LDPC-frame sim A/B).
inline int recommendCWCount(CodeRate rate, WaveformMode waveform) {
    if (waveform == WaveformMode::OFDM_NARROW) {
        (void)rate;
        return kNarrowOFDMFrameCodewords;
    }
    if (const auto* descriptor = ofdmCodeRateDescriptor(rate)) {
        return descriptor->wide_cw_count;
    }
    return v2::kDefaultFixedFrameCodewords;
}

// Modulation-aware data-frame CW policy for waveforms whose fade exposure is
// dominated by frame duration. OFDM keeps the fixed-frame policy above.
// MC-DPSK DBPSK / 16-FSK-F use variable LDPC frames; with R1/4, 3 CW carries
// a 37-byte ARQ payload, i.e. 32 file bytes after FILE_DATA overhead. 1 CW
// cannot carry file data and 2 CW is too slow to be operationally useful.
inline int recommendCWCount(Modulation mod, CodeRate rate, WaveformMode waveform) {
    if (waveform == WaveformMode::MC_DPSK &&
        (mod == Modulation::DBPSK || mod == Modulation::MFSK16_FAST)) {  // 16-FSK-F: DBPSK's slot
        (void)rate;
        return 3;
    }
    // cw16 for 16QAM: a 16QAM cw8 frame is only ~672 ms, so the dense rung pays the LTS/header
    // overhead TWICE as often per bit as QPSK cw8 (~1272 ms). Baseline 16 matches
    // the cw8-QPSK frame airtime at 16QAM (same coherence exposure, half
    // the per-bit overhead; rung ceiling 3.3k -> ~3.9k). BASELINE only:
    // recommendCWCountForChannel's coherence walk still shrinks the frame whenever
    // its airtime would exceed the measured coherence time — the selection stays
    // channel-adaptive by construction (adaptivity rule).
    if (waveform == WaveformMode::OFDM_CHIRP && mod == Modulation::QAM16) {
        return 16;
    }
    // cw12 normalizes coherent 8PSK (3 bits/sym) frames
    // to the same ~1272 ms airtime as QPSK cw8 / 16QAM cw16 — the per-modulation
    // frame-duration rule (12 × 648 coded bits / ~153 bits/sym ≈ 51 symbols).
    // The coherence walk in recommendCWCountForChannel still shrinks it past the
    // measured Tc.
    if (waveform == WaveformMode::OFDM_CHIRP && mod == Modulation::QAM8) {
        return 12;
    }
    // 32QAM: the same frame-duration rule (4 x bits per symbol: QPSK 8, 8PSK 12,
    // 16QAM 16) asks 20 for 5 bits; the fixed frame holds at most kMaxFixedFrameCodewords (16).
    // Measured (turbo, measure_ack_fer): 16 codewords decode ~0.7 dB lower than 8 on AWGN (one
    // longer turbo codeword) and the same on ITU Good. The coherence walk in
    // recommendCWCountForFading still shortens it past the measured Tc.
    // 64QAM: the rule asks 24 for 6 bits; capped the same way.
    if (waveform == WaveformMode::OFDM_CHIRP &&
        (mod == Modulation::QAM32 || mod == Modulation::QAM64)) {
        return v2::kMaxFixedFrameCodewords;
    }
    // 500 Hz: the dense constellations keep the 8PSK R2/3 frame's AIRTIME (kNarrowOFDMFrameCodewords
    // codewords at 3 bits), so a burst of two frames stays ~9 s of data and the round's fixed cost is
    // paid as rarely: 16QAM 11, 32QAM 13, 64QAM 16 codewords (the frame-duration rule the wideband uses,
    // QPSK 8 / 8PSK 12 / 16QAM 16; capped at kMaxFixedFrameCodewords). One longer turbo codeword also
    // decodes lower: 64QAM R2/3 at AWGN 15 dB 83 / 12 / 0 % FER at 4 / 8 / 16 codewords.
    if (waveform == WaveformMode::OFDM_NARROW) {
        const int bits = static_cast<int>(getBitsPerSymbol(mod));
        if (bits > 3) {
            return std::min(v2::kMaxFixedFrameCodewords,
                            (kNarrowOFDMFrameCodewords * bits + 1) / 3);
        }
    }
    return recommendCWCount(rate, waveform);
}

// Counterfactual CW geometry for a receiver-issued rate command.  The tone-ACK
// command carries only the target ladder rung; it does not carry the receiver's
// local fading estimate or a requested CW count.  The sender chooses its actual
// channel-refined CW and announces that value in the following burst descriptor.
// Until that descriptor arrives, the only peer-independent geometry the receiver
// can price is the deterministic baseline.
// Feeding receiver-local fading into this prediction can invent a wire shape the
// sender never uses (e.g. predicted CW=5/N=9 while the sender sent CW=8/N=5).
inline int receiverRateCommandCandidateCWCount(Modulation mod,
                                               CodeRate rate,
                                               WaveformMode waveform) {
    return recommendCWCount(mod, rate, waveform);
}

// Coherence-only CW refinement: the baseline frame shortened until its airtime fits the coherence
// time of the measured channel class's design Doppler (or an explicit Doppler). No SNR input.
inline int recommendCWCountForFading(Modulation mod,
                                     CodeRate rate,
                                     WaveformMode waveform,
                                     float fading_index,
                                     float doppler_hz = -1.0f) {
    const int baseline = recommendCWCount(mod, rate, waveform);
    if (waveform != WaveformMode::OFDM_CHIRP ||
        !ofdm_link_adaptation::isCoherentModulation(mod)) {
        return baseline;
    }

    const auto* descriptor = ofdmCodeRateDescriptor(rate);
    const auto* coherence_floor = ofdmCodeRateDescriptor(CodeRate::R1_2);
    if (descriptor == nullptr || coherence_floor == nullptr ||
        descriptor->code_rate < coherence_floor->code_rate) {
        return baseline;
    }

    // Derive the design Doppler from the measured channel class (fading_index)
    // unless a caller overrides it explicitly (>0). Good→0.1 Hz keeps cw=8;
    // Moderate→0.5 Hz keeps the protective shorter-frame cap.
    const float effective_doppler =
        (doppler_hz > 0.0f) ? doppler_hz : designDopplerForFadingIndex(fading_index);
    const uint32_t coherence_ms = coherenceTimeMsForDoppler(effective_doppler);
    int selected = v2::kDefaultFixedFrameCodewords;
    for (int candidate = baseline; candidate >= v2::kDefaultFixedFrameCodewords; --candidate) {
        const auto timing = wideOFDMFrameTiming(mod, rate, candidate);
        if (timing.data_ms <= coherence_ms) {
            selected = candidate;
            break;
        }
    }
    return v2::sanitizeFixedFrameCodewords(selected);
}

// The frame's codeword count on this channel: the coherence walk above. (Until 2026-12-11 an
// SNR >= 25 dB on the AWGN class short-cut it to the baseline, isNearAwgnOFDM. The AWGN class walks
// at the Good design Doppler, Tc 4230 ms, which every baseline frame fits: the walk returns the
// baseline there for every waveform, constellation and rate - CTest ConnectionPolicy pins it.)
inline int recommendCWCountForChannel(Modulation mod,
                                      CodeRate rate,
                                      WaveformMode waveform,
                                      float fading_index,
                                      float doppler_hz = -1.0f) {
    return recommendCWCountForFading(mod, rate, waveform, fading_index, doppler_hz);
}

// The codeword count a rung's data frame carries in a session: a value BOTH ends must agree on,
// so it is computed from what both ends know (the rung), never from one end's channel reading.
// The sender announces it (burst descriptor cw_per_frame, MODE_CHANGE cw_count); a receiver that
// loses a descriptor predicts it (INV-DESC-RUNG-PRIOR-001). Only the receiver measures the channel:
// a coherence-capped count from its verdict would differ from the unmeasured sender's, and every
// lost descriptor would then be decoded at the wrong count. The rung's baseline - what every
// session consumer computed until 2026-12-11 (they ran at the Good design Doppler, whose walk
// returns the baseline; CTest ConnectionPolicy pins it). A Moderate frame cap comes back only
// through the wire (docs/SENDER_CHANNEL_CLASS_DESIGN_2026_12_11.md).
inline int agreedFrameCodewords(Modulation mod, CodeRate rate, WaveformMode waveform) {
    return recommendCWCount(mod, rate, waveform);
}

inline uint32_t bitsPerMCDPSKCarrier(Modulation mod) {
    switch (mod) {
        case Modulation::DBPSK: return 1;
        case Modulation::D8PSK: return 3;
        case Modulation::DQPSK:
        default: return 2;
    }
}

// Coded bits per symbol time of an MC-DPSK-family rung: every carrier's constellation bits, or
// log2(16) for 16-FSK whatever the carrier count (one tone per symbol time).
inline uint32_t mcDpskBitsPerSymbolTime(Modulation mod, int num_carriers) {
    if (isMfskModulation(mod)) return 4;
    return static_cast<uint32_t>(std::clamp(num_carriers, 1, 64)) * bitsPerMCDPSKCarrier(mod);
}

inline uint32_t mcDpskSymbolsToMs(uint32_t symbols, int samples_per_symbol) {
    const int sps = std::clamp(samples_per_symbol, 1, 8192);
    return static_cast<uint32_t>(
        (static_cast<uint64_t>(symbols) * static_cast<uint64_t>(sps) * 1000ULL +
         kOFDMSampleRate / 2) / kOFDMSampleRate);
}

inline MCDPSKFrameTiming mcDpskFrameTiming(Modulation mod,
                                           int num_carriers,
                                           int samples_per_symbol,
                                           int data_cw_count = v2::kDefaultFixedFrameCodewords) {
    const int carriers = std::clamp(num_carriers, 1, 64);
    const int sps = std::clamp(samples_per_symbol, 1, 8192);
    const int cw_count = v2::sanitizeFixedFrameCodewords(data_cw_count);
    const uint32_t bits_per_symbol = mcDpskBitsPerSymbolTime(mod, carriers);
    const uint32_t data_symbols_per_cw =
        (kLDPCBitsPerCodeword + bits_per_symbol - 1) / bits_per_symbol;

    constexpr uint32_t kMCDPSKTrainingSymbols = 8;
    constexpr uint32_t kMCDPSKReferenceSymbols = 1;
    const uint32_t overhead_symbols = kMCDPSKTrainingSymbols + kMCDPSKReferenceSymbols;

    MCDPSKFrameTiming timing;
    timing.overhead_symbols = overhead_symbols;
    // A compact DATA frame's air bits (mcdpsk_frame::airBitsFor): cw_count x 648 at every rung but
    // MFSK16_FAST, which sends the same block in half. The ACK-sized control frame stays one full
    // codeword (v2 control frames are not compact).
    timing.data_only_symbols =
        mod == Modulation::MFSK16_FAST
            ? (static_cast<uint32_t>(mcdpsk_frame::airBitsFor(cw_count, mod)) + bits_per_symbol - 1) /
                  bits_per_symbol
            : static_cast<uint32_t>(cw_count) * data_symbols_per_cw;
    timing.data_symbols = overhead_symbols + timing.data_only_symbols;
    timing.ack_symbols = overhead_symbols + data_symbols_per_cw;
    timing.overhead_ms = mcDpskSymbolsToMs(timing.overhead_symbols, sps);
    timing.data_only_ms = mcDpskSymbolsToMs(timing.data_only_symbols, sps);
    timing.data_ms = mcDpskSymbolsToMs(timing.data_symbols, sps);
    timing.ack_ms = mcDpskSymbolsToMs(timing.ack_symbols, sps);
    return timing;
}

inline uint32_t mcDpskBurstAirtimeMs(const MCDPSKFrameTiming& timing,
                                     size_t window_size,
                                     uint32_t chirp_preamble_ms = kMCDPSKDualChirpPreambleMs) {
    if (window_size == 0) return 0;
    const uint64_t burst_ms =
        static_cast<uint64_t>(chirp_preamble_ms) +
        static_cast<uint64_t>(timing.overhead_ms) +
        static_cast<uint64_t>(window_size) * timing.data_only_ms;
    return static_cast<uint32_t>(
        std::min<uint64_t>(burst_ms, static_cast<uint64_t>(UINT32_MAX)));
}

// A handshake control frame's air time (CONNECT / CONNECT_ACK / CONNECT_NAK of `codewords`
// codewords on the MC-DPSK control profile): the dual-chirp preamble (the 500 Hz call's is 2.2 s),
// training, the codewords, and an inter-frame guard either side. Connection prices its own call
// with it (connectControlFrameAirtimeMs), and a monitor prices a call it heard.
inline uint32_t handshakeControlFrameAirtimeMs(Modulation control_mod, int num_carriers,
                                               int samples_per_symbol, bool narrowband,
                                               int codewords) {
    const auto timing = mcDpskFrameTiming(
        control_mod, narrowband ? kNarrowMCDPSKControlCarriers : num_carriers,
        narrowband ? kNarrowMCDPSKControlSamplesPerSymbol : samples_per_symbol,
        std::max(1, codewords));
    const uint64_t airtime_ms =
        static_cast<uint64_t>(mcDpskBurstAirtimeMs(
            timing, 1, narrowband ? kNarrowMCDPSKDualChirpPreambleMs : kMCDPSKDualChirpPreambleMs)) +
        2ULL * static_cast<uint64_t>(kMCDPSKInterFrameGuardMs);
    return static_cast<uint32_t>(std::min<uint64_t>(airtime_ms, 0xFFFFFFFFull));
}

// Airtime of a narrowband OFDM frame at this rung: the rung's own pilot spacing on the 21
// narrowband carriers (the waveform's layout, ofdm_link_adaptation::recommendedPilotSpacing),
// 2 LTS symbols plus the codewords. The control frame (ACK, burst descriptor) rides the control
// profile, QPSK R1/4. The pilot spacing is per rung: a single fixed spacing mistimes frames
// (a QPSK R1/4 frame is 83 symbols).
inline OFDMFrameTiming narrowOFDMFrameTiming(Modulation mod, CodeRate rate,
                                             int cw_count = v2::kDefaultFixedFrameCodewords) {
    cw_count = v2::sanitizeFixedFrameCodewords(cw_count);
    constexpr float symbol_ms =
        (1000.0f * static_cast<float>(kNarrowOFDMSymbolSamples)) /
        static_cast<float>(kOFDMSampleRate);

    const uint32_t bits_per_symbol = bitsPerOFDMSymbol(
        kNarrowOFDMCarriers, true, ofdm_link_adaptation::recommendedPilotSpacing(mod, rate), mod);
    const uint32_t control_bits_per_symbol = bitsPerOFDMSymbol(
        kNarrowOFDMCarriers, true,
        ofdm_link_adaptation::recommendedPilotSpacing(Modulation::QPSK, CodeRate::R1_4),
        Modulation::QPSK);

    const uint32_t data_cw_symbols =
        (static_cast<uint32_t>(cw_count) * kLDPCBitsPerCodeword + bits_per_symbol - 1) / bits_per_symbol;
    const uint32_t ack_cw_symbols =
        (kLDPCBitsPerCodeword + control_bits_per_symbol - 1) / control_bits_per_symbol;

    OFDMFrameTiming timing;
    timing.data_symbols = 2 + data_cw_symbols;
    timing.ack_symbols = 2 + ack_cw_symbols;
    timing.data_ms = static_cast<uint32_t>(timing.data_symbols * symbol_ms + 0.5f);
    timing.ack_ms = static_cast<uint32_t>(timing.ack_symbols * symbol_ms + 0.5f);
    return timing;
}

// The information rate of a session's data rung: one data frame's payload over that frame's
// airtime - the PHY rate the rung carries, before anchors, ACKs and turnarounds (what a TNC host's
// BITRATE reports; BUG-TNC-BITRATE-NOMINAL). Derived from the same frame capacity and timing the
// ARQ uses, for every waveform; 0 when the geometry is unknown.
inline uint32_t sessionDataRateBps(WaveformMode mode, Modulation mod, CodeRate rate, int cw_count,
                                   int mc_dpsk_carriers, int mc_dpsk_samples_per_symbol) {
    size_t payload_bytes = 0;
    uint32_t frame_ms = 0;
    if (mode == WaveformMode::OFDM_CHIRP) {
        payload_bytes = v2::ofdmSessionPayloadCapacity(rate, cw_count);
        frame_ms = wideOFDMFrameTiming(mod, rate, cw_count).data_ms;
    } else if (mode == WaveformMode::OFDM_NARROW) {
        payload_bytes = v2::ofdmSessionPayloadCapacity(rate, cw_count);
        frame_ms = narrowOFDMFrameTiming(mod, rate, cw_count).data_ms;
    } else if (mode == WaveformMode::MC_DPSK) {
        if (mc_dpsk_carriers <= 0 || mc_dpsk_samples_per_symbol <= 0) return 0;
        payload_bytes = mcdpsk_frame::payloadCapacity(cw_count, rate);
        frame_ms = mcDpskFrameTiming(mod, mc_dpsk_carriers, mc_dpsk_samples_per_symbol, cw_count)
                       .data_ms;
    }
    if (frame_ms == 0 || payload_bytes == 0) return 0;
    return static_cast<uint32_t>(static_cast<uint64_t>(payload_bytes) * 8ULL * 1000ULL / frame_ms);
}

}  // namespace connection_policy
}  // namespace protocol
}  // namespace ultra
