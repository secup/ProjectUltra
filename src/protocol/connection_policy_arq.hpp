#pragma once

// connection_policy_arq.hpp - ARQ windows, ACK timeouts, listen-before-ACK, retransmission pacing.

#include "connection_policy_channel.hpp"
#include "connection_policy_timing.hpp"
#include "connection_policy_tx.hpp"
#include "frame_v2.hpp"
#include "waveform_selection.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>

namespace ultra {
namespace protocol {
namespace connection_policy {

// If an asynchronous ACK is requested after decoder evidence but without a
// descriptor-derived air-end, keep reverse TX silent for one entire maximum
// OFDM turn plus margin from the latest evidence. This is conservative by
// construction and bounded by the same production key-down ceiling.
inline constexpr int64_t kDescriptorLostReverseTxHoldMs =
    static_cast<int64_t>(kMaxBurstAirtimeCeilingMs) + 1000;

// ANCHORED-BURST BACKSTOP: an accepted anchor that frames no group (its descriptor lost)
// fires this long after the anchor's TRAINING START on the sample clock - the longest group a
// sender may key (kMaxBurstAirtimeCeilingMs) after a full descriptor (1410 ms) plus a margin
// (1200 ms) - and asks for a re-confirm ACK. One constant for the decoder's timer and the
// connection's fit test below. It is timed from the training start, not from when the search
// accepted the anchor (0.5-1.5 s of search latency later), as the derivation assumes.
inline constexpr uint32_t kAnchoredBackstopWindowMs = kMaxBurstAirtimeCeilingMs + 1410 + 1200;
// The sender's half of the re-confirm's timing. It resends the group the anchor opened at its
// key-up + RTO(n), from the INFLIGHT-RTO table both ends build for the rung; the anchor's training
// starts at most a lead-in and a full chirp anchor after that key-up. A re-confirm that is still on
// the air when the resend keys is heard by nobody: the sender is transmitting (half-duplex), and
// this end blanks its own receive over the resend's head - descriptor lost again, the next
// backstop, the same race (BUG-BACKSTOP-RACES-RTO: in six GUI runs at ITU Good 5 dB an unguarded
// backstop fires 0.84-0.86 s into the resend of a 4-frame group, RTO 15.7 s). The guard covers the sender's
// tail, its T/R recovery and decode scheduling.
inline constexpr uint32_t kBackstopReconfirmGuardMs = 500;
inline constexpr bool anchoredBackstopReconfirmFits(uint32_t sender_rto_ms,
                                                    uint32_t ack_airtime_ms) {
    const uint64_t anchor_after_keyup_ms =
        static_cast<uint64_t>(kDefaultTxLeadInMs) + kWideOFDMFullAnchorExtraMs;
    const uint64_t ack_end_ms = anchor_after_keyup_ms + kAnchoredBackstopWindowMs +
                                ack_airtime_ms + kBackstopReconfirmGuardMs;
    return ack_end_ms <= sender_rto_ms;
}
// The same arithmetic for a tone ACK listen-before-ACK has deferred, polled as it waits: keyed now,
// would it still be on the air when the sender resends the group whose anchor this end accepted
// `since_anchor_ms` ago (audio time)? Then nobody hears it, and keying it blanks this end's receive
// over the resend's head (BUG-DEFERRED-ACK-INTO-RESEND: GUI ITU Good 5 dB, a delayed SACK the
// provisional air gate holds to its ceiling keys 0.9 s into the resend). Unknown inputs (no anchor,
// no RTO) leave the decision to the other gates.
inline constexpr bool deferredToneAckCannotEndBeforeResend(int64_t since_anchor_ms,
                                                           uint32_t ack_airtime_ms,
                                                           uint32_t sender_rto_ms) {
    if (since_anchor_ms < 0 || sender_rto_ms == 0) {
        return false;
    }
    const uint64_t anchor_after_keyup_ms =
        static_cast<uint64_t>(kDefaultTxLeadInMs) + kWideOFDMFullAnchorExtraMs;
    return anchor_after_keyup_ms + static_cast<uint64_t>(since_anchor_ms) + ack_airtime_ms +
               kBackstopReconfirmGuardMs >
           sender_rto_ms;
}

// The same arithmetic before the ACK is keyed: the longest symbol duration (ms) whose ACK of
// `total_symbols` still ends before the sender's resend, from the audio time measured since the
// group's anchor. The receiver's modeled cap (Connection::publishToneAckAirtimeCap) budgets a
// fixed 1.4 s decode/turnaround margin after the burst; a receiver whose decode runs behind live
// audio keys later than that (TNC ITU Good 8 dB seed 502: a 6.8 s ACK keyed 3.7 s after an 8-frame
// burst's end met the 17.0 s resend 0.8 s before its end, BUG-ACK-OUTLIVES-RESEND). UINT32_MAX when
// unknown: no anchor, no RTO, or an anchor older than the RTO (stale - not this group's).
inline constexpr uint32_t toneAckSymbolMsCapSinceAnchor(int64_t since_anchor_ms,
                                                        uint32_t sender_rto_ms,
                                                        uint32_t total_symbols) {
    if (since_anchor_ms < 0 || sender_rto_ms == 0 || total_symbols == 0 ||
        static_cast<uint64_t>(since_anchor_ms) >= sender_rto_ms) {
        return UINT32_MAX;
    }
    const uint64_t used = static_cast<uint64_t>(kDefaultTxLeadInMs) + kWideOFDMFullAnchorExtraMs +
                          static_cast<uint64_t>(since_anchor_ms) + kBackstopReconfirmGuardMs;
    const uint64_t slot = sender_rto_ms > used ? sender_rto_ms - used : 0;
    return static_cast<uint32_t>(slot / total_symbols);
}

inline constexpr size_t kWideOFDMWindowFrames = 8;
// Hard cap on the in-flight OFDM ARQ window when the interactive tone-burst ack is the
// ack mechanism: the cap exists because the tone-burst per-frame SACK `frame_mask` must
// cover the whole in-flight window — a window wider than the mask leaves the trailing
// frames outside it, un-ackable, hence falsely "lost" and resent forever. The wide
// windows (ofdmWindowSize) never exceed it (static_assert there), so an N-frame message
// streams as <=cap-frame windows. SINGLE source of truth - code and tests reference it.
// The cap equals the 16-bit wire mask, so the coherent wide window
// (kCoherentWideOFDMWindowFrames) is fully SACK-addressable. Changing it is
// WIRE-BREAKING: both stations must agree (no version field on the tone-burst payload).
inline constexpr size_t kToneBurstAckWindowCapFrames = 16;

// The narrowband selective-repeat WINDOW is two bursts: a round's holes (at most a burst) plus a
// burst of new frames, so a hole rides the next burst with new data instead of leaving it a lone
// frame. With the window equal to the burst (2 x 8), one lost base frame blocks the window and the
// next round carries that frame alone (GUI, Moderate 20: 7 lone rounds, each padded with a 4.6 s
// pad frame so its descriptor rides it, 250 against 310 bps). The wideband path is built the same
// way (window 8, the burst capped by airtime). Never wider than the tone-burst ACK's 16-bit frame
// mask: a forced 1-codeword frame (ULTRA_FRAME_CW=1) makes a 16-frame burst, and two of them (32)
// would leave half the window un-ACKable; there the window is the mask, one burst.
inline constexpr size_t narrowOFDMArqWindowFrames(int cw_count) {
    return std::min(2 * narrowOFDMBurstFrames(cw_count), kToneBurstAckWindowCapFrames);
}
// Every frame size a session can run (kMinFixedFrameCodewords..kMaxFixedFrameCodewords): its
// narrowband window and burst fit the mask.
inline constexpr bool narrowOFDMWindowsFitToneAckMask() {
    for (int cw = v2::kMinFixedFrameCodewords; cw <= v2::kMaxFixedFrameCodewords; ++cw) {
        if (narrowOFDMArqWindowFrames(cw) > kToneBurstAckWindowCapFrames ||
            narrowOFDMBurstFrames(cw) > narrowOFDMArqWindowFrames(cw)) {
            return false;
        }
    }
    return true;
}
static_assert(narrowOFDMWindowsFitToneAckMask(),
              "a narrowband OFDM ARQ window must fit the tone-burst ACK's 16-bit frame mask and "
              "hold a whole burst");

// Burst group size: the encoder's declared default group_size (ModemEngine::setDataMode). No
// cross-frame interleave is applied and no partial burst is padded to it; each frame decodes on
// its own. The 16-bit SACK frame_mask allows up to 16; 6 has not been swept wider. A group
// larger than the mask width leaves trailing frames un-ACKable; keep it <= 16. The RX
// self-describes the group from the descriptor.
inline constexpr size_t kBurstGroupFrames = 6;

inline constexpr uint32_t kCarrierSenseSackCoalesceMs = 30;

// The initiator's wait for the CONNECT_ACK to one CONNECT, its retry interval: four handshake
// frame air times (handshakeControlFrameAirtimeMs) plus the carrier-sense coalescing slot. A
// monitor waits as long for a tone CONNECT_ACK to a CONNECT it heard.
inline uint32_t connectRetryIntervalMs(uint32_t control_airtime_ms) {
    const uint64_t interval_ms = 4ULL * std::max<uint32_t>(1, control_airtime_ms) +
                                 static_cast<uint64_t>(kCarrierSenseSackCoalesceMs);
    return static_cast<uint32_t>(std::min<uint64_t>(interval_ms, 0xFFFFFFFFull));
}

// Primary tone-ACK listen-before-talk decision.  Decoder RX evidence is independent
// of the carrier sense and the descriptor-derived air-end: it is the only surviving
// signal in the descriptor/header-loss case where a valid classic DATA member arms
// the delayed SACK timer but no burst geometry was published.  Keep this as a pure
// policy primitive so GUI/headless front ends can share the same three-way gate.
inline bool shouldDeferToneBurstAck(bool channel_busy,
                                    uint64_t burst_air_samples_remaining,
                                    bool recent_decoder_rx_evidence,
                                    bool inbound_group_complete) {
    return channel_busy ||
           burst_air_samples_remaining > 0 ||
           (!inbound_group_complete && recent_decoder_rx_evidence);
}

// LISTEN-BEFORE-ACK for a pending (deferred) tone ACK — shared by the GUI tick and the headless
// TNC tick. The independent inbound sensors at each poll:
//   air_arriving  the declared air-end of the group being received is still ahead;
//   channel_busy  the carrier sense (SpectralCarrierSense: a fade can take a burst under it);
//   new_inbound   for an ACK produced by a DECODE: SUBSTANTIVE decoder evidence (accepted sync,
//                 consumed descriptor, decoded codewords — never a noise false-lock attempt)
//                 NEWER than the decode that produced it. For an ACK requested by a TIMER
//                 (the anchored-burst backstop's re-confirm): any decoder evidence within
//                 kDescriptorLostReverseTxHoldMs. An ACK whose turn the decoder
//                 declared complete is causally safe and ignores both.
// Quiet on every sensor for kDeferredAckQuietPolls consecutive polls sends (one quiet sample
// races a fade null). At the deadline, decoder or geometry evidence drops the ACK: the peer is on
// the air, keying would blank our own receiver and the peer could not hear us; energy-only
// busy sends, as a mislearned CCA floor reads ambient noise as a signal.
//
// A decode-produced ACK tests for evidence NEWER than that decode, not the age of the latest
// evidence: the decode is itself evidence, so an age test would hold through every deadline and
// drop every ACK without completed-turn provenance (BUG-ASYNC-ACK-ALWAYS-DROPPED). Only evidence
// that the peer transmitted AFTER that decode says it is still on the air.
// The timer re-confirm keeps the age rule: the backstop fires about when the sender's own RTO
// resend begins (BUG-BACKSTOP-RACES-RTO), before that resend has produced any evidence, so a
// re-confirm keyed on a quiet-looking channel would land on the resend's anchor.
enum class DeferredAckAction : uint8_t { HOLD, SEND, DROP };
inline constexpr int kDeferredAckQuietPolls = 3;
// A tone ACK produced within this long of the decoder's backstop stamp came from that timer
// (the re-confirm is emitted synchronously inside the backstop callback).
inline constexpr int64_t kBackstopAckProvenanceMs = 250;
inline constexpr bool toneAckIsTimerReconfirm(int64_t now_ms, int64_t last_backstop_ms) {
    return now_ms >= last_backstop_ms && now_ms - last_backstop_ms <= kBackstopAckProvenanceMs;
}
inline constexpr bool deferredToneAckSeesNewInbound(bool inbound_group_complete,
                                                    bool timer_reconfirm,
                                                    int64_t last_substantive_ms,
                                                    int64_t armed_substantive_ms,
                                                    bool any_evidence_within_hold) {
    if (inbound_group_complete) return false;
    if (timer_reconfirm) return any_evidence_within_hold;
    return last_substantive_ms > armed_substantive_ms;
}
// quiet_polls counts consecutive polls with every sensor quiet, including this one.
inline constexpr DeferredAckAction decideDeferredToneAck(bool air_arriving, bool channel_busy,
                                                         bool new_inbound, int quiet_polls,
                                                         bool deadline_passed) {
    if (air_arriving || channel_busy || new_inbound) {
        if (!deadline_passed) return DeferredAckAction::HOLD;
        return (air_arriving || new_inbound) ? DeferredAckAction::DROP : DeferredAckAction::SEND;
    }
    return quiet_polls >= kDeferredAckQuietPolls ? DeferredAckAction::SEND
                                                 : DeferredAckAction::HOLD;
}
// Listen-before-ACK defer budget: 2.5 s, extended to cover the remaining declared airtime
// + 0.5 s, capped at 12 s.
inline constexpr uint32_t kAckCcaDeferMs = 2500;
inline uint32_t deferredToneAckBudgetMs(uint64_t burst_air_samples_remaining) {
    const uint32_t air_rem_ms = static_cast<uint32_t>(burst_air_samples_remaining / 48);  // 48 kHz
    return std::min<uint32_t>(12000, std::max(kAckCcaDeferMs, air_rem_ms + 500));
}
inline constexpr uint32_t kWideOFDMAckTimeoutFloorMs = 8000;

// Wide coherent ARQ window. With the 16-bit tone-burst SACK frame_mask, a coherent >=R2/3
// burst carries up to 16 selectively-ackable frames per key-down (fewer half-duplex
// turnarounds per delivered byte; measured +31 % mean goodput on Good@20 over window 8).
// NOTE: the burst airtime budget (connection.cpp burstAirtimeBudgetFrames) still mins the real
// burst size against the PA-duty airtime ceiling; this widens the ARQ window, not the duty cycle.
inline constexpr size_t kCoherentWideOFDMWindowFrames = kToneBurstAckWindowCapFrames;

// The wideband OFDM ARQ window: the coherent wide window at rate >= R2/3 (the rungs the ladder
// gates to clean channels), the conservative kWideOFDMWindowFrames below it (the robust low rates).
// OFDM is coherent-only (OFDMChirpWaveform falls back to QPSK on any other modulation; a forced
// differential one runs QPSK on the air, BUG-FORCED-DIFFERENTIAL-OFDM-SPLIT), so a non-coherent
// modulation gets the conservative window.
inline size_t ofdmWindowSize(Modulation mod, CodeRate rate) {
    if (ofdm_link_adaptation::isCoherentModulation(mod)) {
        const auto* descriptor = ofdmCodeRateDescriptor(rate);
        const auto* floor = ofdmCodeRateDescriptor(CodeRate::R2_3);
        if (descriptor != nullptr && floor != nullptr &&
            descriptor->code_rate >= floor->code_rate) {
            return kCoherentWideOFDMWindowFrames;
        }
    }
    return kWideOFDMWindowFrames;
}
// The tone-burst ACK's 16-bit frame_mask must address every in-flight frame, so no wideband window
// may exceed it (configureArqForCurrentDataMode applies ofdmWindowSize as it is).
static_assert(kWideOFDMWindowFrames <= kToneBurstAckWindowCapFrames &&
                  kCoherentWideOFDMWindowFrames <= kToneBurstAckWindowCapFrames,
              "a wideband OFDM ARQ window must fit the tone-burst ACK's 16-bit frame mask");

// 0: the selective-repeat ACK threshold tracks the window (selective_repeat_arq_policy).
inline uint32_t ofdmAckBatchSize() {
    return 0;
}

inline uint32_t wideOFDMSackDelayMs(Modulation mod,
                                    CodeRate rate,
                                    size_t window_size,
                                    int cw_count = v2::kDefaultFixedFrameCodewords) {
    const uint32_t burst_ms = wideOFDMBurstAirtimeMs(
        mod, rate, std::max<size_t>(1, window_size), cw_count);
    return burst_ms + kCarrierSenseSackCoalesceMs;
}

inline uint32_t wideOFDMSackTailDelayMs() {
    return kCarrierSenseSackCoalesceMs;
}

// ─── Retx trough-pacing deferral (docs/RETX_PACING_DESIGN_2026_07_03.md §1.2) ───
// f_D source for the deferral, in priority order: (1) the measured Doppler-coherence
// estimate when available (>0 — SECONDARY/approximate, fixed nominal cadence; acceptable
// because the deferral is order-of-magnitude machinery bounded by the clamps below, never
// a decode decision); (2) the ITU-R F.1487 design Doppler of the (coherence-adjusted)
// measured channel class — Good 0.1 Hz → Tc 4230 ms, Moderate 0.5 → 846 ms (no Poor class,
// INV-FADING-CLASS-001: the measured Doppler above covers a faster channel). Never a tuned ms
// constant.
inline float retxTroughDopplerHz(float doppler_hz, float fading_index,
                                 float coherence_score, bool coherence_valid) {
    if (std::isfinite(doppler_hz) && doppler_hz > 0.0f) {
        return doppler_hz;
    }
    return designDopplerForFadingIndex(
        coherenceAdjustedFadingIndex(fading_index, coherence_score, coherence_valid));
}

// Absolute engineering clamp on any trough-pacing hold: no hold may exceed ~one burst-time
// (kMaxBurstAirtimeMs-scale) regardless of estimator garbage.
inline constexpr uint32_t kRetxTroughDeferAbsCapMs = 8000;

// After a ZERO-PROGRESS resend round (no TX base advance AND no new SACK bit — the whole
// key-down failed ⇒ trough-conditioned), defer the next resend round until the channel has
// decorrelated from the state that just killed it (Clarke/Jakes A(τ)=exp(−4π²σ²τ²) ⇒
// A(τ) ≤ 0.5 at τ ≥ Tc):
//
//   T_defer(n) = clamp( frac · Tc · 2^(n−1)  −  t_since_last_tx_end,   0,  T_cycle/2 )
//
// n = consecutive zero-progress rounds (≥1); Tc = coherenceTimeMsForDoppler(f_D);
// T_cycle = 1000/f_D ms (Clarke fade-cycle period). The elapsed-listening subtraction means
// the ~18 s RTO path adds ~nothing at Good (it already out-waited Tc); the ×2 escalation
// encodes "the era is longer than one Tc"; the T_cycle/2 cap is the trough-dwell bound
// (deferring past half a fade cycle overshoots the next crest — fast channels barely defer,
// which is right: their troughs pass on their own). Pure and unit-testable across the whole
// channel family. Partial-SACK rounds must NOT be fed here (§3: a partial round proves
// usable crests within the last burst-time — resend immediately, status quo).
inline uint32_t retxTroughDeferMs(float doppler_hz, float fading_index,
                                  float coherence_score, bool coherence_valid,
                                  int zero_rounds, uint32_t elapsed_since_tx_end_ms,
                                  float tc_frac = 1.0f) {
    const float fd = retxTroughDopplerHz(doppler_hz, fading_index,
                                         coherence_score, coherence_valid);
    if (!(fd > 0.0f)) {
        return 0;
    }
    const double frac = (std::isfinite(tc_frac) && tc_frac > 0.0f)
                            ? static_cast<double>(tc_frac)
                            : 1.0;
    const double tc_ms = static_cast<double>(coherenceTimeMsForDoppler(fd));
    const double half_cycle_ms = 500.0 / static_cast<double>(fd);  // (1000/f_D)/2
    const int n = std::max(1, zero_rounds);
    const double escalation = static_cast<double>(1u << std::min(n - 1, 16));
    double defer_ms = frac * tc_ms * escalation
                      - static_cast<double>(elapsed_since_tx_end_ms);
    defer_ms = std::min(defer_ms, half_cycle_ms);
    defer_ms = std::min(defer_ms, static_cast<double>(kRetxTroughDeferAbsCapMs));
    if (!(defer_ms > 0.0)) {
        return 0;
    }
    return static_cast<uint32_t>(defer_ms + 0.5);
}

inline uint32_t computeWideOFDMAckTimeoutMs(Modulation mod,
                                            CodeRate rate,
                                            size_t window_size,
                                            uint32_t sack_delay_ms,
                                            int cw_count = v2::kDefaultFixedFrameCodewords) {
    const int sanitized_cw_count = v2::sanitizeFixedFrameCodewords(cw_count);
    const OFDMFrameTiming timing = wideOFDMFrameTiming(mod, rate, sanitized_cw_count);

    const size_t window_frames = std::max<size_t>(1, window_size);
    const uint32_t tx_burst_ms = wideOFDMBurstAirtimeMs(
        mod, rate, window_frames, sanitized_cw_count);
    const uint32_t physical_sack_hold_ms = std::max<uint32_t>(
        sack_delay_ms,
        wideOFDMSackDelayMs(mod, rate, window_frames, sanitized_cw_count));
    const uint32_t ack_path_ms = timing.ack_ms + physical_sack_hold_ms;

    constexpr uint32_t audio_chain_rtt_margin_ms = 700;
    const uint32_t decode_jitter_margin_ms = std::max<uint32_t>(700, timing.data_ms / 2)
                                             + audio_chain_rtt_margin_ms;

    // tx_burst_ms spans the actual multi-frame OFDM burst, including the full
    // chirp anchor on the first frame. The SACK path must also include that
    // receiver holdoff because a half-duplex peer cannot ACK until the burst
    // has physically cleared.
    const uint32_t timeout_ms = tx_burst_ms + ack_path_ms + decode_jitter_margin_ms;

    return std::max<uint32_t>(timeout_ms, kWideOFDMAckTimeoutFloorMs);
}

// Burst-transport (unified SR-ARQ) ACK timeout: the deadline the sender waits for the prompt
// tone-burst group-ACK before resending the WHOLE burst. A half-duplex peer cannot ACK until it
// has (1) physically received the multi-frame burst (real-time airtime), (2) held off for its
// deliberate SACK-coalesce delay, (3) decoded, then (4) keyed up to return the 1-CW tone-burst.
// EVERY term is mod/rate/cw-derived, so the deadline is correct for the whole modulation family
// by construction (QPSK..16QAM, R1/4..R3/4, any cw/frame-count).
// Conservative by design: an over-long deadline only delays a genuinely-lost ACK's resend
// slightly; an under-long one fires before the receiver's ACK can arrive and triggers a spurious
// whole-burst resend (far worse).
//
// Finish the unified DATA-round timeout from exact physical geometry. This is shared
// by the homogeneous fixed-frame policy below and Connection's per-frame (heterogeneous
// CW) wire inspection, so both retain the same receiver, decode, ACK and turnaround
// margins. remaining_data_ms is the data airtime after the first frame; the receiver's
// group-timeout envelope is half that remainder plus 3 seconds. Multi-frame encoder
// reliability mode can add a second full group-start anchor beyond the descriptor's
// anchor, supplied as reliability_extra_anchor_ms. A singleton already uses encodeFrame()
// and has no second group-start preamble, so its reserve is zero.
inline uint32_t unifiedBurstAckTimeoutFromPhysicalGeometryMs(
        uint32_t burst_ms,
        uint32_t remaining_data_ms,
        uint32_t max_data_frame_ms,
        Modulation control_mod,
        uint32_t reliability_extra_anchor_ms) {
    const OFDMFrameTiming control_timing =
        wideOFDMFrameTiming(control_mod, CodeRate::R1_4);
    const uint32_t rx_response_ms = remaining_data_ms / 2u + 3000u;
    const uint32_t decode_margin_ms =
        std::max<uint32_t>(700, max_data_frame_ms / 2u) + 700u;
    const uint32_t ack_return_ms = control_timing.ack_ms;
    constexpr uint32_t kRoundTripSlackMs = 1500;
    const uint64_t total = static_cast<uint64_t>(burst_ms) + rx_response_ms +
                           decode_margin_ms + ack_return_ms +
                           kRoundTripSlackMs + reliability_extra_anchor_ms;
    return static_cast<uint32_t>(std::min<uint64_t>(total, 0xFFFFFFFFull));
}

inline uint32_t unifiedBurstAckTimeoutMs(Modulation data_mod,
                                         CodeRate data_rate,
                                         int cw_count,
                                         size_t burst_frames,
                                         Modulation control_mod,
                                         uint32_t configured_sack_delay_ms) {
    const int sanitized_cw = v2::sanitizeFixedFrameCodewords(cw_count);
    const size_t frames = std::max<size_t>(1, burst_frames);
    const uint64_t frame_samples = wideOFDMWireFrameSamplesForCodewords(
        data_mod, data_rate, sanitized_cw);
    // (1) exact default StreamingEncoder output plus ModemEngine's configured
    // lead/tail samples. This includes the descriptor control frame for N>1.
    const uint64_t waveform_samples = wideOFDMWireBurstSamples(
        data_mod, data_rate, frames, sanitized_cw,
        /*force_full_group_start=*/false, control_mod);
    const uint32_t burst_ms =
        postProcessedTxDurationFromSamplesMs(waveform_samples);
    // (2) receiver response envelope (BUG-ACK-TIMEOUT-DOUBLECOUNT). On the burst
    // path the CLEAN-path group-end->SACK hold is ~0 ms (rig-measured 0-1 ms over
    // 124 groups); the worst-case delayed response is the receiver's group-timeout
    // fast-NACK, whose airtime-derived budget (accumulateBurstFrames: remaining
    // x1.5 + 3000 ms from first-frame decode) lands at most 0.5 x remaining-airtime
    // + 3000 ms after burst end. Using the SAME formula family keeps sender deadline
    // and receiver timer coherent by construction across every mod/rate/cw/z.
    // configured_sack_delay_ms is deliberately NOT consumed (it carries the
    // sender-side window-hold arming, which the burst-path receiver does not
    // apply); the parameter stays for call-site stability.
    (void)configured_sack_delay_ms;
    const uint64_t remaining_data_samples =
        static_cast<uint64_t>(frames - 1) * frame_samples;
    return unifiedBurstAckTimeoutFromPhysicalGeometryMs(
        burst_ms,
        sampleDurationCeilMs(remaining_data_samples),
        sampleDurationCeilMs(frame_samples), control_mod,
        frames > 1 ? kWideOFDMFullAnchorExtraMs : 0u);
}

// The most frames a receiver's burst continuation decodes (StreamingDecoder::
// MC_DPSK_MAX_BURST_FRAMES must not be smaller).
inline constexpr size_t kMCDPSKMaxBurstFrames = 8;

// The most frames an MC-DPSK burst carries when the key-down target allows more (the rig cap
// below; the receiver sizes its burst continuation with the same function). The DQPSK window-5
// spiral behind the cap (clean decodes, ACK late) matches BUG-MCDPSK-ACK-DROPPED (fixed), so the
// cap may outlive its cause - raising it needs a GUI A/B.
inline constexpr size_t kMcDpskMaxWindow = 3;

inline size_t mcDpskWindowSizeForTiming(const MCDPSKFrameTiming& timing) {
    if (timing.data_ms == 0 || timing.data_only_ms == 0) return 1;

    // The window must be sized so the FULL half-duplex ACK round-trip fits under the
    // ACK RTO with margin — TX burst + the receiver's SERIAL decode of that burst + SACK
    // hold + ACK airtime. Sizing by the 19 s TX burst alone is blind to the decode+ACK
    // half: DQPSK's shorter frames would grow the window to 5, whose round-trip
    // intermittently exceeds the RTO -> blind whole-window resend -> spiral (rig MPG@9:
    // window 5 delivered 1/3 with clean decodes; window 3 delivered 3/3 at ~2x DBPSK
    // goodput). So cap at the round-trip-safe, rig-validated 3.
    constexpr uint32_t kTargetContinuousBurstMs = 19000;
    const size_t max_window = kMcDpskMaxWindow;
    size_t selected = 1;
    for (size_t candidate = 2; candidate <= max_window; ++candidate) {
        if (mcDpskBurstAirtimeMs(timing, candidate) > kTargetContinuousBurstMs) {
            break;
        }
        selected = candidate;
    }
    // Diagnostic override (ULTRA_MCDPSK_WINDOW_CAP=N): further cap the window for A/B
    // round-trip measurement per rung; unset = no-op.
    if (const char* cap = std::getenv("ULTRA_MCDPSK_WINDOW_CAP")) {
        const long v = std::strtol(cap, nullptr, 10);
        if (v >= 1) selected = std::min<size_t>(selected, static_cast<size_t>(v));
    }
    return selected;
}

inline size_t mcDpskWindowSizeForTiming(uint32_t data_frame_ms) {
    if (data_frame_ms == 0) return 1;

    // Round-trip-safe cap of 3 (see the MCDPSKFrameTiming overload above for the
    // rig-validated rationale). This coarse overload is not on the production window path
    // (connection.cpp uses the timing overload); kept consistent to avoid a stale bound.
    constexpr uint32_t kTargetBurstMs = 19000;
    const size_t by_burst = std::max<size_t>(1, kTargetBurstMs / data_frame_ms);
    return std::clamp<size_t>(by_burst, 1, kMcDpskMaxWindow);
}

// Sender ACK RTO for an MC-DPSK selective-repeat window burst. It MUST exceed the real
// half-duplex ACK round-trip, else the sender blind-resends the whole window before the
// legitimate ACK lands -> doubled airtime -> the FINAL file chunk is never reached in a
// bounded session -> the transfer never finalizes (BUG-MCDPSK-FILE-COMPLETION), and on a
// hole the resend collides with the receiver's SACK (BUG-MCDPSK-ACK-COLLISION).
//
// The physical round-trip on MC-DPSK's long (~5.4 s) frames has FOUR terms:
//   (1) tx_burst  = window * data_ms         sender transmits the whole window
//   (2) rx_decode ~= window * data_ms         receiver SERIALLY decodes it before it can
//                                             build the SACK (streaming decoder / RXQ
//                                             backlog — each frame ~= one data_ms; the
//                                             dominant term, measured ~16 s on the rig)
//   (3) receiver_sack_hold_ms                 the tone-burst partial-SACK coalesce hold the
//                                             receiver actually applies (must be the SAME
//                                             value passed to setToneBurstPartialSackDelayMs)
//   (4) ack_ms                                ACK airtime (one ACK: no mode repeats one)
// plus a small T/R turnaround margin. Measured rig RTT (DBPSK R1/4, w=3) ~= 37.9 s; this
// budgets ~43.5 s. The lower clamp is lifted to the physical RTT so it can never truncate
// the round-trip and re-introduce the self-collision (mirrors the narrow-OFDM physical
// floor).
inline uint32_t computeMCDPSKAckTimeoutMs(const MCDPSKFrameTiming& timing,
                                          size_t window_size,
                                          uint32_t receiver_sack_hold_ms) {
    const uint32_t tx_burst_ms  = static_cast<uint32_t>(window_size) * timing.data_ms;
    const uint32_t rx_decode_ms = static_cast<uint32_t>(window_size) * timing.data_ms;
    const uint32_t ack_path_ms  = timing.ack_ms + receiver_sack_hold_ms;
    constexpr uint32_t kTurnaroundMarginMs = 3000;

    const uint32_t physical_rtt_ms = tx_burst_ms + rx_decode_ms + ack_path_ms;
    const uint32_t timeout_ms = physical_rtt_ms + kTurnaroundMarginMs;
    // Never clamp below the physical RTT (else the sender self-collides with blind resends).
    return std::clamp(timeout_ms,
                      std::max<uint32_t>(18000u, physical_rtt_ms),
                      std::max<uint32_t>(72000u, physical_rtt_ms));
}

// Connected MC-DPSK DATA frames are one turbo codeword with a 4-byte header
// (protocol/mcdpsk_frame.hpp) — 52 payload bytes in 3 codewords instead of 37, and a fixed frame
// length, so a receiver keeps decoding a burst past a failed frame.

// The receiver's hold before a hole-bearing MC-DPSK SACK: one frame airtime plus a T/R/decode margin
// so it lands after a trailing failed frame of the same window burst (BUG-MCDPSK-ACK-COLLISION),
// floored at the 1500 ms OFDM default. Fed to the receiver and to the sender's timeout alike.
inline uint32_t mcDpskPartialSackHoldMs(const MCDPSKFrameTiming& timing) {
    return std::max<uint32_t>(1500u, timing.data_ms + 1000u);
}

// Receiver tone-burst partial-SACK coalesce hold, applied UNCONDITIONALLY for every mode that
// returns a tone-burst ack (selective_repeat_arq.cpp, kToneBurstPartialSackDelayMs). The narrow
// peer withholds its SACK this long before keying up, so the sender's deadline must budget it.
inline constexpr uint32_t kToneBurstReceiverSackHoldMs = 1500;

// An anchored no-group timeout proves that the normal descriptor/group callback
// was lost, not that zero payload frames decoded. Classic fallback DATA is exact
// positive delivery evidence; without descriptor geometry its k/M is unknown, so
// withhold the selector observation while still allowing a cumulative async SACK.
inline constexpr bool shouldGradeAnchoredBackstopAsCrater(bool payload_seen) {
    return !payload_seen;
}

// A one-frame round after a silent one carries a descriptor (BUG-LATENT-CRATER-ONE-RUNG). A
// descriptor-less singleton that fails to decode leaves the receiver nothing to grade: no descriptor
// says a group was there, and the anchored-burst backstop (14.6 s after the anchor) is later than
// the singleton's resend (~8.7 s), so it is withheld (BUG-BACKSTOP-RACES-RTO). The sender, holding
// the rung on silence (escapeHasPeerEvidence: "the peer still hears the rung-independent descriptor
// and answers"), would repeat the frame it cannot get through until the follow's 60 s patience. With
// the addressed-away pad frame the round becomes a two-frame group: the descriptor decodes on the
// control profile well below any data rung, the receiver grades the crater and commands its rung,
// and a rung switch can ride the next descriptor. Only after a silent round (a lost ACK on a clean
// link costs one pad frame per lost ACK), and not at the bottom coherent rung, where silence is the
// down-crossing's evidence and an empty group's ACK would hold it off. A link with no down-crossing
// (500 Hz: the waveform follow is wideband-only) pads at the bottom rung too.
inline constexpr bool silentSingletonCarriesDescriptor(bool ofdm_burst_transport,
                                                       std::size_t physical_frames,
                                                       uint8_t rung_idx,
                                                       int rto_rounds_since_peer_ack,
                                                       bool silence_is_crossing_evidence = true) {
    return ofdm_burst_transport && physical_frames == 1 &&
           rto_rounds_since_peer_ack >= 1 &&
           (rung_idx > kRungIdxQpskR14 ||
            (!silence_is_crossing_evidence && rung_idx == kRungIdxQpskR14)) &&
           rung_idx < kRungIdxCount;
}

// A one-frame burst carries no descriptor (the encoder emits BURST_HEADER only for a group), so a
// rung switch the peer has not yet confirmed cannot ride it: the peer decodes the lone frame at its
// old rung, fails, and the resend is again one frame - forever (GUI, 500 Hz, Good 15:
// 16QAM R2/3 -> 8PSK R2/3 with three of the window's four frames acknowledged; same R2/3 payload,
// so no regrid added frames; nothing delivered for 14 minutes). The singleton is padded to two
// frames until an ACK confirms the new rung. Every OFDM burst transport, wideband and 500 Hz.
inline constexpr bool unconfirmedRungSingletonCarriesDescriptor(bool ofdm_burst_transport,
                                                                std::size_t physical_frames,
                                                                bool rung_switch_unconfirmed) {
    return ofdm_burst_transport && physical_frames == 1 && rung_switch_unconfirmed;
}

inline uint32_t computeNarrowOFDMAckTimeoutMs(
        Modulation mod,
        CodeRate rate,
        int cw_count = v2::kDefaultFixedFrameCodewords,
        size_t window_size = 1,
        uint32_t configured_sack_delay_ms = kToneBurstReceiverSackHoldMs) {
    const OFDMFrameTiming timing = narrowOFDMFrameTiming(mod, rate, cw_count);
    // For window>1 selective-repeat, we hold the ARQ window full during
    // the burst, so the ACK timeout has to cover the full TX burst plus
    // ACK turnaround plus a generous decode margin. Without this scale
    // the timer fires while later frames are still on the wire.
    // The burst is the chirp anchor, the descriptor (a control frame) and the window's frames;
    // leaving out the anchor and descriptor puts a QPSK R1/4 burst's ACK after the monitor
    // window closes.
    const uint32_t tx_burst_ms =
        kNarrowOFDMFullAnchorExtraMs + timing.ack_ms +
        timing.data_ms * static_cast<uint32_t>(std::max<size_t>(1, window_size));
    // Budget the receiver's tone-burst SACK-coalesce hold (without it narrow QPSK/8PSK/QAM16
    // at window=3 fall 0.3-1.5 s short and resend prematurely). Match the larger of the
    // configured delay and the physical tone-burst hold so sender and receiver agree across
    // every narrow mod/rate.
    const uint32_t physical_sack_hold_ms =
        std::max<uint32_t>(configured_sack_delay_ms, kToneBurstReceiverSackHoldMs);
    const uint32_t timeout_ms = tx_burst_ms + 2 * timing.ack_ms + 120 +
                                std::max<uint32_t>(700, timing.data_ms / 2) +
                                physical_sack_hold_ms;
    // The cap only bounds the NON-physical extras (decode-jitter slop). It must NEVER fall below
    // the physical minimum the peer needs to ACK — burst airtime + ack turnaround + receiver SACK
    // hold — else the clamp re-introduces the premature-timeout bug for large narrow frames.
    const uint32_t physical_floor_ms =
        tx_burst_ms + 2 * timing.ack_ms + physical_sack_hold_ms;
    const uint32_t upper = std::max<uint32_t>(
        physical_floor_ms,
        14000u + physical_sack_hold_ms +
            8000u * static_cast<uint32_t>(std::max<size_t>(1, window_size) - 1));
    return std::clamp(timeout_ms, 4500u, upper);
}

}  // namespace connection_policy
}  // namespace protocol
}  // namespace ultra
