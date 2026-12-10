#pragma once

// connection_policy_rungs.hpp - MC-DPSK rungs and rate control, rung words, 500 Hz rung commands.

#include "connection_policy_arq.hpp"
#include "connection_policy_timing.hpp"
#include "waveform_selection.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace ultra {
namespace protocol {
namespace connection_policy {

// ═══════════ MC-DPSK rate change during a session (INV-MCDPSK-RATE-001) ═══════════
// The RECEIVER commands the constellation in each tone ACK and the sender changes it between
// bursts, so a wrong connect-time pick recovers and an improving link can climb.
//
// The rungs share sps, code rate (R1/4) and codewords per frame, so a change is a pure
// constellation change: frames already cut stay valid (MC-DPSK frames are variable-length, the
// codeword count rides in each frame's header) and the ARQ geometry is untouched. Slowest first.

// 16-FSK is the bottom rung: one tone of 16 per symbol time (4 bits, half DBPSK's 8 on
// the 8-carrier profile), noncoherent and constant envelope, so on a peak-limited transmitter it
// decodes ~4 dB below DBPSK at the same code rate (tools/lowsnr_floor: 16-FSK R1/4 10/10 at the gate's
// -10 dB AWGN, DBPSK R1/4 0/10 at -10 and 3/10 at -8). Same sps, code rate, codewords per frame.
//
// 16-FSK-F (MFSK16_FAST) is the middle rung: the same 16-FSK PHY with
// compact DATA frames half as long (the session's information block at turbo rate ~1/2), so DBPSK's
// rate (2 information bits per symbol time) at 16-FSK's constant envelope. tools/lowsnr_floor
// (production encoder/decoder, peak-limited TX, 7.3 Hz, 20 trials; 16-FSK R1/2 = the same rate):
//             AWGN -12  -10  -8  -6  -4     ITU Good -10  -8  -6  -4  -2   0
//   DBPSK R1/4      0    0   4  20  20                0   4   2   9  13  16
//   16-FSK R1/2     0   20  20  20  20                6   7  14  16  18  20
//   16-FSK R1/4     8   20  20  20  20               10  11  15  19  19  20
//   DQPSK R1/4      0    0   0   0   1                0   0   1   1   3  11  (AWGN -2: 16, 0: 20)
// DBPSK never beats 16-FSK at its rate on a peak-limited transmitter; it stays the control profile
// (handshake frames, INV-MCDPSK-HANDSHAKE-001), not a data rung.
// The rungs and their margins below are held in the rung catalog (rung_catalog.hpp, rung::kMcDpsk).
inline constexpr Modulation kMcDpskRungModulations[] = {rung::kMcDpsk[0].mod, rung::kMcDpsk[1].mod,
                                                         rung::kMcDpsk[2].mod};
static_assert(static_cast<int>(sizeof(kMcDpskRungModulations) / sizeof(kMcDpskRungModulations[0])) == rung::kMcDpskCount,
              "one MC-DPSK rung per catalog record");
// Up-step margins (dB), indexed by the LOWER rung: how much more noise the lower rung's frame must
// survive for the upper rung to decode on this channel. The test is one decode of the lower rung's
// frame with that much more noise (StreamingDecoder::mcDpskUpperRungMarginTest), which passes about
// half the time at the lower rung's 50 % point, so the margin is the gap from the lower rung's 50 %
// point to the point where the upper one decodes well enough to pay for its losses:
//   16-FSK -> 16-FSK-F (2x the rate: pays from ~50 %): 50 %-to-50 % gap ~1.5 dB AWGN / ~2.5 dB Good
//     (table above) -> 3 dB.
//   16-FSK-F -> DQPSK: on the GUI gate (production frames, peak-limited TX) 16-FSK-F decodes every
//     frame down to -10 dB (its 50 % point ~-12.5) and DQPSK is clean only from ~0 dB: at a true
//     -2 dB a DQPSK probe decodes 2 of 3 frames, and the lost last frame leaves no end-of-turn ACK,
//     so the sender waits out its timeout. Smaller margins (9-10 dB) probe DQPSK at -2 dB and
//     run slower; the gap from -12.5 to ~-1.5 is 11 dB. tools/lowsnr_floor (LOW_COMPACT) reads the
//     same rungs ~1.5-2 dB apart from the GUI scale (no TX chain), so the GUI gap decides.
// A DPSK constellation step (DBPSK -> DQPSK) uses 6.02 dB: the phase decision distance halves.
inline constexpr float kMcDpskUpMarginDb[] = {rung::kMcDpsk[0].up_margin_db, rung::kMcDpsk[1].up_margin_db};
inline float mcDpskUpMarginDbFor(Modulation lower) {
    if (lower == Modulation::MFSK16) return kMcDpskUpMarginDb[0];
    if (lower == Modulation::MFSK16_FAST) return kMcDpskUpMarginDb[1];
    return rung::kDpskConstellationStepDb;  // a DPSK constellation step (DBPSK -> DQPSK)
}
inline constexpr int kMcDpskRungCount =
    static_cast<int>(sizeof(kMcDpskRungModulations) / sizeof(kMcDpskRungModulations[0]));

inline int mcDpskRungIndexFor(Modulation mod) {
    for (int i = 0; i < kMcDpskRungCount; ++i) {
        if (kMcDpskRungModulations[i] == mod) return i;
    }
    return -1;
}

// The command rides the tone ACK's 5-bit rung word [rate_hint(3) | rung_cmd(2)], which names one
// rung of the SESSION ladder whatever the waveform (waveform follow, INV-FOLLOW-001):
//   0        no command
//   1..12    the canonical wideband OFDM rungs (kRungIdx*, waveform_selection.hpp), bit 4 being
//            the OFDM startup-probe flag
//   13..15   MC-DPSK 16-FSK, 16-FSK-F, DQPSK (kMcDpskRungModulations) at the session's MC-DPSK
//            geometry
// So an MC-DPSK session reads an OFDM value as an up-crossing and an OFDM session reads an MC-DPSK
// value as a down-crossing (waveform follow); a constellation change stays within 13..15.
inline constexpr uint8_t kSessionRungWordMcDpskBase = rung::kMcDpskWordBase;
static_assert(kSessionRungWordMcDpskBase >= kRungIdxCount &&
                  kSessionRungWordMcDpskBase + kMcDpskRungCount - 1 <= kRungAuthorityIndexMask,
              "MC-DPSK rung words sit above the OFDM rungs, inside the 4-bit index");
inline uint8_t encodeMcDpskRungCommand(int rung) {
    return (rung >= 0 && rung < kMcDpskRungCount)
               ? static_cast<uint8_t>(kSessionRungWordMcDpskBase + rung)
               : 0;
}
inline int decodeMcDpskRungCommand(uint8_t word) {
    const int value = word & 0x1F;
    const int base = kSessionRungWordMcDpskBase;
    return (value >= base && value < base + kMcDpskRungCount) ? value - base : -1;
}
// The OFDM rung (kRungIdx*) a session rung word names, or kRungIdxNone. The startup-probe flag
// (bit 4) is not part of the rung.
inline uint8_t decodeOfdmRungCommand(uint8_t word) {
    const uint8_t index = word & kRungAuthorityIndexMask;
    return (index > kRungIdxNone && index < kRungIdxCount) ? index : kRungIdxNone;
}

// NARROWBAND RATE ADAPTATION (BUG-NARROW-NO-ADAPT, Connection::ofdmRateLadderActive). An OFDM_NARROW
// session runs the wideband receiver authority: the receiver measures every frame (EVM and outcomes),
// commands a rung in its tone ACK, and the sender commits it in the next burst's descriptor. The
// connect-time ladder is capped at 8PSK R2/3 for Moderate fading, while AWGN / ITU Good hold 16QAM
// R3/4 from ~9 dB and 32QAM R2/3 from ~12-14 dB in 500 Hz (measure_ack_fer, kNarrowCoherentLadder).
// CLIMB-ONLY (flatFadingRungCommand) under narrowRungCap: against the fixed connect rung (GUI, 6 KB,
// 500 Hz IF filter, 13 cases) it leaves every fading session that starts on 8PSK R2/3 unchanged
// (7 cases: 2650 against 2660 bps) and lifts low connect picks on AWGN (10 dB 90 -> 290, 15 dB
// 300 -> 430; BUG-NARROW-CONNECT-PICK-SCATTER). With demotions free it loses on fading (Moderate 20
// -32 %: a lower 500 Hz rung loses as many frames).
//
// The highest rung a narrowband session's receiver commands (narrowRungCap below). The latent/EVM
// thresholds are wideband measurements; on 2048/21 the fading ceiling is 8PSK R2/3, the narrowband
// ladder's top.
// CLIMB-ONLY on a flat-fading (500 Hz) link. The receiver's command may go below
// the incumbent rung only when the incumbent is DEAD (the EVM window, two groups in it, predicts it
// under LatentRateController::kDeadProb). Measured on the GUI gate (500 Hz IF filter): a lower rung
// buys no robustness there - Moderate 20 sent 42 frames for the same file on 8PSK R2/3 and on QPSK
// R3/4 (~28 % lost either way), the QPSK frames 1.5x longer: 340 against 230 bps; Moderate 15 -16 %,
// Good 20 -7 %, Good 10 -11 % - while a rung below its waterfall (a dead one) still has to go. Climbs
// rest on the decoded frames' own EVM (calibrated on 500 Hz frames within ~0.2 dB of the wideband
// thresholds) and rescue a low connect pick (AWGN: QPSK R1/2 -> 8PSK R2/3, +104 %).
inline uint8_t flatFadingRungCommand(uint8_t incumbent, uint8_t command, bool incumbent_dead) {
    if (command == kRungIdxNone || incumbent == kRungIdxNone || command >= incumbent) {
        return command;
    }
    return incumbent_dead ? command : incumbent;
}
// The highest rung a 500 Hz receiver commands: 8PSK R2/3 on a channel that fades (climbing above it
// loses 9-41 % on ITU Good: one group's EVM certifies 16QAM R3/4 and the next fades fail it), the
// whole ladder on a channel that HOLDS STILL (EvmRateSelector::steadyChannel, the climb above 8PSK
// R2/3 is worth +26-37 % on AWGN).
inline uint8_t narrowRungCap(bool steady_channel = false) {
    return steady_channel ? kRungIdxQam64R34 : kRungIdxQam8R23;
}
// WITHIN-FRAME steadiness: a frame's EVM is an average over its 4.6 s; ITU Moderate fades
// at 0.5 Hz, several fades inside one frame, so frame-average EVMs can hold within the across-frame bound
// while errors cluster in the fades (GUI 500 Hz Moderate 20 with the robust Wiener prior: frame EVMs
// 11.3-12.9 dB read "steady"; without this test the link climbs to 16QAM R2/3 and takes two ACK
// timeouts). A dense rung's margin over the rung
// below is about half a ladder step, ~1 dB: a within-frame dip deeper than that puts part of the frame
// under the rung's threshold. The frame's pilot |H| temporal CV (noise-corrected) of a 1 dB amplitude
// dip is 1 - 10^(-1/20) = 0.109. Measured (measure_ack_fer, 500 Hz 8PSK cw8): AWGN 12/20/25 dB max
// 0.000/0.062/0.003; ITU Good 20 dB median 0.22 (min 0.10), Good 12 median 0.29; Moderate 20 median
// 0.43 (min 0.32). An unmeasured frame (< 0) proves nothing.
inline constexpr float kSteadyMaxWithinFrameDipDb = 1.0f;
inline float steadyMaxTemporalCv() { return 1.0f - std::pow(10.0f, -kSteadyMaxWithinFrameDipDb / 20.0f); }
static_assert(kSteadyMaxWithinFrameDipDb == 1.0f,
              "the measured temporal CVs above are for a 1 dB dip: re-measure before changing it");
inline bool withinFrameSteady(float group_max_temporal_cv) {
    return group_max_temporal_cv >= 0.0f && group_max_temporal_cv <= steadyMaxTemporalCv();
}
// The steadiness bound for one frame's EVM SNR: kSteadyEvmSigmas x the estimate's own spread,
// 4.34 / sqrt(cells) dB (relative power error 1/sqrt(N) of an N-cell estimate). 5 sigmas: ~0.5 dB at the
// 1728 cells of a 500 Hz 8PSK frame, against 0.09-0.17 dB measured on AWGN and 1.0-2.8 dB on fading.
inline constexpr float kSteadyEvmSigmas = 5.0f;
inline float steadyEvmSpreadBoundDb(Modulation mod, int cw_count) {
    const float bits = static_cast<float>(std::max<uint32_t>(1, getBitsPerSymbol(mod)));
    const float cells = static_cast<float>(std::max(1, cw_count)) * 648.0f / bits;
    return kSteadyEvmSigmas * 4.343f / std::sqrt(cells);
}

// The receiver's decision. Evidence is what the receiver itself saw, when it sees it:
//   a LOSS  reported by the decoder for a frame it could not decode, with the constellation the
//           burst was at (-1 when even the first frame failed at every constellation), or an
//           ACK that is not a clean end of turn;
//   a CLEAN burst: its last frame arrived (the synchronous end-of-turn ACK) and the receive
//           window has no hole; rung = the constellation its frames decoded at.
// The receiver decodes several seconds behind the air and the sender queues bursts back to back,
// so a burst often predates the command it is judged against. Evidence only moves the command when
// it is AT the commanded rung: a burst at another rung is neutral.
// DOWN on any loss above the bottom rung. Break-even: a constellation step doubles the rate, so
// the upper rung pays only while it loses under ~half of each burst; and in MC-DPSK a failed
// frame also loses every frame after it in the burst (the next frame's start is only known from
// the failed frame's header), so one failure costs 62 % of a 4-frame burst on average.
// UP by probing: after a run of clean bursts at the commanded rung, command the next one. The
// first run is as long as a failed probe costs (mcDpskFirstProbeAfterCleanBursts: the upper rung's
// window burst plus its retransmission timeout, in units of the lower rung's clean cycle), so the
// time spent probing never exceeds the time spent gathering evidence. A probe that fails doubles
// the run (capped at 8x the first); a probe whose first burst arrives clean resets it. A probe that
// never decodes at all is caught twice over: the decoder reports the lost first frame, and the
// sender's own timeout fallback drops it a rung.
class McDpskRateController {
public:
    static constexpr int kMinFirstProbeAfterCleanBursts = 2;  // one clean burst is no trend
    static constexpr int kMaxBackoffFactor = 8;

    void reset(int rung, int first_probe_after = kMinFirstProbeAfterCleanBursts) {
        command_ = std::clamp(rung, 0, kMcDpskRungCount - 1);
        clean_streak_ = 0;
        first_probe_after_ = std::max(kMinFirstProbeAfterCleanBursts, first_probe_after);
        probe_after_ = first_probe_after_;
        probe_target_ = -1;
    }
    int firstProbeAfterCleanBursts() const { return first_probe_after_; }
    int command() const { return command_; }
    int probeAfterCleanBursts() const { return probe_after_; }

    // Returns true when the command changed. upper_margin: this burst's evidence that the next rung
    // would decode (the receiver's 4x-noise re-decode of its first frame); a clean burst without it
    // does not count toward a probe. Callers with no such test pass true.
    // lowest_allowed: a loss never steps below this rung. The receiver passes the rung its readings
    // name (Connection: 16-FSK only when the spell's readings pick it), so a fade on a channel that
    // carries the upper rung - an irreducible loss - holds that rung instead of dropping and
    // climbing back two or more clean bursts later (a down/up cycle about once a minute on ITU Good
    // 0-3 dB). The streak still resets: a lossy burst is no evidence for an up-step.
    bool observe(int rung, bool clean, bool upper_margin = true, int lowest_allowed = 0) {
        const int before = command_;
        const int at = (rung >= 0) ? rung : command_;
        if (!clean && at == command_ && at <= lowest_allowed) {
            clean_streak_ = 0;
            return false;
        }
        if (!clean) {
            clean_streak_ = 0;
            if (at > 0 && at == command_) {
                command_ = at - 1;
                backOff();
            }
            return command_ != before;
        }
        if (at != command_) {
            return command_ != before;  // the sender has not followed yet: no streak
        }
        if (at == probe_target_) {
            probe_target_ = -1;
            probe_after_ = first_probe_after_;
        }
        if (!upper_margin) {
            clean_streak_ = 0;  // clean, but the next rung would not decode here
            return command_ != before;
        }
        if (++clean_streak_ >= probe_after_ && command_ + 1 < kMcDpskRungCount) {
            command_ += 1;
            probe_target_ = command_;
            clean_streak_ = 0;
        }
        return command_ != before;
    }

private:
    void backOff() {
        clean_streak_ = 0;
        probe_target_ = -1;
        probe_after_ = std::min(probe_after_ * 2, first_probe_after_ * kMaxBackoffFactor);
    }

    int command_ = 0;
    int clean_streak_ = 0;
    int first_probe_after_ = kMinFirstProbeAfterCleanBursts;
    int probe_after_ = kMinFirstProbeAfterCleanBursts;
    int probe_target_ = -1;
};

// The rung below `mod` (itself at the bottom): what a sender may drop to unannounced (its
// retransmission timeout goes one rung down), so what a receiver configured at `mod` must be able to
// demodulate a burst's first frame at.
inline Modulation mcDpskRungBelow(Modulation mod) {
    int rung = -1;
    for (int i = 0; i < static_cast<int>(sizeof(kMcDpskRungModulations) /
                                         sizeof(kMcDpskRungModulations[0])); ++i) {
        if (kMcDpskRungModulations[i] == mod) rung = i;
    }
    if (rung > 0) return kMcDpskRungModulations[rung - 1];
    if (rung == 0) return mod;
    // Not a session rung: DBPSK (the control profile) sits at 16-FSK-F's rate, so below it is
    // 16-FSK; a higher DPSK constellation drops to the middle rung.
    return mod == Modulation::DBPSK ? Modulation::MFSK16 : Modulation::MFSK16_FAST;
}

// Where a control frame's step down goes (link_control_plan R5 close retry, R8 TURN_REQUEST retry,
// R9 first request): the next rung down whose CONTROL frame is a different PHY, or `mod` when none
// is. 16-FSK-F is 16-FSK with half-length compact DATA frames; its control frames are 16-FSK's, so a
// step from it to 16-FSK makes the request no more robust and only moves the data that follows to a
// frame length the peer was not told about (BUG-MCDPSK-CONTROL-STEP-SAME-PHY).
inline Modulation mcDpskControlRungBelow(Modulation mod) {
    const Modulation below = mcDpskRungBelow(mod);
    return isMfskModulation(below) && isMfskModulation(mod) ? mod : below;
}

// Frames in an MC-DPSK up-step probe: the lower rung's window when the upper rung's is larger,
// so a failed probe costs no more airtime than a burst at the rung it leaves (the sender caps its
// bursts until the rung is confirmed, Connection::mcdpsk_probe_cap_active_). Equal to both
// windows at the default cap of 3.
inline size_t mcDpskProbeBurstFrames(const MCDPSKFrameTiming& lower,
                                     const MCDPSKFrameTiming& upper) {
    return std::min(mcDpskWindowSizeForTiming(lower), mcDpskWindowSizeForTiming(upper));
}

// MC-DPSK rate change: the clean run a probe from `lower_rung` must follow. A failed probe costs
// the upper rung's window burst plus its retransmission timeout (the sender hears nothing back and
// falls back only then); a clean cycle at the lower rung is its window burst plus the ACK. The run
// is the first divided by the second, so probing never spends more airtime than the evidence took.
inline int mcDpskFirstProbeAfterCleanBursts(int lower_rung, int num_carriers,
                                            int samples_per_symbol, int cw_count) {
    if (lower_rung < 0 || lower_rung + 1 >= kMcDpskRungCount) {
        return McDpskRateController::kMinFirstProbeAfterCleanBursts;
    }
    const auto lo = mcDpskFrameTiming(kMcDpskRungModulations[lower_rung], num_carriers,
                                      samples_per_symbol, cw_count);
    const auto hi = mcDpskFrameTiming(kMcDpskRungModulations[lower_rung + 1], num_carriers,
                                      samples_per_symbol, cw_count);
    const uint64_t w_lo = mcDpskWindowSizeForTiming(lo);
    const uint64_t w_hi = mcDpskProbeBurstFrames(lo, hi);  // the probe burst, not the full window
    const uint64_t failed_probe_ms =
        w_hi * hi.data_ms +
        computeMCDPSKAckTimeoutMs(hi, static_cast<size_t>(w_hi), mcDpskPartialSackHoldMs(hi));
    const uint64_t clean_cycle_ms = w_lo * lo.data_ms + lo.ack_ms;
    if (clean_cycle_ms == 0) {
        return McDpskRateController::kMinFirstProbeAfterCleanBursts;
    }
    const int run = static_cast<int>((failed_probe_ms + clean_cycle_ms - 1) / clean_cycle_ms);
    return std::max(McDpskRateController::kMinFirstProbeAfterCleanBursts, run);
}

}  // namespace connection_policy
}  // namespace protocol
}  // namespace ultra
