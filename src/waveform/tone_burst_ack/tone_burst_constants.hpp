// tone_burst_constants.hpp — wire-format constants for the tone-burst ACK
//
// Tone-burst ACK is the burst transport's narrowband 4-FSK ACK control plane
// (PHY_ADAPTATION_DESIGN §15).
//
// Design constraints (all four perspectives):
//
// PHY theorist
//   - 4-FSK gives 2 bits/symbol; 44-bit payload + (15,11) Hamming + 4-symbol
//     Costas sync = 34 symbols total = 850 ms at 40 baud (25 ms/sym).
//   - Tones spaced 75 Hz apart in a 300 Hz subband. Noncoherent FSK is exactly
//     orthogonal only at multiples of 1/T, and 75 Hz is one only at 200 ms (15/T).
//     Elsewhere a Goertzel at one tone hears another at |sinc(pi df T)|: at most
//     -19 dB at 12 ms (1/T = 83 Hz > 75), -24 dB at 25 and 50 ms, -27 dB at 100 ms.
//   - Costas pattern at start (4 symbols across the 4 frequencies in a
//     specific order) lets the receiver verify "an ACK is arriving" with a
//     known-pattern matched filter — distinguishes the burst from noise that
//     happens to have energy in our band.
//
// DSP systems engineer
//   - All tone frequencies are integer multiples of 25 Hz (sub-band
//     anchored at 2400 Hz, sample rate 48000). 48000 / 25 = 1920 samples
//     per "tone cycle" — clean alignment with sample boundaries.
//   - Symbol duration 25 ms = 1200 samples at 48 kHz. FFT bin resolution
//     for a 1200-sample window is 40 Hz; tone separation 75 Hz puts each
//     tone in a distinct bin with ample margin.
//   - The receiver runs a Goertzel per tone (per subband and carrier-offset
//     hypothesis) on each symbol window; its timing sweep reads every window
//     from prefix sums (tone_burst_detector.hpp), every 100 ms while armed
//     (StreamingDecoder's monitor).
//
// HF veteran operator
//   - The ACK owns the half-duplex slot, so sharing frequencies with the OFDM
//     data band (140-2906 Hz) costs nothing. SSB radios pass 2400-2700 cleanly;
//     rolloff steepens past 2700.
//   - Audio tones are what an SSB voice chain carries most cleanly: a single
//     tone is its tune and ALC test signal.
//
// First principles
//   - A tone symbol of duration T in noise of in-band power N over a noise
//     bandwidth B has Es/N0 = SNR_in-band + 10·log₁₀(B·T): +18.8 dB at 25 ms
//     in 3 kHz. The 4 Costas symbols integrate for detection; each of the 30
//     payload symbols carries its own dibit, so doubling T buys 3 dB per
//     symbol: the §15.5 staircase. Measured floors: the table at
//     symbolMsForSNR below.

#pragma once

#include "sync/cfo_acquisition.hpp"
#include <array>
#include <cstdint>
#include <cstdlib>

namespace ultra {
namespace waveform {
namespace tone_burst_ack {

// ============================================================================
// Audio-band layout
// ============================================================================

inline constexpr uint32_t kSampleRate = 48000;
inline constexpr uint32_t kSubbandLowHz = 2400;   // bottom of the tone subband
inline constexpr uint32_t kSubbandHighHz = 2700;  // top of the tone subband

// 4-FSK tone frequencies, 75 Hz apart from the subband's lower edge, on the 25 Hz grid. The
// detector evaluates a Goertzel at each tone's own frequency (plus the carrier-offset hypothesis),
// so no symbol window has to hold whole cycles: at 25 ms the tones run 60, 61.875, 63.75 and
// 65.625 cycles.
inline constexpr std::array<float, 4> kToneFreqHz = {{
    2400.0f,  // tone 0 -> dibit 0b00
    2475.0f,  // tone 1 -> dibit 0b01
    2550.0f,  // tone 2 -> dibit 0b10
    2625.0f,  // tone 3 -> dibit 0b11
}};

// FREQUENCY DIVERSITY (BUG-TONE-ACK-RETURN-LOSS-ON-FADING). A 225 Hz-wide FSK
// burst fades as ONE Rayleigh branch on a two-path HF channel, so its loss probability falls
// only ~1/SNR: a deep fade during the 408 ms ACK costs a full RTO (measured in the GUI gate at
// 13.6-17 dB on ITU Good). The half-duplex ACK slot owns the whole audio band, so every symbol
// is sent SIMULTANEOUSLY on a second subband kDiversityOffsetHz below and the detector
// square-law combines the two (|X_A|^2 + |X_B|^2 per tone): loss ~P^2 instead of ~P.
// The offset is DERIVED: for a two-path channel with delay tau the branch power correlation is
// cos^2(pi * df * tau); 1325 Hz minimizes the WORST correlation over the ITU-R F.1487 delays
// (Good 0.5 ms 0.24, Moderate 1 ms 0.27, Poor 2 ms 0.21), on the 25 Hz grid, with both
// subbands inside a 300-2700 Hz SSB passband. Cost on AWGN: equal-peak two-tone ACK -> each
// branch -6 dB, combined -3 dB (PAPR 3 -> 6 dB). Wideband ACKs always carry it; the narrowband
// plan has none.
inline constexpr uint32_t kDiversityOffsetHz = 1325;
inline constexpr std::array<float, 4> kToneFreqHzDiversity = {{
    kToneFreqHz[0] - kDiversityOffsetHz,  // 1075 Hz
    kToneFreqHz[1] - kDiversityOffsetHz,  // 1150 Hz
    kToneFreqHz[2] - kDiversityOffsetHz,  // 1225 Hz
    kToneFreqHz[3] - kDiversityOffsetHz,  // 1300 Hz
}};

// BAND PLAN. A narrowband session (OFDM_NARROW, the 500 Hz channel 1250-1750 Hz)
// keeps its ACKs inside that channel: a radio's 500 Hz filter passes nothing of the wideband
// plan (2400-2625 Hz, diversity 1075-1300 Hz). The narrowband plan moves the four tones down by
// kNarrowbandToneShiftHz to 1375 / 1450 / 1525 / 1600 Hz (on the 25 Hz grid; with a dial offset
// inside the narrowband +-50 Hz acquisition range, sync::kNarrowbandCfoAcquisitionRangeHz, and the
// main lobe of the shortest 12 ms symbol they stay inside the channel) and has no diversity
// subband: a second subband inside 500 Hz fades with the first (branch power correlation
// cos^2(pi df tau) = 0.8 at df = 225 Hz, tau = 0.5 ms), so the single tone keeps the full
// amplitude instead (+3 dB on AWGN). Both stations pick the plan from the negotiated waveform, so
// it needs no signalling.
enum class ToneAckBand : uint8_t { Wideband, Narrowband };
inline constexpr float kNarrowbandToneShiftHz = -1025.0f;
inline float toneShiftHzFor(ToneAckBand band) {
    return band == ToneAckBand::Narrowband ? kNarrowbandToneShiftHz : 0.0f;
}
inline bool toneDiversityFor(ToneAckBand band) {
    return band == ToneAckBand::Wideband;
}

// Carrier-offset search when the receiver holds NO estimate of the reverse-link dial offset:
// the modem's acquisition range (sync/cfo_acquisition.hpp, +-100 Hz). It reaches past the 75 Hz
// tone spacing: a hypothesis a whole tone away lines the tones up with the wrong symbols, which the
// Costas pattern resolves (a Costas array meets any non-zero time/frequency shift of itself in at
// most one symbol) and the CRC confirms. More hypotheses raise the noise maxima, so a search this
// wide stays on the conservative candidate floor (tone_ack_false_alarm.hpp).
inline constexpr float kToneAckCfoAcquisitionHalfWidthHz = sync::kCfoAcquisitionRangeHz;

inline constexpr uint32_t kNumTones = 4;
inline constexpr uint32_t kBitsPerSymbol = 2;  // 4-FSK -> 2 bits/sym

// ============================================================================
// Timing
// ============================================================================

// The 25 ms rung: the symbol duration an encoder, detector or monitor call uses when given none.
// A session's ACK takes its rung from the staircase (symbolMsForChannelSnr below).
inline constexpr uint32_t kBaselineSymbolMs = 25;
inline constexpr uint32_t kBaselineSymbolSamples =
    (kSampleRate * kBaselineSymbolMs) / 1000;  // 1200 samples @ 48 kHz
static_assert(kBaselineSymbolSamples * 1000 == kSampleRate * kBaselineSymbolMs,
              "tone-burst symbol duration must be sample-aligned");

// SNR-adaptive durations (§15.5 staircase).
inline constexpr uint32_t kSymbolMsHighSNR = 12;   // 408 ms ACK
inline constexpr uint32_t kSymbolMsMidSNR = 25;    // 850 ms ACK (baseline)
inline constexpr uint32_t kSymbolMsLowSNR = 50;    // 1.7 s ACK
inline constexpr uint32_t kSymbolMsMargSNR = 100;  // 3.4 s ACK
// 200 ms (6.8 s ACK): the staircase floor (the 16-FSK rung runs links at -10 dB and below, where
// the 100 ms ACK decodes 38 % of the time on AWGN). The monitor scans it and sizes its
// buffer from kStaircaseSymbolMs (326,400 samples).
inline constexpr uint32_t kSymbolMsWeakSNR = 200;

// The staircase rungs — EXACTLY the durations the production ACK monitor scans
// (streaming_decoder.cpp builds its scan set and sizes its buffer from this array). A rung the
// monitor does not scan is a guaranteed miss and a full RTO, so symbolMsForSNR may only return
// durations listed here.
inline constexpr std::array<uint32_t, 5> kStaircaseSymbolMs = {{
    kSymbolMsHighSNR, kSymbolMsMidSNR, kSymbolMsLowSNR, kSymbolMsMargSNR, kSymbolMsWeakSNR}};

// §15.5 staircase selector: map the receiver's measured in-band SNR (of the forward link, the
// best available proxy for the reverse link the ACK rides) to the symbol duration. Shorter
// symbols at high SNR shrink the ACK airtime (lower half-duplex turnaround); longer symbols at
// low SNR add matched-filter integration. The sender's monitor scans every rung, so the ends
// need not pre-agree. Monotonic non-increasing in SNR.
//
// Measured 2026-12-08 on the current detector (per-candidate noise reference and Costas integrity
// gate, INV-TONE-ACK-004/008) through the PRODUCTION ToneBurstAckMonitor (tools/measure_ack_staircase
// monitor: armed, 20 ms chunks, every rung scanned, 7.3 Hz CFO, the connected monitor's 4.8 Hz
// search, the widest-span floor 2.2), the two-subband ACK at the single-tone peak (PEP-limited,
// each subband -6 dB), the channel generator's in-band SNR; 600 trials a cell (400 at 200 ms),
// success %:
//
//            AWGN                                  ITU Good / Moderate
//   12 ms    -3: 58   -2: 84   -1: 97   0: 99.7
//   25 ms    -6: 67   -5: 90   -4: 98  -3: 99.7    -2: 81/74   0: 91/86   2: 95/94   4: 98/98
//   50 ms    -9: 71   -8: 93   -7: 99  -6: 99.7    -6: 73/58  -4: 85/79  -2: 92/90   0: 97/96
//  100 ms   -12: 72  -11: 93  -10: 99  -9: 99.7   -10: 63/50  -8: 79/73  -6: 89/87  -4: 94/95
//  200 ms   -15: 72  -14: 91  -13: 98 -12: 99.8   -12: 61/57 -10: 77/81  -8: 88/92  -6: 96/99
//
// The AWGN edges (95 %) moved 1-4 dB down from the 2026-11/12-02 detector (12 ms 0 -> -1, 50 ms -6
// -> -7, 100 ms -6 -> -10, 200 ms -10 -> -13): the noise reference no longer reads the ACK itself.
// With fewer frames in flight the monitor's floor is lower (BUG-TONE-ACK-LOWERED-FLOOR-INERT fixed
// the same day): at 2 (an MC-DPSK window, floor 1.5) the 50-200 ms AWGN edges sit ~1 dB lower again
// (50 ms -8 dB 96 %, 100 ms -11 96 %, 200 ms -14 95 %). The table keeps the widest-span numbers.
//
// AWGN column: the 95 % edge plus kAckEdgeMarginDb. The FADING column takes the WORST fading
// class (fading_present cannot tell Good from Moderate) and is chosen by expected airtime, below.
// Diversity costs ~3.5-4 dB on AWGN (each subband -6 dB at equal peak, square-law combined); on
// fading it removes the single-branch loss FLOOR (single-tone 12 ms on Moderate lost 1.0-1.5 %
// even at 18-22 dB, the two-subband ACK 0.1-0.2 %).
//
// MARGIN: +2 dB (one sweep step) over the measured edge. The sweep runs on the channel model
// alone and omits real-radio impairments (cheap-card distortion, level drift, ALC).
inline constexpr float kAckEdgeMarginDb = 2.0f;
inline constexpr float kAck12msAwgnEdgeDb = -1.0f;
inline constexpr float kAck25msAwgnEdgeDb = -4.0f;
inline constexpr float kAck50msAwgnEdgeDb = -7.0f;
inline constexpr float kAck100msAwgnEdgeDb = -10.0f;
// The 12 ms rung on fading, on the sweep's axis: GUI-tuned as 8 dB (+ the margin) on the receiver's
// OFDM reading of the forward link (the LTS meter's in-band SNR). TNC logs read 12 ms losing 15 % at a
// 10-12 dB reading and 9 % at 12-14, but a 12 dB edge ran the GUI gate on ITU Good 15 dB ~15 % slower
// (12 ms at a 12-14 dB reading loses 0/17 there), so the edge was 8 dB (BUG-ACK-12MS-EDGE-ON-FADING).
// That reading sat under the dial by the LTS's level: reading = dial + 1.29 + levelDb(LTS), -3.22 at
// QPSK R2/3 and -3.71 at R3/4 (the rungs a Good 15 dB session ran; ultra/snr_scale.hpp), so the same
// edge on the sweep's axis (dial - kAckSweepToDialDb) is 8 + 2.85..3.34 = ~11 dB (2026-12-11, INV-SNR-
// SCALE-001: the staircase reads the channel SNR). The 2026-12-08 sweep reads 12 ms at 97.5 % on Good
// 6 dB and 98.5 % on Moderate 8 dB; the GUI-tuned edge stays.
inline constexpr float kAck12msFadingEdgeDb = 11.0f;

// The longest staircase rung no longer than max_symbol_ms (the shortest rung when none fits): the
// receiver's ACK must end before the sender's retransmission (BUG-RTO-SHORTER-THAN-PEER-ACK).
inline uint32_t capSymbolMsToRung(uint32_t symbol_ms, uint32_t max_symbol_ms) {
    if (symbol_ms <= max_symbol_ms) return symbol_ms;
    uint32_t best = kStaircaseSymbolMs.front();
    for (const uint32_t ms : kStaircaseSymbolMs) {
        if (ms <= max_symbol_ms && ms > best) best = ms;
    }
    return best;
}

// FADING column below the 12 ms rung: chosen by EXPECTED AIRTIME, not by a reliability edge.
// An ACK costs its own airtime T plus, when the sender misses it, one retransmission timeout C
// (the group is resent): cost = T + P_loss x C, P_loss from the worse of Good and Moderate in the
// table above (linear between cells). Argmin for C = 12 / 16 / 20 / 30 s: 25 ms from +2 / +2 / +2
// / +4 dB, 50 ms from -2 / -2 / -2 / -1, 100 ms from -10 / -9 / -8 / -6, 200 ms below. The table
// takes C = 20 s, the cautious end of the wideband OFDM group timeouts the logs show (12-20 s).
// The SNR axis is the sweep's (below: the dial is 0.92 dB under it); the staircase applies it to
// the receiver's channel SNR of the forward link, the proxy for the reverse link the ACK rides (until
// 2026-12-11 to its OFDM reading, 1.9-5.4 dB under the dial by the rung's LTS level, which the table
// then carried as unaccounted margin). The 12 ms rung keeps its GUI-tuned edge (kAck12msFadingEdgeDb).
// (2026-12-02, on the previous detector: 25 ms from +4, 50 ms from 0, 100 ms from -4.)
inline constexpr float kAck25msFadingFromDb = 2.0f;
inline constexpr float kAck50msFadingFromDb = -2.0f;
inline constexpr float kAck100msFadingFromDb = -8.0f;

// THE SWEEP'S AXIS AND THE DIAL. The table above is on tools/measure_ack_staircase's SNR axis: the
// noise sized from the modem reference RMS (0.3048 in band), the ACK as the encoder renders it, at its
// peak kToneAmplitude. The dial (the channel SNR, INV-SNR-SCALE-001) sizes the same noise and puts the
// burst at the radio's peak (0.5 on the gate's hardware TX): the same ACK-to-noise ratio sits
// 20 log10(0.45 / 0.5) = 0.92 dB lower on the dial. CTest SnrTruth renders both ACKs and checks this
// against the in-band power each puts on the air (the TX filter included).
inline constexpr float kAckSweepToDialDb = -0.92f;

inline constexpr uint32_t symbolMsForSNR(float snr_db, bool fading_present = false) {
    if (fading_present) {
        if (snr_db >= kAck12msFadingEdgeDb + kAckEdgeMarginDb) return kSymbolMsHighSNR;  // 12 ms -> 408 ms
        if (snr_db >= kAck25msFadingFromDb) return kSymbolMsMidSNR;    // 25 ms -> 850 ms
        if (snr_db >= kAck50msFadingFromDb) return kSymbolMsLowSNR;    // 50 ms -> 1.7 s
        if (snr_db >= kAck100msFadingFromDb) return kSymbolMsMargSNR;  // 100 ms -> 3.4 s
        return kSymbolMsWeakSNR;                                       // 200 ms floor, 6.8 s
    }
    if (snr_db >= kAck12msAwgnEdgeDb + kAckEdgeMarginDb) return kSymbolMsHighSNR;
    if (snr_db >= kAck25msAwgnEdgeDb + kAckEdgeMarginDb) return kSymbolMsMidSNR;
    if (snr_db >= kAck50msAwgnEdgeDb + kAckEdgeMarginDb) return kSymbolMsLowSNR;
    if (snr_db >= kAck100msAwgnEdgeDb + kAckEdgeMarginDb) return kSymbolMsMargSNR;
    return kSymbolMsWeakSNR;
}

// The staircase on the channel SNR (the dial): the rung the table gives where the ACK, at the
// radio's peak, has the sweep's ACK-to-noise ratio.
inline constexpr uint32_t symbolMsForChannelSnr(float channel_db, bool fading_present = false) {
    return symbolMsForSNR(channel_db - kAckSweepToDialDb, fading_present);
}

// ============================================================================
// Costas sync pattern (4 symbols, ORDER-4 COSTAS ARRAY)
// ============================================================================
//
// Used at the START of every tone-burst ACK so the receiver can verify "this
// is an ACK arriving" with a known-pattern matched filter, before trying to
// decode the payload.
//
// Mathematical property — a Costas array of order N has the defining property
// that all N*(N-1)/2 pairwise (time, frequency) displacement vectors are
// DISTINCT. This bounds the autocorrelation sidelobe height at ≤ 1 by
// construction: at any non-zero shift, at most one pair of dots aligns. So
// peak=N, max_sidelobe≤1, peak/sidelobe ratio = N (i.e. +10·log₁₀(N) dB).
//
// {0, 1, 3, 2} is a verified order-4 Costas array (displacement vectors
// (1,1), (2,3), (3,2), (1,2), (2,1), (1,-1) are all distinct).
//   - main-lobe energy = 4 (4 symbols match themselves at zero shift)
//   - max side-lobe energy = 1 (Costas property)
//   - peak / side-lobe ratio = 4x = +6 dB
inline constexpr std::array<uint8_t, 4> kCostasPattern = {{0, 1, 3, 2}};
inline constexpr uint32_t kCostasSymbols = kCostasPattern.size();

// ============================================================================
// Payload + FEC layout
// ============================================================================
//
// Payload (packed into 44 bits — the full 4-block Hamming info capacity):
//   bits  0..5   group_seq (6 bits, mod-64 sequence number)
//   bits  6..21  frame_mask (16 bits, 1 = frame OK, 0 = frame FAIL) — 16 bits so a coherent
//                high-throughput window (16 frames) is fully SACK-addressable (see
//                connection_policy kToneBurstAckWindowCapFrames)
//   bits 22..24  rate_hint (3 bits; on an ACK, the low 3 bits of the receiver's absolute
//                rung word, see rung_cmd)
//   bit  25      type (0 = ACK, 1 = NACK; receiver always emits a burst)
//   bits 26..37  crc12 (CRC-12 over the 26 useful bits, the 2 drive-advisory bits and the
//                2 rung_cmd bits = 30 message bits under the production span, with move_epoch
//                and the CRC domain folded in; see kPayloadCrcMessageBitsCmd below)
//   bits 38..39  drive_advisory (software-ALC TX-drive feedback:
//                0 = hold, 1 = up (+0.5 dB), 2 = down (-2 dB), 3 = reserved, read as hold
//                (on a 500 Hz ACK: steady-hold, kDriveAdvisorySteadyHold below).
//                Receiver-derived from the per-burst RX level verdict — see
//                BUG-QAM16-RIG-LEVEL-BUDGET / ULTRA_SOFTWARE_ALC.)
//   bits 40..41  move_epoch (2 bits, BUG-ARQ-SEQ-COLLISION structural fix): the
//                receiver's last-adopted ARQ move-epoch echoed back so a stale-era ACK
//                can never retire re-gridded seqs.
//                CRC-COVERED since 2026-12-06 (BUG-TONEACK-EPOCH-UNPROTECTED): appended as the
//                CRC message's two highest bits, in a form under which an epoch-0 ACK keeps
//                its old CRC (tone_burst_payload.cpp, payloadCrc). Before, Hamming alone
//                protected it, and a 2-bit error in block 3 mis-corrected onto the sender's
//                CURRENT era passed the CRC: a stale ACK then retired new-era seqs.
//   bits 42..43  rung_cmd (2 bits). On an ACK, rate_hint | rung_cmd << 3 is the receiver
//                authority's absolute 5-bit rung word; rung_cmd = 3 on a NACK is the
//                WAITING-REBASE voice. CRC-COVERED inside the message span: a corrupted
//                command fails ACTIVE (a wrong-rate burst) rather than SAFE (ignored),
//                so the CRC message is 30 bits (kPayloadCrcMessageBitsCmd;
//                rungCmdCrcSpanEnabled() is always true). The pack/verify entry points
//                take the span as an explicit parameter so the codec stays stateless.
//
// WIRE FORMAT: no version field on the tone-burst payload — both stations MUST run the
// same layout. A mixed-layout pair mis-parses every ACK -> CRC fail -> retx storm.
//
// FEC: (15,11) Hamming code applied per 11-bit block. 44 payload bits ->
// four 11-bit groups, each encoded to 15 coded bits = 60 coded
// bits = 30 symbols at 4-FSK. Hamming corrects 1 bit error per block
// (d_min 3: a 2-bit error is mis-corrected, which the CRC catches).

inline constexpr uint32_t kPayloadBits = 44;       // raw payload incl. CRC + move_epoch + rung_cmd
inline constexpr uint32_t kPayloadUsefulBits = 26; // bits before CRC (6+16+3+1)
inline constexpr uint32_t kPayloadGroupSeqBits = 6;
inline constexpr uint32_t kPayloadFrameMaskBits = 16;  // 16-frame SACK window
inline constexpr uint32_t kPayloadRateHintBits = 3;
inline constexpr uint32_t kPayloadTypeBits = 1;
inline constexpr uint32_t kPayloadCRCBits = 12;
inline constexpr uint32_t kPayloadDriveAdvisoryBits = 2;
inline constexpr uint32_t kPayloadMoveEpochBits = 2;
inline constexpr uint32_t kPayloadRungCmdBits = 2;
static_assert(kPayloadUsefulBits == kPayloadGroupSeqBits + kPayloadFrameMaskBits +
              kPayloadRateHintBits + kPayloadTypeBits, "payload bit layout mismatch");
static_assert(kPayloadBits == kPayloadUsefulBits + kPayloadCRCBits +
              kPayloadDriveAdvisoryBits + kPayloadMoveEpochBits + kPayloadRungCmdBits,
              "payload total mismatch");

// Bit-field offsets in the packed 44-bit payload (carried in a uint64_t).
inline constexpr uint32_t kBitOffsetGroupSeq = 0;
inline constexpr uint32_t kBitOffsetFrameMask = 6;
inline constexpr uint32_t kBitOffsetRateHint = 22;
inline constexpr uint32_t kBitOffsetType = 25;
inline constexpr uint32_t kBitOffsetCRC = 26;
inline constexpr uint32_t kBitOffsetDriveAdvisory = 38;
inline constexpr uint32_t kBitOffsetMoveEpoch = 40;
inline constexpr uint32_t kBitOffsetRungCmd = 42;
static_assert(kBitOffsetFrameMask == kBitOffsetGroupSeq + kPayloadGroupSeqBits &&
              kBitOffsetRateHint == kBitOffsetFrameMask + kPayloadFrameMaskBits &&
              kBitOffsetType == kBitOffsetRateHint + kPayloadRateHintBits &&
              kBitOffsetCRC == kBitOffsetType + kPayloadTypeBits &&
              kBitOffsetDriveAdvisory == kBitOffsetCRC + kPayloadCRCBits &&
              kBitOffsetMoveEpoch == kBitOffsetDriveAdvisory + kPayloadDriveAdvisoryBits &&
              kBitOffsetRungCmd == kBitOffsetMoveEpoch + kPayloadMoveEpochBits &&
              kPayloadBits == kBitOffsetRungCmd + kPayloadRungCmdBits,
              "payload bit offsets must tile the packed payload exactly");

// CRC message = the 26 useful bits with the 2 drive-advisory bits appended above
// them (LSB-first: message bit 26 = advisory bit 0, bit 27 = advisory bit 1). The
// advisory sits ABOVE the CRC field on the wire, so it cannot occupy contiguous
// message positions — pack/verify assemble this 28-bit message explicitly.
// The move_epoch bits (40..41) are appended above whichever span, as its two highest message
// bits, in the epoch-0-neutral form (tone_burst_payload.cpp, payloadCrc).
// The rung_cmd bits (42..43) are appended as message bits 28..29 under the 30-bit span
// (kPayloadCrcMessageBitsCmd, the production span) — a corrupted command fails ACTIVE,
// so it must be CRC-checked.
inline constexpr uint32_t kPayloadCrcMessageBits =
    kPayloadUsefulBits + kPayloadDriveAdvisoryBits;  // 28 (span without rung_cmd)
inline constexpr uint32_t kPayloadCrcMessageBitsCmd =
    kPayloadCrcMessageBits + kPayloadRungCmdBits;    // 30 (production span)

// Drive-advisory wire values (software-ALC).
inline constexpr uint8_t kDriveAdvisoryHold = 0;
inline constexpr uint8_t kDriveAdvisoryUp = 1;    // receiver chain-noise-limited: raise drive
inline constexpr uint8_t kDriveAdvisoryDown = 2;  // receiver sees clip signature: drop drive
inline constexpr uint8_t kDriveAdvisoryReserved = 3;  // treat as hold
// The reserved value, on a 500 Hz ACK: HOLD, and the receiver's channel holds still
// (EvmRateSelector::steadyChannel: the incumbent constellation's frames steady over three groups, the
// last two clean). The sender may then omit its steady bursts' descriptor. Every receiver of the
// advisory treats it as hold.
inline constexpr uint8_t kDriveAdvisorySteadyHold = kDriveAdvisoryReserved;

// Rung-command wire values. On an ACK the 2 bits are the HIGH part of the absolute
// rung word (rate_hint | rung_cmd << 3, see the layout above); kRungCmdNone and
// kRungCmdDownHard name no production command (tests only).
inline constexpr uint8_t kRungCmdNone = 0;      // no command
inline constexpr uint8_t kRungCmdDownHard = 2;  // crater: sender's escape target
inline constexpr uint8_t kRungCmdReserved = 3;  // WAITING-REBASE voice on a NACK
// (BUG-UNANCHORED-SILENCE-ESCAPE): the unanchored receiver's only
// utterance during the move-epoch interregnum ack-silence — "alive, forward link
// works, the era-base frame keeps dying: resend it". NOT an ack: the sender
// consumes it whole in Connection::onToneBurstAck (no SACK parse, no rate-
// controller feed; zero-progress collapse evidence reset + standalone base
// resend via SelectiveRepeatARQ::expireBaseSlotTimerForRebase).

// (15,11) Hamming: 11 info bits -> 15 coded bits per block.
// ceil(44 / 11) = 4 blocks: the payload fills the 4-block info capacity EXACTLY
// (44/44 — no pad remains). Block count is DERIVED from kPayloadBits so a
// future payload widen can never silently truncate the top bits — but the next
// single bit added grows the burst to 5 blocks = 75 coded bits = 38 symbols,
// i.e. it CHANGES the ACK airtime (wire-breaking AND airtime-breaking). The
// free-bit budget is spent; a future field must earn a symbol-count change.
inline constexpr uint32_t kHammingInfoBitsPerBlock = 11;
inline constexpr uint32_t kHammingCodedBitsPerBlock = 15;
inline constexpr uint32_t kHammingNumBlocks =
    (kPayloadBits + kHammingInfoBitsPerBlock - 1) / kHammingInfoBitsPerBlock;  // 4
inline constexpr uint32_t kHammingInfoBitsTotal =
    kHammingNumBlocks * kHammingInfoBitsPerBlock;  // 44 (== kPayloadBits: capacity saturated, zero pad left)
static_assert(kHammingInfoBitsTotal >= kPayloadBits,
              "Hamming blocks must cover the whole payload");
static_assert(kHammingInfoBitsTotal <= 64,
              "payload FEC pipeline carries info/coded bits in uint64_t");
inline constexpr uint32_t kHammingCodedBitsTotal =
    kHammingNumBlocks * kHammingCodedBitsPerBlock;  // 60
static_assert(kHammingCodedBitsTotal <= 64,
              "payload FEC pipeline carries info/coded bits in uint64_t");
inline constexpr uint32_t kPayloadSymbols =
    (kHammingCodedBitsTotal + kBitsPerSymbol - 1) / kBitsPerSymbol;  // 30

// ============================================================================
// Total burst structure
// ============================================================================
//
// On-air layout:  [COSTAS (4 sym)] [PAYLOAD (30 sym)]
// Total symbols:  34
// Baseline airtime (25 ms/sym): 850 ms
// High-SNR airtime (12 ms/sym): 408 ms
// Low-SNR airtime (50 ms/sym):  1700 ms
//
// The sender waits for the ACK for its retransmission timeout (the monitor is armed for it).

inline constexpr uint32_t kTotalSymbols = kCostasSymbols + kPayloadSymbols;  // 34
static_assert(kTotalSymbols == 34, "expected 34 total symbols");

// ============================================================================
// Tone amplitude (TX scaling)
// ============================================================================

// Peak amplitude of the rendered ACK. A narrowband ACK is one tone at this peak (PAPR 3 dB); a
// wideband ACK sums two half-amplitude tones (the diversity subband) to the same peak (PAPR
// 6 dB). How the dial relates to it: kAckSweepToDialDb.
inline constexpr float kToneAmplitude = 0.45f;  // peak; 0 dBFS = 1.0

}  // namespace tone_burst_ack
}  // namespace waveform
}  // namespace ultra
