#include "psk/multi_carrier_dpsk.hpp"
#include <algorithm>
#include "env_compat.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/selective_repeat_arq_policy.hpp"

#include <cmath>
#include <limits>
#include <cstdlib>
#include <iostream>

using namespace ultra;
using namespace ultra::protocol;
using namespace ultra::protocol::connection_policy;

namespace {

int tests_run = 0;
int tests_failed = 0;

#define CHECK(cond, msg) \
    do { \
        ++tests_run; \
        if (!(cond)) { \
            ++tests_failed; \
            std::cout << "FAIL: " << msg << "\n"; \
            return; \
        } \
    } while (0)

void test_fading_labels_and_capabilities() {
    CHECK(std::string(fadingLabel(0.00f)) == "AWGN", "AWGN fading label");
    CHECK(std::string(fadingLabel(0.30f)) == "Good", "Good fading label");
    CHECK(std::string(fadingLabel(0.80f)) == "Moderate", "Moderate fading label");
    CHECK(std::string(fadingLabel(1.20f)) == "Moderate",
          "no Poor class: everything above the Good boundary labels Moderate");
    // The AWGN boundary is the measured balanced-error boundary of the OFDM index
    // (INV-OFDM-FADING-INDEX-001, waveform_selection.hpp): pin the classifier to the constant.
    CHECK(classifyChannel(kFadingAwgnMax - 0.01f) == ChannelClassification::AWGN,
          "channel classifier should preserve AWGN threshold");
    CHECK(classifyChannel(kFadingAwgnMax) == ChannelClassification::GOOD,
          "channel classifier should enter Good at kFadingAwgnMax");
    CHECK(kFadingAwgnMax > 0.0f && kFadingAwgnMax < kRepresentativeGoodFadingIndex,
          "the representative Good index lies inside the Good class");
    // BUG-MPG20-OVER-DEMOTE-R14: the Good/Moderate boundary sits at the ML midpoint of
    // the cluster centers (kFadingGoodMax = 0.76), so the Good upper tail (to 0.74 on a
    // true-Good MPG@20 channel) classes Good instead of false-Moderate -> QPSK R1/4.
    CHECK(classifyChannel(0.74f) == ChannelClassification::GOOD,
          "0.74 (ledger true-Good max) classes Good under the 0.76 boundary");
    CHECK(classifyChannel(0.78f) == ChannelClassification::MODERATE,
          "channel classifier enters Moderate above the 0.76 Good/Moderate boundary");
    CHECK(classifyChannel(1.10f) == ChannelClassification::MODERATE,
          "no Poor class: 1.10 classes Moderate (only the coherence representative reaches it)");

    CHECK(modeToCapabilityBit(WaveformMode::OFDM_CHIRP) == ModeCapabilities::OFDM_CHIRP,
          "OFDM_CHIRP capability bit");
    CHECK(modeToCapabilityBit(WaveformMode::OFDM_NARROW) == ModeCapabilities::OFDM_NARROW,
          "OFDM_NARROW capability bit");
    CHECK(modeToCapabilityBit(WaveformMode::MC_DPSK) == ModeCapabilities::MC_DPSK,
          "MC_DPSK capability bit");
    CHECK(modeToCapabilityBit(WaveformMode::AUTO) == 0, "AUTO has no capability bit");
}

void test_ladder_rung_selection() {
    const auto robust_low = ladderRungForId(LadderRungId::ROBUST_LOW);
    CHECK(robust_low.waveform == WaveformMode::MC_DPSK, "Robust-Low waveform");
    CHECK(robust_low.modulation == Modulation::MFSK16, "Robust-Low modulation (16-FSK since 2026-11-22)");
    // #72: MC-DPSK standardized on sps=1024 (control==data baud → handshake always
    // mutually decodable; the gears now vary only constellation/rate, not baud).
    CHECK(robust_low.samples_per_symbol == 1024, "Robust-Low SPS");
    CHECK(robust_low.cw_count == 3, "Robust-Low CW count");

    const auto robust_mid = ladderRungForId(LadderRungId::ROBUST_MID);
    CHECK(robust_mid.waveform == WaveformMode::MC_DPSK, "Robust-Mid waveform");
    CHECK(robust_mid.modulation == Modulation::MFSK16_FAST, "Robust-Mid modulation (16-FSK-F since 2026-11-23)");
    CHECK(robust_mid.samples_per_symbol == 1024, "Robust-Mid SPS");
    CHECK(robust_mid.cw_count == 3, "Robust-Mid CW count");

    const auto robust = ladderRungForId(LadderRungId::ROBUST);
    CHECK(robust.waveform == WaveformMode::MC_DPSK, "Robust waveform");
    CHECK(robust.modulation == Modulation::DQPSK, "Robust modulation");
    CHECK(robust.samples_per_symbol == 1024, "Robust SPS");
    CHECK(robust.cw_count == v2::kDefaultFixedFrameCodewords, "Robust CW count");

    const auto standard = ladderRungForId(LadderRungId::STANDARD);
    CHECK(standard.waveform == WaveformMode::MC_DPSK, "Standard waveform");
    CHECK(standard.modulation == Modulation::DQPSK, "Standard modulation");
    CHECK(standard.samples_per_symbol == 1024, "Standard SPS");  // #72: was 512

    CHECK(ladderRungForId(LadderRungId::OFDM_CHIRP).waveform == WaveformMode::OFDM_CHIRP,
          "OFDM_CHIRP rung waveform");
    CHECK(std::string(ladderRungForId(LadderRungId::ROBUST_LOW).name) == "Robust-Low",
          "Robust-Low rung name");

    // Below the DQPSK floor: the middle rung (ROBUST_MID: 16-FSK-F)
    // down to its crossover with 16-FSK (ROBUST_LOW) - channel AWGN -11 / fading -12 dB, readings
    // 5.4 dB lower (-16.4 / -17.4).
    CHECK(selectLadderRung(6.9f, ChannelClassification::MODERATE).id ==
              LadderRungId::ROBUST_MID,
          "Moderate below in-band 7 dB selects the middle rung (Robust-Mid)");
    CHECK(selectLadderRung(-18.0f, ChannelClassification::MODERATE).id ==
                  LadderRungId::ROBUST_LOW &&
              selectLadderRung(-17.0f, ChannelClassification::MODERATE).id ==
                  LadderRungId::ROBUST_MID &&
              selectLadderRung(-16.0f, ChannelClassification::AWGN).id == LadderRungId::ROBUST_MID &&
              selectLadderRung(-17.0f, ChannelClassification::AWGN).id == LadderRungId::ROBUST_LOW,
          "16-FSK below the 16-FSK-F crossover (readings: AWGN -16.4, fading -17.4 dB)");
    CHECK(selectLadderRung(7.0f, ChannelClassification::MODERATE).id ==
              LadderRungId::ROBUST_MID,
          "Moderate in-band 7 dB boundary selects Robust-Mid (DBPSK)");
    // #71: DQPSK reachable on BENIGN channels only (measured). FADING Moderate/Poor
    // keep their old DQPSK floors (Moderate 15 > ofdm 14 -> DBPSK only; fading DQPSK
    // floor unmeasured — differential Doppler penalty > +2.5 dB).
    CHECK(selectLadderRung(13.9f, ChannelClassification::MODERATE).id ==
              LadderRungId::ROBUST_MID,
          "Moderate below in-band 14 dB stays Robust-Mid (DBPSK, fading)");
    CHECK(selectLadderRung(14.0f, ChannelClassification::MODERATE).id ==
              LadderRungId::OFDM_CHIRP,
          "Moderate in-band 14 dB boundary selects OFDM_CHIRP");

    // The ladder's shape around a class's OFDM entry floor (the measured floors, AWGN 0.5 and
    // Good 2.0 dB, or a rig's ULTRA_OFDM_FLOOR_* override): OFDM at the floor, MC-DPSK just below
    // it, the MC-DPSK rungs only more robust as the reading falls, and DQPSK (a margin over
    // DBPSK-mid, #71) never under the DBPSK-mid floor (AWGN 5, Good 6).
    auto checkLadderShape = [](ChannelClassification ch, float ofdm_floor, float dbpsk_mid_floor,
                               const char* name) {
        CHECK(selectLadderRung(ofdm_floor, ch).id == LadderRungId::OFDM_CHIRP,
              name << " at the OFDM entry floor selects OFDM_CHIRP");
        CHECK(selectLadderRung(ofdm_floor - 0.1f, ch).waveform == WaveformMode::MC_DPSK,
              name << " just below the OFDM entry floor stays MC-DPSK");
        auto robustness_order = [](LadderRungId id) {
            switch (id) {
                case LadderRungId::ROBUST_LOW: return 0;
                case LadderRungId::ROBUST_MID: return 1;
                case LadderRungId::ROBUST: return 2;
                case LadderRungId::OFDM_CHIRP: return 3;
                default: return -1;
            }
        };
        bool monotone = true, dqpsk_above_dbpsk = true;
        int previous = -1;
        for (float snr = 0.0f; snr <= ofdm_floor + 1.0f; snr += 0.1f) {
            const LadderRungId id = selectLadderRung(snr, ch).id;
            const int order = robustness_order(id);
            monotone = monotone && order >= previous && order >= 0;
            previous = order;
            if (id == LadderRungId::ROBUST && snr < dbpsk_mid_floor - 1e-4f) dqpsk_above_dbpsk = false;
        }
        CHECK(monotone, name << " ladder: the rung never gets more aggressive as the SNR falls");
        CHECK(dqpsk_above_dbpsk, name << " ladder: DQPSK is never picked below the DBPSK-mid floor");
    };
    checkLadderShape(ChannelClassification::AWGN, ofdmEntryFloorAwgnDb(), 5.0f, "AWGN");
    // Good OFDM entry floor = ofdmEntryFloorGoodDb() (2.0 dB measured, ULTRA_OFDM_FLOOR_GOOD_DB
    // overrides). Good robust_mid_floor=6 -> dqpsk_floor=max(6, min(6+1.0, ofdm_floor-0.5)) (7.0 at
    // an 8 dB floor, 6.0 under it). The checks follow whichever floor is active.
    checkLadderShape(ChannelClassification::GOOD, ofdmEntryFloorGoodDb(), 6.0f, "Good");

    CHECK(selectLadderRung(10.0f, 0.80f).id == LadderRungId::ROBUST_MID,
          "fading-index overload selects Moderate Robust-Mid at in-band 10 dB");
}

void test_wide_ofdm_timing_and_timeout() {
    auto dqpsk = wideOFDMFrameTiming(Modulation::DQPSK, CodeRate::R1_2);
    CHECK(dqpsk.data_symbols == 27, "DQPSK R1/2 wide OFDM data symbols");
    CHECK(dqpsk.ack_symbols == 9, "DQPSK R1/2 wide OFDM ACK symbols");
    CHECK(dqpsk.data_ms == 648, "DQPSK R1/2 wide OFDM data frame ms");
    CHECK(dqpsk.ack_ms == 216, "DQPSK R1/2 wide OFDM ACK frame ms");

    auto dqpsk_6cw = wideOFDMFrameTiming(Modulation::DQPSK, CodeRate::R1_2, 6);
    auto dqpsk_8cw = wideOFDMFrameTiming(Modulation::DQPSK, CodeRate::R1_2, 8);
    CHECK(dqpsk_6cw.data_symbols == 39, "DQPSK R1/2 6-CW wide OFDM data symbols");
    CHECK(dqpsk_8cw.data_symbols == 51, "DQPSK R1/2 8-CW wide OFDM data symbols");
    CHECK(dqpsk_6cw.data_ms > dqpsk.data_ms && dqpsk_8cw.data_ms > dqpsk_6cw.data_ms,
          "wide OFDM data duration should scale with fixed-frame CW count");

    CHECK(kWideOFDMFullAnchorExtraMs == 1200,
          "wide OFDM full chirp anchor should add 1.2 s to multi-frame bursts");
    CHECK(wideOFDMBurstAirtimeMs(Modulation::DQPSK, CodeRate::R1_2, 1) ==
              dqpsk.data_ms + kWideOFDMFullAnchorExtraMs,
          "single wide OFDM turn should include its full chirp timing anchor");

    const uint32_t w8_burst_ms = wideOFDMBurstAirtimeMs(
        Modulation::DQPSK, CodeRate::R1_2, 8);
    CHECK(w8_burst_ms == 8 * dqpsk.data_ms + kWideOFDMFullAnchorExtraMs,
          "wide OFDM multi-frame burst airtime should include the first-frame chirp anchor");

    const uint32_t w8_sack_delay = wideOFDMSackDelayMs(
        Modulation::DQPSK, CodeRate::R1_2, 8);
    CHECK(w8_sack_delay == w8_burst_ms + kCarrierSenseSackCoalesceMs,
          "wide OFDM SACK delay should hold ACKs through a physical sender window");

    const auto qpsk_r23_8cw = wideOFDMFrameTiming(Modulation::QPSK, CodeRate::R2_3, 8);
    const uint32_t qpsk_r23_w8_burst_ms = wideOFDMBurstAirtimeMs(
        Modulation::QPSK, CodeRate::R2_3, 8, 8);
    CHECK(qpsk_r23_w8_burst_ms == 8 * qpsk_r23_8cw.data_ms + kWideOFDMFullAnchorExtraMs,
          "coherent QPSK R2/3 8-CW burst airtime should include the first-frame chirp anchor");
    CHECK(wideOFDMSackDelayMs(Modulation::QPSK, CodeRate::R2_3, 8, 8) ==
              qpsk_r23_w8_burst_ms + kCarrierSenseSackCoalesceMs,
          "coherent SACK delay should hold through the physical burst airtime");

    // The in-stream (sliding) SACK delay configureArqForCurrentDataMode arms: one DATA frame
    // cadence plus one ACK/control frame plus the carrier-sense coalescing guard.
    const auto qam16_r14 = wideOFDMFrameTiming(Modulation::QAM16, CodeRate::R1_4);
    const uint32_t qam16_sliding_sack_ms =
        qam16_r14.data_ms + qam16_r14.ack_ms + kCarrierSenseSackCoalesceMs;
    CHECK(qam16_sliding_sack_ms <
              wideOFDMSackDelayMs(Modulation::QAM16, CodeRate::R1_4, 8),
          "wide OFDM sliding SACK delay should be a burst-tail quiet interval, not a full-window hold");

    // One ACK on the air (no mode repeats one): 9446 ms with the two ACK copies this window=4
    // case was pinned at until 2026-12-06, less one 216 ms DQPSK R1/2 ACK.
    CHECK(computeWideOFDMAckTimeoutMs(Modulation::DQPSK, CodeRate::R1_2, 4, 120) == 9230,
          "wide OFDM window=4 timeout should cover physical burst, the ACK, and SACK holdoff");
    CHECK(computeWideOFDMAckTimeoutMs(Modulation::DQPSK, CodeRate::R1_2, 8, 120) == 14414,
          "wide OFDM window=8 timeout should derive from burst airtime, not the configured short SACK");
    CHECK(computeWideOFDMAckTimeoutMs(Modulation::DQPSK, CodeRate::R1_2, 8,
                                      w8_sack_delay) == 14414,
          "wide OFDM window=8 timeout should cover physical SACK holdoff");
    CHECK(computeWideOFDMAckTimeoutMs(Modulation::DQPSK, CodeRate::R1_2, 8, 120, 6) == 19022,
          "wide OFDM 6-CW ACK timeout should cover the longer burst");
    CHECK(computeWideOFDMAckTimeoutMs(Modulation::DQPSK, CodeRate::R1_2, 8, 120, 8) == 23630,
          "wide OFDM 8-CW ACK timeout should cover the longer burst");

    // The coherent wide window (16 frames, QPSK R2/3 and up): its ACK timeout covers the
    // physical burst plus the carrier-sensed ACK path at every frame length.
    const size_t coherent_window = ofdmWindowSize(Modulation::QPSK, CodeRate::R2_3);
    CHECK(coherent_window == kCoherentWideOFDMWindowFrames,
          "coherent QPSK R2/3 runs the coherent wide window");
    for (const int cw : {v2::kDefaultFixedFrameCodewords, 6, 8}) {
        const uint32_t timeout = computeWideOFDMAckTimeoutMs(
            Modulation::QPSK, CodeRate::R2_3, coherent_window,
            kCarrierSenseSackCoalesceMs, cw);
        const uint32_t min_ack_path =
            wideOFDMBurstAirtimeMs(Modulation::QPSK, CodeRate::R2_3, coherent_window, cw) +
            kCarrierSenseSackCoalesceMs +
            wideOFDMFrameTiming(Modulation::QPSK, CodeRate::R2_3, cw).ack_ms;
        CHECK(timeout >= min_ack_path,
              "wide OFDM coherent-window timeout should cover burst plus carrier-sensed ACK path");
    }

    auto d8psk = wideOFDMFrameTiming(Modulation::D8PSK, CodeRate::R1_2);
    CHECK(d8psk.data_symbols == 19, "D8PSK R1/2 wide OFDM data symbols");
    CHECK(d8psk.ack_symbols == 7, "D8PSK R1/2 wide OFDM ACK symbols");

    auto qam8 = wideOFDMFrameTiming(Modulation::QAM8, CodeRate::R1_2, 8);
    // FIXED-GRID BAND: R1/2 rides the sp8 grid -> 51 data carriers.
    // 8 CW x 648 bits / (3 b/sym x 51 carriers) = 34 data + 2 training = 36.
    CHECK(qam8.data_symbols == 36, "coherent 8PSK R1/2 8-CW wide OFDM data symbols");
    CHECK(qam8.ack_symbols == 7, "coherent 8PSK R1/2 wide OFDM ACK symbols");
}

void test_narrow_ofdm_timing_and_timeout() {
    // Coherent OFDM_NARROW: each rung's own pilot spacing on the 21 narrowband
    // carriers, as the waveform lays it out (sessions measured 74-symbol QPSK R1/2 frames and
    // 83-symbol QPSK R1/4 frames; the control frame is 23 symbols at the QPSK R1/4 profile).
    auto r12 = narrowOFDMFrameTiming(Modulation::QPSK, CodeRate::R1_2);
    CHECK(r12.data_symbols == 74, "narrow QPSK R1/2: 2 LTS + 2592/36 data symbols");
    CHECK(r12.data_ms == 3453, "narrow QPSK R1/2 data frame ms");
    CHECK(r12.ack_symbols == 23, "narrow control frame: 2 LTS + 648/32 (QPSK R1/4) symbols");
    CHECK(r12.ack_ms == 1073, "narrow control frame ms");
    auto r14 = narrowOFDMFrameTiming(Modulation::QPSK, CodeRate::R1_4);
    CHECK(r14.data_symbols == 83, "narrow QPSK R1/4: 2 LTS + 2592/32 data symbols (denser pilots)");
    CHECK(r14.data_ms > r12.data_ms, "the rate's pilot spacing changes the frame airtime");
    auto narrow_8cw = narrowOFDMFrameTiming(Modulation::QPSK, CodeRate::R1_2, 8);
    CHECK(narrow_8cw.data_ms > r12.data_ms,
          "narrow OFDM data duration should scale with fixed-frame CW count");

    // The anchor the timing budgets IS the narrowband preset's chirp (one source of truth).
    CHECK(kNarrowOFDMChirpDurationMs ==
              static_cast<uint32_t>(presets::narrowbandOFDM().chirp_duration_ms),
          "kNarrowOFDMChirpDurationMs matches presets::narrowbandOFDM()");
    // The ACK timeout covers the whole burst: chirp anchor (2 x 500 ms + 2 x 100 ms), the
    // descriptor (a control frame) and the window's frames, then the ACK turnaround and the
    // receiver's SACK hold. QPSK R1/2, window 3:
    //   tx_burst = 1200 + 1073 + 3 x 3453 = 12632
    //   timeout  = 12632 + 2 x 1073 + 120 + max(700, 1726) + 1500 = 18124 ms
    const uint32_t w1 = computeNarrowOFDMAckTimeoutMs(Modulation::QPSK, CodeRate::R1_2, 4, 1);
    const uint32_t w2 = computeNarrowOFDMAckTimeoutMs(Modulation::QPSK, CodeRate::R1_2, 4, 2);
    const uint32_t w3 = computeNarrowOFDMAckTimeoutMs(Modulation::QPSK, CodeRate::R1_2, 4, 3);
    CHECK(w1 == 11218, "window=1: 1200 + 1073 + 3453 + 2146 + 120 + 1726 + 1500");
    CHECK(w2 > w1, "window=2 timeout scales above window=1");
    CHECK(w3 == 18124, "window=3 covers anchor + descriptor + 3 frames");
    // A QPSK R1/4 burst is longer, and its timeout must cover it (a window sized for R1/2
    // frames expires ~0.4 s before the R1/4 ACK arrives).
    const uint32_t w3_r14 = computeNarrowOFDMAckTimeoutMs(Modulation::QPSK, CodeRate::R1_4, 4, 3);
    CHECK(w3_r14 >= kNarrowOFDMFullAnchorExtraMs + r14.ack_ms + 3 * r14.data_ms +
                       kToneBurstReceiverSackHoldMs,
          "R1/4 window=3 timeout covers its own burst and the SACK hold");
    CHECK(w3_r14 > w3, "a longer frame gets a longer timeout");
    CHECK(computeNarrowOFDMAckTimeoutMs(Modulation::QPSK, CodeRate::R1_2, 8) > w1,
          "narrow OFDM ACK timeout should scale with fixed-frame CW count");
}

void test_mc_dpsk_window_timing() {
    auto robust_low = mcDpskFrameTiming(Modulation::DBPSK, 8, 2048, 3);
    CHECK(robust_low.data_ms == 10752, "Robust-Low MC-DPSK 3-CW data timing");
    CHECK(robust_low.data_only_ms == 10368, "Robust-Low MC-DPSK data-only timing");
    CHECK(mcDpskBurstAirtimeMs(robust_low, 1) == 11952,
          "Robust-Low MC-DPSK physical burst timing");
    CHECK(mcDpskWindowSizeForTiming(robust_low) == 1,
          "Robust-Low MC-DPSK should keep window=1");

    auto robust_mid = mcDpskFrameTiming(Modulation::DBPSK, 8, 1024, 3);
    CHECK(robust_mid.data_ms == 5376, "Robust-Mid MC-DPSK 3-CW data timing");
    CHECK(robust_mid.data_only_ms == 5184, "Robust-Mid MC-DPSK data-only timing");
    CHECK(mcDpskBurstAirtimeMs(robust_mid, 3) == 16944,
          "Robust-Mid MC-DPSK window=3 physical burst timing");
    CHECK(mcDpskWindowSizeForTiming(robust_mid) == 3,
          "Robust-Mid MC-DPSK should use window=3");
    // BUG-MCDPSK-FILE-COMPLETION / ACK-COLLISION: the ACK RTO must budget the SAME receiver
    // tone-burst SACK hold the receiver applies (setToneBurstPartialSackDelayMs) AND the
    // receiver serial-decode round-trip, else the sender blind-resends before the measured
    // ~37.9 s rig RTT -> doubled airtime -> FINAL file chunk never reached -> never finalizes.
    const uint32_t rm_hold = std::max<uint32_t>(1500u, robust_mid.data_ms + 1000u);  // 6376
    const uint32_t rm_timeout =
        computeMCDPSKAckTimeoutMs(robust_mid, 3, rm_hold);
    // Covers the physical half-duplex RTT: sender TX + receiver serial decode + hold + ACK.
    CHECK(rm_timeout >= 2u * 3u * robust_mid.data_ms + robust_mid.ack_ms + rm_hold,
          "Robust-Mid ACK RTO must budget tx_burst + rx_decode + receiver SACK hold + ACK");
    // Must exceed the measured ~37.9 s rig RTT so the sender does not self-collide.
    CHECK(rm_timeout >= 40000u,
          "Robust-Mid ACK RTO must exceed the measured ~37.9 s half-duplex RTT");
    // REGRESSION: budgeting the real ~6.4 s hold yields a STRICTLY larger RTO than the old
    // 30 ms carrier-sense coalesce that under-budgeted the round-trip (the bug's origin).
    CHECK(rm_timeout > computeMCDPSKAckTimeoutMs(robust_mid, 3, kCarrierSenseSackCoalesceMs),
          "Real receiver hold must widen the RTO vs the old 30 ms coalesce (regression guard)");

    auto robust = mcDpskFrameTiming(Modulation::DQPSK, 8, 1024, 4);
    CHECK(robust.data_ms == 3691, "Robust MC-DPSK 4-CW data timing");
    CHECK(robust.data_only_ms == 3499, "Robust MC-DPSK data-only timing");
    CHECK(mcDpskBurstAirtimeMs(robust, 5) == 18887,
          "Robust MC-DPSK window=5 physical burst timing (airtime formula)");
    // #71: DQPSK is capped at the round-trip-safe window=3 (was 5). Window=5's ~18.9 s TX
    // burst made the ACK round-trip intermittently exceed the RTO -> blind-resend spiral
    // (rig @ MPG@9: 1/3 delivered); window=3 delivered 3/3 CRC-clean at ~2x DBPSK goodput.
    CHECK(mcDpskWindowSizeForTiming(robust) == 3,
          "Robust (DQPSK) MC-DPSK must cap at the round-trip-safe window=3, not 5");

    // The Standard rung runs Robust's geometry (DQPSK, 8 carriers, sps 1024, 4 codewords: every
    // MC-DPSK rung is at sps 1024); its timing is Robust's, pinned above.
    const auto standard_rung = ladderRungForId(LadderRungId::STANDARD);
    auto standard = mcDpskFrameTiming(standard_rung.modulation, standard_rung.num_carriers,
                                      standard_rung.samples_per_symbol, standard_rung.cw_count);
    CHECK(standard.data_ms == robust.data_ms, "Standard MC-DPSK 4-CW data timing");
    CHECK(standard.data_only_ms == robust.data_only_ms, "Standard MC-DPSK data-only timing");
    CHECK(mcDpskBurstAirtimeMs(standard, 5) == mcDpskBurstAirtimeMs(robust, 5),
          "Standard MC-DPSK window=5 physical burst timing (airtime formula)");
    CHECK(mcDpskWindowSizeForTiming(standard) == 3,
          "Standard (DQPSK) MC-DPSK must cap at the round-trip-safe window=3, not 5 (#71)");
    const uint32_t std_hold = std::max<uint32_t>(1500u, standard.data_ms + 1000u);
    const uint32_t std_timeout =
        computeMCDPSKAckTimeoutMs(standard, 3, std_hold);
    CHECK(std_timeout >= 18000u,
          "Standard MC-DPSK timeout should retain the conservative floor");
    CHECK(std_timeout >= 2u * 3u * standard.data_ms + standard.ack_ms + std_hold,
          "Standard MC-DPSK ACK RTO must budget tx_burst + rx_decode + hold + ACK");
}

void test_ofdm_profile_selection() {
    CHECK(isNearAwgnOFDM(0.00f, 25.0f), "near-AWGN threshold should include in-band SNR25");
    CHECK(isNearAwgnOFDM(kFadingAwgnMax - 0.01f, 25.0f),
          "near-AWGN is the AWGN class: just under kFadingAwgnMax");
    CHECK(!isNearAwgnOFDM(kFadingAwgnMax, 25.0f), "near-AWGN ends at kFadingAwgnMax");
    CHECK(!isNearAwgnOFDM(0.30f, 25.0f), "near-AWGN fading threshold is strict");
    CHECK(!isNearAwgnOFDM(0.00f, 24.9f), "near-AWGN in-band SNR threshold is strict");

    // The wideband ARQ window: the coherent wide window at rate >= R2/3, the conservative one
    // below it, the same for every coherent constellation. OFDM is coherent-only: a
    // non-coherent modulation gets the conservative window.
    CHECK(ofdmWindowSize(Modulation::QPSK, CodeRate::R1_4) == kWideOFDMWindowFrames,
          "coherent QPSK R1/4 keeps the conservative window");
    CHECK(ofdmWindowSize(Modulation::QPSK, CodeRate::R1_2) == kWideOFDMWindowFrames,
          "coherent QPSK R1/2 keeps the conservative window");
    CHECK(ofdmWindowSize(Modulation::QPSK, CodeRate::R2_3) == kCoherentWideOFDMWindowFrames,
          "coherent QPSK R2/3 runs the coherent wide window");
    CHECK(ofdmWindowSize(Modulation::QAM8, CodeRate::R3_4) == kCoherentWideOFDMWindowFrames,
          "coherent 8PSK R3/4 runs the coherent wide window");
    CHECK(ofdmWindowSize(Modulation::QAM16, CodeRate::R1_2) == kWideOFDMWindowFrames,
          "coherent 16QAM R1/2 keeps the conservative window");
    CHECK(ofdmWindowSize(Modulation::QAM16, CodeRate::R2_3) == kCoherentWideOFDMWindowFrames,
          "coherent 16QAM R2/3 runs the coherent wide window");
    CHECK(ofdmWindowSize(Modulation::QAM64, CodeRate::R3_4) == kCoherentWideOFDMWindowFrames,
          "coherent 64QAM R3/4 runs the coherent wide window");
    CHECK(ofdmWindowSize(Modulation::QPSK, CodeRate::R5_6) == kCoherentWideOFDMWindowFrames,
          "a forced coherent R5/6 runs the coherent wide window");
    CHECK(ofdmWindowSize(Modulation::DQPSK, CodeRate::R1_2) == kWideOFDMWindowFrames &&
              ofdmWindowSize(Modulation::D8PSK, CodeRate::R2_3) == kWideOFDMWindowFrames,
          "a non-coherent modulation never widens the OFDM window");
    CHECK(kCoherentWideOFDMWindowFrames <= kToneBurstAckWindowCapFrames,
          "the coherent wide window stays SACK-addressable");

    CHECK(kCarrierSenseSackCoalesceMs == 30,
          "OFDM SACK policy should use a small coalescing timer, not burst-tail guessing");
}

// The waveform the channel SNR picks (the connect pick's and negotiateMode's input).
WaveformMode byChannel(float channel_db, float fading) {
    return isOFDMMode(selectLadderRungOnChannel(channel_db, fading).waveform) ? WaveformMode::OFDM_CHIRP
                                                                              : WaveformMode::MC_DPSK;
}

void test_negotiated_mode_selection() {
    const uint8_t all = ModeCapabilities::ALL;
    CHECK(selectNegotiatedMode(all, all, WaveformMode::MC_DPSK, WaveformMode::AUTO,
                               WaveformMode::AUTO, byChannel(20.0f, 0.0f)) == WaveformMode::MC_DPSK,
          "remote explicit preference should win when common");

    // OFDM_NARROW (coherent OFDM): a station that
    // heard a narrowband chirp keeps the session narrowband, and a CONNECT that asks for it
    // gets it.
    CHECK(selectNegotiatedMode(all, all, WaveformMode::AUTO, WaveformMode::OFDM_NARROW,
                               WaveformMode::OFDM_CHIRP, byChannel(20.0f, 0.0f)) == WaveformMode::OFDM_NARROW,
          "narrowband override selects OFDM_NARROW");
    CHECK(selectNegotiatedMode(all, all, WaveformMode::OFDM_NARROW, WaveformMode::AUTO,
                               WaveformMode::AUTO, byChannel(20.0f, 0.0f)) == WaveformMode::OFDM_NARROW,
          "a CONNECT that prefers OFDM_NARROW gets it");
    // An automatic session never lands on narrowband: the auto pick is MC-DPSK or wideband.
    for (float snr : {0.0f, 5.0f, 10.0f, 20.0f, 30.0f}) {
        for (float fading : {0.0f, 0.5f, 1.0f}) {
            CHECK(selectNegotiatedMode(all, all, WaveformMode::AUTO, WaveformMode::AUTO,
                                       WaveformMode::AUTO, byChannel(snr, fading)) !=
                      WaveformMode::OFDM_NARROW,
                  "an automatic negotiation never picks OFDM_NARROW");
        }
    }

    CHECK(selectNegotiatedMode(all, all, WaveformMode::AUTO, WaveformMode::AUTO,
                               WaveformMode::OFDM_CHIRP, byChannel(20.0f, 0.0f)) == WaveformMode::OFDM_CHIRP,
          "local preference should win when common");

    CHECK(selectNegotiatedMode(all, ModeCapabilities::MC_DPSK, WaveformMode::AUTO,
                               WaveformMode::AUTO, WaveformMode::AUTO, byChannel(20.0f, 0.0f)) == WaveformMode::MC_DPSK,
          "fallback should select common maintained mode when recommendation unavailable");

    CHECK(selectNegotiatedMode(0, ModeCapabilities::MC_DPSK, WaveformMode::AUTO,
                               WaveformMode::AUTO, WaveformMode::AUTO, byChannel(20.0f, 0.0f)) == WaveformMode::MC_DPSK,
          "no common modes should fall back to MC-DPSK (universal floor), never OFDM_COX");
}

// THE PICK ON THE CHANNEL SNR (INV-SNR-SCALE-001): OFDM at the measured crossovers on the dial, the
// MC-DPSK rungs at theirs, every OFDM rung judged at its own data span's SNR.
void test_channel_snr_pick() {
    const float awgn = 0.0f, good = 0.4f, moderate = 0.9f;
    CHECK(!isOFDMMode(selectLadderRungOnChannel(kOfdmChannelFloorAwgnDb - 0.05f, awgn).waveform) &&
              isOFDMMode(selectLadderRungOnChannel(kOfdmChannelFloorAwgnDb, awgn).waveform),
          "AWGN: OFDM from the measured 0.5 dB crossover on the dial");
    CHECK(!isOFDMMode(selectLadderRungOnChannel(kOfdmChannelFloorFadingDb - 0.05f, good).waveform) &&
              isOFDMMode(selectLadderRungOnChannel(kOfdmChannelFloorFadingDb, good).waveform),
          "fading: OFDM from the measured 0.5 dB crossover");
    CHECK(!isOFDMMode(selectLadderRungOnChannel(kOfdmChannelFloorModerateDb - 0.05f, moderate).waveform) &&
              isOFDMMode(selectLadderRungOnChannel(kOfdmChannelFloorModerateDb, moderate).waveform),
          "Moderate (the coherence verdict's class): OFDM from 11.5 dB");
    CHECK(selectLadderRungOnChannel(-11.05f, awgn).id == LadderRungId::ROBUST_LOW &&
              selectLadderRungOnChannel(-11.0f, awgn).id == LadderRungId::ROBUST_MID &&
              selectLadderRungOnChannel(-12.05f, good).id == LadderRungId::ROBUST_LOW &&
              selectLadderRungOnChannel(-12.0f, good).id == LadderRungId::ROBUST_MID,
          "16-FSK below the 16-FSK / 16-FSK-F crossover (AWGN -11, fading -12 dB), 16-FSK-F above");
    for (float c = -20.0f; c < kOfdmChannelFloorAwgnDb; c += 0.25f) {
        const LadderRungId id = selectLadderRungOnChannel(c, awgn).id;
        if (id != LadderRungId::ROBUST_LOW && id != LadderRungId::ROBUST_MID) {
            CHECK(false, "below the OFDM floor the connect pick is 16-FSK or 16-FSK-F, never DQPSK");
            break;
        }
    }

    // Each OFDM rung at its own data span: the picked rung's data clears its anchor, no faster rung's
    // does, and the pick never gets slower as the channel improves.
    for (const float fading : {awgn, good, moderate}) {
        const int cls = static_cast<int>(classifyFading(fading));
        double last_bits = 0.0;
        bool ok = true, monotone = true;
        for (float c = 0.0f; c <= 45.0f; c += 0.25f) {
            Modulation mod = Modulation::AUTO;
            CodeRate rate = CodeRate::AUTO;
            recommendDataModeOnChannel(c, WaveformMode::OFDM_CHIRP, mod, rate, fading);
            const OfdmDataSnrOnChannel data{c, false};
            bool past_pick = false;
            for (const auto& r : kWideCoherentLadder) {
                const bool clears = data(r.mod, r.rate) >= r.min_snr_db[cls];
                if (r.mod == mod && r.rate == rate) {
                    past_pick = true;
                    if (!clears && !(mod == Modulation::QPSK && rate == CodeRate::R1_4)) ok = false;
                } else if (!past_pick && clears) {
                    ok = false;  // a faster rung cleared its anchor
                }
            }
            const double bits = getBitsPerSymbol(mod) * ofdmCodeRateValue(rate);
            if (bits + 1e-9 < last_bits) monotone = false;
            last_bits = bits;
        }
        CHECK(ok, "the OFDM rung on the channel: the fastest whose own data clears its anchor");
        CHECK(monotone, "the OFDM rung on the channel never gets slower as the channel improves");
    }
    // A worked point: AWGN at 20 dB on the dial. 8PSK R2/3's data rides 4.82 dB under the peak:
    // 20 + 1.29 - 4.82 = 16.5 dB clears its 16 dB anchor.
    {
        Modulation mod = Modulation::AUTO;
        CodeRate rate = CodeRate::AUTO;
        recommendDataModeOnChannel(20.0f, WaveformMode::OFDM_CHIRP, mod, rate, awgn);
        CHECK(mod == Modulation::QAM8 && rate == CodeRate::R2_3, "AWGN 20 dB on the dial: 8PSK R2/3");
        recommendDataModeOnChannel(19.0f, WaveformMode::OFDM_CHIRP, mod, rate, awgn);
        CHECK(mod == Modulation::QPSK && rate == CodeRate::R3_4,
              "AWGN 19 dB: 8PSK R2/3's data reads 15.5 dB, under its anchor -> QPSK R3/4");
    }
    // No channel measured: the floor rung.
    {
        Modulation mod = Modulation::AUTO;
        CodeRate rate = CodeRate::AUTO;
        recommendDataModeOnChannel(std::numeric_limits<float>::quiet_NaN(), WaveformMode::OFDM_CHIRP, mod,
                                   rate, awgn);
        CHECK(mod == Modulation::QPSK && rate == CodeRate::R1_4, "no channel SNR: the QPSK R1/4 floor rung");
    }
}

void test_auto_data_mode_boundaries() {
    const uint8_t all = ModeCapabilities::ALL;
    Modulation mod = Modulation::AUTO;
    CodeRate rate = CodeRate::AUTO;

    WaveformMode waveform = selectNegotiatedMode(
        all, all, WaveformMode::AUTO, WaveformMode::AUTO, WaveformMode::AUTO, byChannel(20.0f, 0.30f));
    CHECK(waveform == WaveformMode::OFDM_CHIRP,
          "GOOD fading SNR20 auto-negotiates OFDM_CHIRP");
    recommendDataMode(20.0f, waveform, mod, rate, 0.30f);
    // Anchors measured on ITU Good fading: 16QAM R2/3 at 20 dB measures 51.4% FER and never
    // beats 8PSK R2/3 in 16-24 dB, so its anchor is G26; 8PSK R2/3 sits at G17 (its measured
    // crossover vs QPSK R3/4). Good@20 therefore selects 8PSK R2/3.
    CHECK(mod == Modulation::QAM8, "GOOD fading SNR20 auto -> 8PSK (measured best rung on fading)");
    CHECK(rate == CodeRate::R2_3, "GOOD fading SNR20 auto -> 8PSK R2/3 (G17 anchor, measured crossover)");

    // fading 0.79 is MODERATE class (>= kFadingGoodMax 0.76). R2/3 is ENABLED on moderate at >= 20 dB
    // (measured: genuine moderate R2/3 9/9 PASS @20-24 dB) — so a moderate-classified
    // channel at SNR20 gets R2/3, not R1/2. This SOFTENS the Good/Moderate cliff: a
    // good channel misclassified as moderate costs 1 rung (R3/4->R2/3) instead of 2.
    recommendDataMode(20.0f, waveform, mod, rate, 0.79f);
    CHECK(mod == Modulation::QPSK && rate == CodeRate::R2_3,
          "moderate (fading 0.79) at SNR20 selects QPSK R2/3 — softened cliff (measured 2026-06-09)");

    recommendDataMode(19.8f, waveform, mod, rate, 0.50f);
    CHECK(mod == Modulation::QAM8 && rate == CodeRate::R2_3,
          "GOOD fading 19.8 -> QAM8 R2/3 (G19 anchor; default ladder = psk8-exp 2026-07-05)");

    recommendDataMode(15.0f, waveform, mod, rate, 0.50f);
    CHECK(mod == Modulation::QPSK && rate == CodeRate::R2_3,
          "GOOD fading at the R2/3 gate (>=15) selects QPSK R2/3");

    recommendDataMode(14.9f, waveform, mod, rate, 0.50f);
    CHECK(mod == Modulation::QPSK && rate == CodeRate::R1_2,
          "GOOD fading just under the R2/3 gate selects coherent QPSK R1/2");

    waveform = selectNegotiatedMode(
        all, all, WaveformMode::AUTO, WaveformMode::AUTO, WaveformMode::AUTO, byChannel(16.9f, 0.30f));
    CHECK(waveform == WaveformMode::OFDM_CHIRP,
          "GOOD fading SNR16.9 remains above the OFDM floor");
    recommendDataMode(16.9f, waveform, mod, rate, 0.30f);
    CHECK(mod == Modulation::QPSK,
          "GOOD fading SNR16.9 selects coherent QPSK");
    CHECK(rate == CodeRate::R2_3,
          "GOOD fading SNR16.9 is above the R2/3 gate (>=15)");

    waveform = selectNegotiatedMode(
        all, all, WaveformMode::AUTO, WaveformMode::AUTO, WaveformMode::AUTO, byChannel(ofdmChannelFloorDb(1) - 0.1f, 0.30f));
    CHECK(waveform == WaveformMode::MC_DPSK,
          "GOOD fading below the OFDM entry floor keeps MC-DPSK");
    recommendDataMode(9.9f, waveform, mod, rate, 0.30f);
    CHECK(mod == Modulation::DQPSK && rate == CodeRate::R1_4,
          "MC-DPSK floor still uses DQPSK R1/4");

    waveform = selectNegotiatedMode(
        all, all, WaveformMode::AUTO, WaveformMode::AUTO, WaveformMode::AUTO, byChannel(20.0f, 0.05f));
    CHECK(waveform == WaveformMode::OFDM_CHIRP,
          "AWGN SNR20 auto-negotiates OFDM_CHIRP");
    recommendDataMode(20.0f, waveform, mod, rate, 0.05f);
    // QAM8 R3/4 is auto-disabled (AWGN-only anchor, fading-poisonous).
    CHECK(mod == Modulation::QAM8 && rate == CodeRate::R2_3,
          "AWGN SNR20 selects QAM8 R2/3 (top enabled AWGN rung)");

    waveform = selectNegotiatedMode(
        all, all, WaveformMode::AUTO, WaveformMode::AUTO, WaveformMode::AUTO, byChannel(20.0f, 0.90f));
    CHECK(waveform == WaveformMode::OFDM_CHIRP,
          "Moderate fading SNR20 auto-negotiates OFDM_CHIRP");
    recommendDataMode(20.0f, waveform, mod, rate, 0.90f);
    CHECK(mod == Modulation::QPSK && rate == CodeRate::R2_3,
          "Moderate fading SNR20 selects coherent QPSK R2/3 (enabled 2026-06-09, softened cliff)");

    // No Poor class (R25, INV-FADING-CLASS-001): an index above 1.10 negotiates as Moderate.
    waveform = selectNegotiatedMode(
        all, all, WaveformMode::AUTO, WaveformMode::AUTO, WaveformMode::AUTO, byChannel(20.0f, 1.20f));
    CHECK(waveform == WaveformMode::OFDM_CHIRP,
          "an index of 1.20 at SNR 20 negotiates as Moderate: OFDM_CHIRP (no Poor class)");
}

void test_recommend_cw_count() {
    // Wide OFDM: rate-based promotion (R1/2, R2/3, R3/4 → 8; R1/4 → 4).
    CHECK(recommendCWCount(CodeRate::R1_2, WaveformMode::OFDM_CHIRP) == 8,
          "wide R1/2 → 8 (the +50% throughput win)");
    CHECK(recommendCWCount(CodeRate::R2_3, WaveformMode::OFDM_CHIRP) == 8,
          "wide R2/3 → 8");
    CHECK(recommendCWCount(CodeRate::R3_4, WaveformMode::OFDM_CHIRP) == 8,
          "wide R3/4 → 8");
    CHECK(recommendCWCount(CodeRate::R1_4, WaveformMode::OFDM_CHIRP) ==
              v2::kDefaultFixedFrameCodewords,
          "wide R1/4 stays at default 4 (low-SNR robustness)");

    // OFDM_NARROW: 8 codewords per frame on every rung, two frames per burst - the burst keeps
    // its 16 codewords (airtime unchanged), each frame is one longer turbo codeword
    // (kNarrowOFDMBurstCodewords: measured lower FER on AWGN and ITU Good).
    for (auto rate : {CodeRate::R1_4, CodeRate::R1_2, CodeRate::R2_3, CodeRate::R3_4}) {
        CHECK(recommendCWCount(rate, WaveformMode::OFDM_NARROW) == kNarrowOFDMFrameCodewords,
              "narrow frames carry kNarrowOFDMFrameCodewords");
    }
    CHECK(kNarrowOFDMFrameCodewords == 8 && narrowOFDMBurstFrames(8) == 2,
          "a narrow burst is two 8-codeword frames");
    CHECK(narrowOFDMBurstFrames(4) == 4 && narrowOFDMBurstFrames(16) == 2 &&
              narrowOFDMBurstFrames(11) == 2 && narrowOFDMBurstFrames(0) == 1,
          "two frames per burst from the default size up; a smaller forced frame keeps 16 codewords");
    for (int cw : {2, 4, 8, 11, 13, 16}) {
        CHECK(narrowOFDMArqWindowFrames(cw) == 2 * narrowOFDMBurstFrames(cw),
              "the ARQ window holds a burst of holes plus a burst of new frames");
    }
    // A forced 1-codeword frame (ULTRA_FRAME_CW=1): a 16-frame burst; two of them would pass the
    // tone ACK's 16-bit frame mask, so the window is the mask (one burst).
    CHECK(narrowOFDMBurstFrames(1) == 16 &&
              narrowOFDMArqWindowFrames(1) == kToneBurstAckWindowCapFrames,
          "the 1-codeword narrow window is capped at the tone-ACK frame mask");
    for (int cw = v2::kMinFixedFrameCodewords; cw <= v2::kMaxFixedFrameCodewords; ++cw) {
        CHECK(narrowOFDMArqWindowFrames(cw) <= kToneBurstAckWindowCapFrames &&
                  narrowOFDMArqWindowFrames(cw) >= narrowOFDMBurstFrames(cw),
              "every narrow window fits the tone-ACK frame mask and holds a whole burst");
    }
    // The dense constellations keep the 8PSK frame's airtime: 8 codewords x bits / 3.
    CHECK(recommendCWCount(Modulation::QAM8, CodeRate::R2_3, WaveformMode::OFDM_NARROW) == 8 &&
              recommendCWCount(Modulation::QPSK, CodeRate::R3_4, WaveformMode::OFDM_NARROW) == 8 &&
              recommendCWCount(Modulation::QAM16, CodeRate::R3_4, WaveformMode::OFDM_NARROW) == 11 &&
              recommendCWCount(Modulation::QAM32, CodeRate::R2_3, WaveformMode::OFDM_NARROW) == 13 &&
              recommendCWCount(Modulation::QAM64, CodeRate::R2_3, WaveformMode::OFDM_NARROW) == 16,
          "500 Hz frame size per constellation (airtime-normalized)");
    // The ceiling: 8PSK R2/3 while the channel fades, the whole ladder while it holds still.
    // The handshake timers' 500 Hz profile is the narrowband MC-DPSK preset (BUG-NARROW-HANDSHAKE-
    // AIRTIME-MODEL): carriers, symbol length and chirp pinned to mc_dpsk_presets::narrowband().
    {
        const auto nb = ultra::mc_dpsk_presets::narrowband();
        CHECK(kNarrowMCDPSKControlCarriers == nb.num_carriers &&
                  kNarrowMCDPSKControlSamplesPerSymbol == nb.samples_per_symbol &&
                  kNarrowMCDPSKChirpMs == static_cast<uint32_t>(nb.chirp_duration_ms),
              "narrowband handshake airtime constants match the narrowband MC-DPSK preset");
        CHECK(kNarrowMCDPSKDualChirpPreambleMs == 2200,
              "narrowband dual-chirp preamble: two 1000 ms chirps + the wideband's gaps");
    }
    // Within-frame steadiness: a 1 dB amplitude dip inside a frame (CV 0.109) is the bound.
    CHECK(steadyMaxTemporalCv() > 0.10f && steadyMaxTemporalCv() < 0.115f,
          "within-frame bound = the temporal CV of a 1 dB amplitude dip");
    CHECK(withinFrameSteady(0.062f) && withinFrameSteady(0.0f),
          "AWGN frames (measured max 0.062) are within-frame steady");
    CHECK(!withinFrameSteady(0.22f) && !withinFrameSteady(0.32f),
          "ITU Good (median 0.22) and Moderate (min 0.32) frames are not");
    CHECK(!withinFrameSteady(-1.0f), "an unmeasured frame proves nothing");
    CHECK(narrowRungCap(false) == ultra::protocol::kRungIdxQam8R23 &&
              narrowRungCap(true) == ultra::protocol::kRungIdxQam64R34,
          "500 Hz ceiling opens only on a steady channel");
    const float bound = steadyEvmSpreadBoundDb(Modulation::QAM8, 8);
    CHECK(bound > 0.45f && bound < 0.6f,
          "steadiness bound ~5 sigmas of a 1728-cell EVM estimate (~0.52 dB)");

    CHECK(recommendCWCount(Modulation::DBPSK, CodeRate::R1_4, WaveformMode::MC_DPSK) == 3,
          "Robust-Low MC-DPSK DBPSK uses 3-CW variable frames");
    CHECK(recommendCWCount(Modulation::DQPSK, CodeRate::R1_4, WaveformMode::MC_DPSK) ==
              v2::kDefaultFixedFrameCodewords,
          "standard MC-DPSK DQPSK keeps the legacy CW count");
    CHECK(recommendCWCount(Modulation::DBPSK, CodeRate::R1_4, WaveformMode::OFDM_CHIRP) ==
              v2::kDefaultFixedFrameCodewords,
          "DBPSK does not alter OFDM CW policy");

    // ITU-R F.1487 Good = 0.1 Hz Doppler -> Clarke Tc = 0.423/fD ~= 4230 ms.
    // (0.5 Hz is the Moderate value, not Good.)
    CHECK(coherenceTimeMsForDoppler(kGoodHFDesignDopplerHz) == 4230,
          "Good-HF design Doppler (0.1 Hz) gives ~4230 ms Clarke coherence time");
    CHECK(coherenceTimeMsForDoppler(kModerateHFDesignDopplerHz) == 846,
          "Moderate-HF design Doppler (0.5 Hz) gives ~846 ms Clarke coherence time");
    // Good coherent QPSK R2/3 (fading_index ~0.50): a cw=8 frame (~1392 ms) fits the
    // ~4230 ms Good coherence, so it keeps the full 8-CW throughput geometry.
    CHECK(recommendCWCountForChannel(Modulation::QPSK, CodeRate::R2_3,
                                     WaveformMode::OFDM_CHIRP, 0.50f, 20.0f) == 8,
          "Good coherent QPSK R2/3 keeps cw=8 inside the true Good coherence time");
    // Moderate (fading_index ~0.90): 0.5 Hz -> 846 ms coherence caps cw=8 (1272 ms at sp8)
    // down to cw=5 (816 ms, fits) so a single fade event cannot take the whole frame. (The R2/3
    // sp8 pilot grid keeps the frame short enough for 5 CW inside coherence.)
    CHECK(recommendCWCountForChannel(Modulation::QPSK, CodeRate::R2_3,
                                     WaveformMode::OFDM_CHIRP, 0.90f, 20.0f) == 5,
          "Moderate coherent QPSK R2/3 caps frame length inside coherence time");
    CHECK(recommendCWCountForChannel(Modulation::QPSK, CodeRate::R2_3,
                                     WaveformMode::OFDM_CHIRP, 0.0f, 27.0f) == 8,
          "near-AWGN coherent QPSK keeps the throughput CW count");
    CHECK(recommendCWCountForChannel(Modulation::DQPSK, CodeRate::R2_3,
                                     WaveformMode::OFDM_CHIRP, 0.50f, 20.0f) == 8,
          "differential OFDM keeps deterministic CW policy");
    CHECK(recommendCWCountForFading(Modulation::QPSK, CodeRate::R2_3,
                                    WaveformMode::OFDM_CHIRP, 0.50f) == 8,
          "SNR-free Good-channel CW refinement matches production geometry");
    CHECK(recommendCWCountForFading(Modulation::QPSK, CodeRate::R2_3,
                                    WaveformMode::OFDM_CHIRP, 0.90f) == 5,
          "SNR-free Moderate-channel CW refinement keeps the coherence cap");
}

void test_candidate_specific_burst_geometry() {
    constexpr uint32_t kBaseCeilingMs = 8600;
    const int qpsk_r14_cw = recommendCWCount(
        Modulation::QPSK, CodeRate::R1_4, WaveformMode::OFDM_CHIRP);
    const int qpsk_r12_cw = recommendCWCount(
        Modulation::QPSK, CodeRate::R1_2, WaveformMode::OFDM_CHIRP);
    const int qam8_r23_cw = recommendCWCount(
        Modulation::QAM8, CodeRate::R2_3, WaveformMode::OFDM_CHIRP);

    CHECK(wideOFDMBurstFrameBudget(Modulation::QPSK, CodeRate::R1_4,
                                   qpsk_r14_cw, 8, kBaseCeilingMs) == 8,
          "QPSK R1/4 candidate fits eight short frames at the base ceiling");
    CHECK(wideOFDMBurstFrameBudget(Modulation::QPSK, CodeRate::R1_2,
                                   qpsk_r12_cw, 8, kBaseCeilingMs) == 5,
          "QPSK R1/2 candidate fits five normalized frames at the base ceiling");
    CHECK(wideOFDMBurstFrameBudget(Modulation::QAM8, CodeRate::R2_3,
                                   qam8_r23_cw, 16, kBaseCeilingMs) == 5,
          "8PSK R2/3 candidate fits five normalized frames at the base ceiling");
    CHECK(wideOFDMBurstFrameBudget(
              Modulation::QAM8, CodeRate::R2_3, qam8_r23_cw, 16,
              kBaseCeilingMs, kWideOFDMFullAnchorExtraMs) == 4,
          "8PSK full-anchor repair fits only four frames at the base ceiling");

    CHECK(burstAirtimeCeilingMs(Modulation::QPSK, CodeRate::R1_2, 2) ==
              kBaseCeilingMs,
          "clean QPSK delivery does not bypass the default dense-rung escalation gate");
    const uint32_t dense_ceiling = burstAirtimeCeilingMs(
        Modulation::QAM8, CodeRate::R2_3, 2);
    CHECK(dense_ceiling == 11500,
          "two clean groups earn the production dense-rung ceiling");
    CHECK(wideOFDMBurstFrameBudget(Modulation::QAM8, CodeRate::R2_3,
                                   qam8_r23_cw, 16, dense_ceiling) == 8,
          "the escalated 8PSK candidate fits eight frames, not observed-M frames");
    CHECK(wideOFDMBurstFrameBudget(
              Modulation::QAM8, CodeRate::R2_3, qam8_r23_cw, 16,
              dense_ceiling, kWideOFDMFullAnchorExtraMs) == 7,
          "the escalated full-anchor repair fits seven frames, not eight");

    // Receiver-local fading is not part of a tone-ACK rate command.  In the fixed04
    // hardware transfer the Mac classified its side Moderate and used CW=5 to price
    // QPSK R2/3, while the Pi's next descriptor truthfully announced CW=8.  That made
    // the selector log candidate_N=9 for a physical sender that could fit only N=5.
    const int receiver_local_moderate_cw = recommendCWCountForFading(
        Modulation::QPSK, CodeRate::R2_3, WaveformMode::OFDM_CHIRP, 0.90f);
    const int wire_default_candidate_cw = receiverRateCommandCandidateCWCount(
        Modulation::QPSK, CodeRate::R2_3, WaveformMode::OFDM_CHIRP);
    CHECK(receiver_local_moderate_cw == 5,
          "Moderate receiver-local fading still refines its own sender geometry to CW=5");
    CHECK(wire_default_candidate_cw == 8,
          "receiver-issued rate command prices the peer-independent CW=8 baseline");
    CHECK(wideOFDMBurstFrameBudget(Modulation::QPSK, CodeRate::R2_3,
                                   receiver_local_moderate_cw, 16,
                                   kBaseCeilingMs) == 9,
          "fixed04 regression control reproduces the impossible local CW=5/N=9 quote");
    CHECK(wideOFDMBurstFrameBudget(Modulation::QPSK, CodeRate::R2_3,
                                   wire_default_candidate_cw, 16,
                                   kBaseCeilingMs) == 5,
          "rate-command counterfactual matches the sender's fixed04 CW=8/N=5 geometry");
}

// The burst-transport ACK deadline (unifiedBurstAckTimeoutMs) must NEVER fire before
// the receiver can realistically return its tone-burst group-ACK, for EVERY mod/rate/cw/frame. The
// half-duplex peer can only ACK after: burst fully on air (real-time airtime) + its deliberate
// SACK-coalesce holdoff + LDPC decode + ack-return airtime. The failure this guards: a formula
// that omits the receiver's SACK holdoff times a full cw8 burst out ~1-2 s early and resends the
// whole group though most frames decoded and the ACK is in flight.
void test_unified_burst_ack_timeout() {
    const Modulation mods[] = {Modulation::DQPSK, Modulation::QPSK,
                               Modulation::QAM8, Modulation::QAM16};
    const CodeRate rates[] = {CodeRate::R1_4, CodeRate::R1_2,
                              CodeRate::R2_3, CodeRate::R3_4};
    const int cws[] = {1, 4, 5, 6, 8};
    const size_t frame_counts[] = {1, 3, 5, 8, 16};
    const Modulation control_mod = Modulation::DQPSK;  // robust control (matches production)
    const uint32_t cfg_sack = kCarrierSenseSackCoalesceMs;
    int cells = 0;
    bool all_cover = true;
    for (Modulation m : mods)
        for (CodeRate r : rates)
            for (int cw : cws)
                for (size_t f : frame_counts) {
                    const uint32_t to = unifiedBurstAckTimeoutMs(
                        m, r, cw, f, control_mod, cfg_sack);
                    const size_t frames = std::max<size_t>(1, f);
                    // Hard lower bound the deadline MUST cover
                    // (BUG-ACK-TIMEOUT-DOUBLECOUNT): the receiver cannot respond
                    // later than (burst on air) + (its group-timeout fast-NACK budget:
                    // remaining-airtime/2 + 3000 ms — rig-calibrated: the clean-path
                    // SACK hold measured 0-1 ms over 124 groups) + (1-CW ack return).
                    // decode margin / turnaround slack are headroom on top.
                    const uint32_t burst =
                        wideOFDMBurstAirtimeMs(m, r, frames, cw);
                    const uint32_t data_ms =
                        wideOFDMFrameTiming(m, r, cw).data_ms;
                    const uint32_t rx_response =
                        (frames > 1 ? static_cast<uint32_t>(
                                          (frames - 1) *
                                          static_cast<size_t>(data_ms) / 2)
                                    : 0u) +
                        3000u;
                    const uint32_t ack_ret =
                        wideOFDMFrameTiming(control_mod, CodeRate::R1_4).ack_ms;
                    const uint32_t required = burst + rx_response + ack_ret;
                    if (to < required) all_cover = false;
                    ++cells;
                }
    CHECK(cells == 4 * 4 * 5 * 5, "burst ACK timeout matrix fully swept");
    CHECK(all_cover,
          "unified burst ACK timeout must cover burst airtime + the receiver's fast-NACK "
          "response budget + ack return for EVERY mod/rate/cw/frame");

    // DOUBLECOUNT regression: the deadline must be COHERENT, not padded — for the
    // QPSK R2/3 cw8 g5 geometry it must sit well below a ~24.5 s double-counted
    // value while still covering the required floor above.
    CHECK(unifiedBurstAckTimeoutMs(Modulation::QPSK, CodeRate::R2_3, 8, 5,
                                   control_mod, cfg_sack) < 20000,
          "burst ACK deadline must not double-count burst airtime (was ~24.5 s pre-fix)");

    // E5 regression: the exact live case (QPSK R2/3, cw8, 5-frame burst). Pre-06-19 the
    // deadline fired before the receiver's in-flight SACK and resent seq63-67 prematurely. The
    // deadline must exceed burst airtime + the worst receiver response (fast-NACK budget).
    const uint32_t e5_to = unifiedBurstAckTimeoutMs(
        Modulation::QPSK, CodeRate::R2_3, 8, 5, control_mod, cfg_sack);
    const uint32_t e5_burst =
        wideOFDMBurstAirtimeMs(Modulation::QPSK, CodeRate::R2_3, 5, 8);
    const uint32_t e5_data_ms =
        wideOFDMFrameTiming(Modulation::QPSK, CodeRate::R2_3, 8).data_ms;
    const uint32_t e5_rx_response =
        static_cast<uint32_t>(4 * static_cast<size_t>(e5_data_ms) / 2) + 3000u;
    CHECK(e5_to > e5_burst + e5_rx_response,
          "E5: QPSK R2/3 cw8 5-frame burst deadline must exceed burst airtime + the "
          "receiver's fast-NACK response budget");

    // NARROW path shares the bug: computeNarrowOFDMAckTimeoutMs previously omitted the 1500 ms
    // receiver tone-burst SACK hold and went 0.3-1.5 s short for QPSK/8PSK/QAM16 at window=3. The
    // deadline must cover window burst airtime + the receiver hold + the ack turnaround, every
    // narrow mod/cw/window. (Narrow's tone-burst listen window already floors to getAckTimeout
    // because isOFDMMode(OFDM_NARROW) is true, so the timeout fix is sufficient here.)
    // Every coherent narrow rung (its own pilot spacing), CW count and window: the timeout covers
    // the chirp anchor, the descriptor, the window's frames, the ACK turnaround and the hold.
    const std::pair<Modulation, CodeRate> narrow_rungs[] = {
        {Modulation::QPSK, CodeRate::R1_4}, {Modulation::QPSK, CodeRate::R1_2},
        {Modulation::QPSK, CodeRate::R3_4}, {Modulation::QAM8, CodeRate::R2_3},
        {Modulation::QAM16, CodeRate::R1_2}, {Modulation::QAM16, CodeRate::R3_4},
        {Modulation::QAM32, CodeRate::R2_3}};
    const int narrow_cws[] = {1, 4, 8};
    const size_t narrow_windows[] = {1, 2, 3};
    bool narrow_cover = true;
    for (const auto& [m, r] : narrow_rungs)
        for (int cw : narrow_cws)
            for (size_t w : narrow_windows) {
                const uint32_t to = computeNarrowOFDMAckTimeoutMs(m, r, cw, w);
                const OFDMFrameTiming t = narrowOFDMFrameTiming(m, r, cw);
                const uint32_t required =
                    kNarrowOFDMFullAnchorExtraMs + t.ack_ms +
                    static_cast<uint32_t>(w) * t.data_ms +
                    kToneBurstReceiverSackHoldMs + 2 * t.ack_ms;
                if (to < required) narrow_cover = false;
            }
    CHECK(narrow_cover,
          "narrow OFDM ACK timeout must cover anchor + descriptor + window burst + 1500ms "
          "receiver SACK hold + ack turnaround for every narrow rung/cw/window");
    // The receiver hold is actually budgeted (the fix): the deadline includes >= the 1500 ms hold.
    CHECK(computeNarrowOFDMAckTimeoutMs(Modulation::QAM16, CodeRate::R3_4, 4, 3) >
              3u * narrowOFDMFrameTiming(Modulation::QAM16, CodeRate::R3_4, 4).data_ms +
                  kToneBurstReceiverSackHoldMs,
          "narrow QAM16 win=3 deadline must exceed burst + receiver SACK hold (the live short case)");
}

// The fading basis only stands with a physical measurement to bound it
// (boundByPhysicalEvidenceDb). Checks of the basis MATH pass this one, high enough never to bind.
constexpr float kNonBindingPhysicalDb = 60.0f;

// The fading index classes AWGN or fading only (fadingIndexClassInput, measured 2026-12-06: the
// current estimators read ITU Good and Moderate alike). A reading above the Good boundary is the
// upper tail of any fading channel and enters as the representative Good channel; Moderate is the
// Doppler-coherence verdict's. The Moderate saturation bound this test used to pin is gone with
// it: no entry reading classes Moderate, and the Good class's affine basis already carries the
// saturated MPM@20 reading into OFDM.
void test_fading_index_classes() {
    // A single faded 16-FSK CONNECT reading 0.99 (TNC Good 5 dB s42, 2026-12-06) is Good, not Moderate.
    CHECK(entryClassificationFadingIndex(0.99f, 1) == kRepresentativeGoodFadingIndex,
          "one reading above the Good boundary enters as the representative Good channel");
    CHECK(entryClassificationFadingIndex(1.50f, 1) == kRepresentativeGoodFadingIndex,
          "the index alone never classes Poor either");
    CHECK(classifyChannel(entryClassificationFadingIndex(0.05f, 1)) == ChannelClassification::AWGN,
          "AWGN stays AWGN (the axis the index does resolve)");
    CHECK(classifyChannel(entryClassificationFadingIndex(0.60f, 1)) == ChannelClassification::GOOD,
          "a mid-fading reading stays Good");
    // The class-keyed decisions: Moderate only from a confident coherence verdict.
    CHECK(coherenceAdjustedFadingIndex(0.99f, 0.0f, false) == kRepresentativeGoodFadingIndex,
          "no coherence verdict: an index above the Good boundary is Good");
    CHECK(coherenceAdjustedFadingIndex(0.99f, 0.38f, true) == kRepresentativeGoodFadingIndex,
          "the coherence dead zone defers to the index, which says Good at most");
    CHECK(coherenceAdjustedFadingIndex(0.40f, 0.20f, true) == kRepresentativeModerateFadingIndex,
          "a confident-Moderate coherence verdict classes Moderate");
    CHECK(coherenceAdjustedFadingIndex(0.99f, 0.60f, true) == kRepresentativeGoodFadingIndex,
          "a confident-Good coherence verdict classes Good");
    CHECK(coherenceAdjustedFadingIndex(0.05f, 0.20f, true) == 0.05f,
          "AWGN is decided by fade depth, never by coherence");

    // MPM@20 measured case: data-aided reads 7.7 (saturated by the Doppler EVM floor). Through the
    // production chain it still clears what the bound used to guarantee (the Moderate floor + 0.5).
    const float mpm20 = connectSelectionSnrDb(7.7f, entryClassificationFadingIndex(0.85f, 1), true,
                                              /*affine_basis_enabled=*/true, /*physical=*/20.0f, 3);
    CHECK(mpm20 >= kOFDMEntryFloorModerateDb + 0.5f,
          "the saturated MPM@20 reading still enters OFDM on the Good class's affine basis");

    // Good-class fading (< kFadingGoodMax): bound never applies; basis only.
    CHECK(std::fabs(connectSelectionSnrDb(7.7f, 0.40f, true, false, kNonBindingPhysicalDb, 1) -
                    (7.7f + kConnectSnrFadeBasisDb)) < 0.01f,
          "Good-class fading gets basis only, no saturation bound");

    // The good@20 s43 recalibration case is pure basis (10.6 -> 15.6).
    CHECK(std::fabs(connectSelectionSnrDb(10.6f, 0.40f, true, false, kNonBindingPhysicalDb, 1) -
                    (10.6f + kConnectSnrFadeBasisDb)) < 0.01f,
          "fading basis path unchanged for Good-class readings");

    // AWGN passthrough regardless of the estimator flag.
    CHECK(std::fabs(connectSelectionSnrDb(12.0f, 0.05f, true, /*affine_basis_enabled=*/false) - 12.0f) < 0.01f,
          "AWGN selection is the raw reading (data-aided)");
    CHECK(std::fabs(connectSelectionSnrDb(12.0f, 0.05f, false, /*affine_basis_enabled=*/false) - 12.0f) < 0.01f,
          "AWGN selection is the raw reading (training)");
}

// Calibrated affine entry-SNR basis
// (docs/CONNECT_ENTRY_CALIBRATION_2026_07_03.md §7). Golden-constant derivation:
// 48 rig entries, EVERY one at known dial 20 (MPG@20 Watterson Good), data-aided
// readings 6.2-19.4 (mean 12.38, sample sigma 3.14). Least squares of dial on
// reading with a constant target is EXACT and DEGENERATE: slope a = 0, intercept
// b = 20, in-sample residual sigma = 0 (offset := 20 - reading is an exact affine
// function of the reading, slope -1) — within the calibrated population the
// reading carries NO dial information; the spread is fade-phase noise around one
// dial. Deployed intercept = b - sigma/sqrt(N) = 20 - 3.14/sqrt(48) = 19.55 (one
// standard error of the calibrated mean, the same one-sided-cost shrink as
// entryClassificationFadingIndex — and it keeps mid readings off the zero-margin
// Good QPSK R3/4 anchor at exactly 20.0). Correction clamped [+2, +11] dB = the
// extrapolation guard for readings outside the calibrated [6.2, 19.4] range.
void test_connect_affine_basis() {
    // ── Deployed intercept (the fit: b = 20, sigma 3.14 dB, N = 48) ──
    CHECK(std::fabs(kConnectAffineDialEquivDb - (20.0f - 3.14f / std::sqrt(48.0f))) < 0.01f,
          "deployed intercept = 20 - sigma/sqrt(48) = 19.547 -> pinned 19.55");

    // ── Boundary cases: the ledger's own min/max readings both CLAMP ──
    CHECK(std::fabs(connectAffineCorrectionDb(6.2f) - kConnectAffineCorrMaxDb) <
              1e-4f,
          "reading 6.2 (ledger min): unclamped corr 13.35 -> clamped +11");
    CHECK(std::fabs(connectAffineCorrectionDb(19.4f) - kConnectAffineCorrMinDb) <
              1e-4f,
          "reading 19.4 (ledger max): unclamped corr 0.15 -> clamped +2");
    CHECK(std::fabs(dialEquivalentSnrDb(6.2f, 0.47f, true) - 17.2f) < 1e-3f,
          "reading 6.2 -> dial-equivalent 17.2 (clamp edge)");
    CHECK(std::fabs(dialEquivalentSnrDb(19.4f, 0.38f, true) - 21.4f) < 1e-3f,
          "reading 19.4 -> dial-equivalent 21.4 (clamp edge)");

    // ── Plateau: mid-range readings map to the (shrunk) calibration dial ──
    CHECK(std::fabs(dialEquivalentSnrDb(9.5f, 0.50f, true) -
                    kConnectAffineDialEquivDb) < 1e-3f,
          "reading 9.5 -> dial-equivalent 19.55 (plateau)");
    CHECK(std::fabs(dialEquivalentSnrDb(12.4f, 0.50f, true) -
                    kConnectAffineDialEquivDb) < 1e-3f,
          "mean reading 12.4 -> dial-equivalent 19.55 (plateau)");

    // ── Entry-rate table check: the user-critical dial-20 case ──
    // Reading 9.5 at Good-class fading: flat +5 gave sel 14.5 -> QPSK R1/2;
    // affine gives sel 19.55 -> QPSK R2/3 (Good anchors: R2/3=15, R3/4=20).
    const float sel_95 = connectSelectionSnrDb(9.5f, 0.50f, true, /*affine=*/true,
                                               kNonBindingPhysicalDb, 1);
    CHECK(std::fabs(sel_95 - kConnectAffineDialEquivDb) < 1e-3f,
          "reading 9.5 data-aided Good -> sel 19.55");
    CHECK(selectOFDMCodeRate(sel_95, 0.50f) == CodeRate::R2_3,
          "dial-20-equivalent selection enters QPSK R2/3 on Good (was R1/2)");
    CHECK(selectOFDMCodeRate(9.5f + kConnectSnrFadeBasisDb, 0.50f) ==
              CodeRate::R1_2,
          "flat-basis counterfactual: the same reading entered QPSK R1/2");
    CHECK(selectLadderRung(sel_95, 0.50f).waveform == WaveformMode::OFDM_CHIRP,
          "dial-20-equivalent selection stays an OFDM entry");
    // 19.55 sits BELOW the zero-margin Good R3/4 anchor (20.0) by the one-SE
    // shrink — the plateau must not buy the top rung.
    CHECK(selectOFDMCodeRate(sel_95, 0.50f) != CodeRate::R3_4,
          "the plateau does not land ON the zero-margin Good R3/4 anchor");

    // ── Knob-off identity: byte-identical flat path ──
    CHECK(std::fabs(connectSelectionSnrDb(9.5f, 0.50f, true, false, kNonBindingPhysicalDb, 1) -
                    (9.5f + kConnectSnrFadeBasisDb)) < 1e-4f,
          "knob off: selection is exactly the flat basis");
    CHECK(std::fabs(dialEquivalentSnrDb(9.5f, 0.50f, false) -
                    (9.5f + kConnectSnrFadeBasisDb)) < 1e-4f,
          "knob off: dial-equivalent display is exactly the flat basis");
    CHECK(std::fabs(connectSelectionSnrDb(9.5f, 0.50f, true) -
                    connectSelectionSnrDb(9.5f, 0.50f, true, true)) < 1e-6f,
          "3-arg production wrapper == 4-arg with the affine basis");

    // ── AWGN passthrough regardless of the knob ──
    CHECK(std::fabs(dialEquivalentSnrDb(12.0f, 0.05f, true) - 12.0f) < 1e-6f,
          "AWGN: dial-equivalent is the raw reading (affine on)");
    CHECK(std::fabs(connectSelectionSnrDb(12.0f, 0.05f, true, true) - 12.0f) <
              1e-6f,
          "AWGN: selection is the raw reading (affine on)");

    // ── Calibration scope: affine is DATA-AIDED-only (the 48-entry population) ──
    // Training snapshot fade-crest OVER-reads (7.8 measured at true Moderate@8);
    // +11 on that crest would push a true-8dB channel deep into OFDM. Training
    // readings keep the flat basis even with the knob ON (MPM@8 safety case).
    CHECK(std::fabs(connectSelectionSnrDb(7.8f, 0.70f, false, true, kNonBindingPhysicalDb, 1) -
                    (7.8f + kConnectSnrFadeBasisDb)) < 1e-4f,
          "training-routed reading keeps the flat basis under the affine knob");
    CHECK(connectSelectionSnrDb(7.8f, 0.70f, false, true, kNonBindingPhysicalDb, 1) <
              kOFDMEntryFloorModerateDb,
          "MPM@8 training-crest safety unchanged: stays below the Moderate floor");

    // ── Saturation-bound composition unchanged, and RAW-keyed ──
    // Data-aided 7.7 on Moderate: the bound applies; the affine sel (18.7) already
    // exceeds floor+0.5 so max() keeps it — composition is exactly one max().
    const float sel_mod = connectSelectionSnrDb(7.7f, 0.70f, true, true, kNonBindingPhysicalDb, 1);
    CHECK(std::fabs(sel_mod -
                    std::max(7.7f + connectAffineCorrectionDb(7.7f),
                             kOFDMEntryFloorModerateDb + 0.5f)) < 1e-4f,
          "affine sel composes with the saturation bound via exactly one max()");
    CHECK(sel_mod >= kOFDMEntryFloorModerateDb,
          "saturated Moderate data-aided reading still clears the OFDM floor");
    // RAW-keying proof: raw 3.0 (< 6.5 zone) maps to affine sel 14.0; were the 6.5
    // zone test keyed on the CORRECTED value (14.0 >= 6.5) the bound would lift it
    // to 14.5. It must stay 14.0.
    CHECK(std::fabs(connectSelectionSnrDb(3.0f, 0.70f, true, true, kNonBindingPhysicalDb, 1) -
                    14.0f) < 1e-4f,
          "the 6.5 saturation-zone test stays keyed to the RAW reading");
}

// MC-DPSK rate change: the command codec and the receiver's controller.
void test_mcdpsk_rate_controller() {
    // Codec: the session ladder word. 0 = no command, 11 + rung for MC-DPSK (above the OFDM rungs
    // 1..10); words outside a waveform's range carry no command for it.
    CHECK(kMcDpskRungCount == 3 && kMcDpskRungModulations[0] == Modulation::MFSK16 &&
              kMcDpskRungModulations[1] == Modulation::MFSK16_FAST &&
              kMcDpskRungModulations[2] == Modulation::DQPSK,
          "MC-DPSK data rungs are 16-FSK, 16-FSK-F, DQPSK (slowest first; DBPSK until 2026-11-23)");
    CHECK(mcDpskRungIndexFor(Modulation::MFSK16) == 0 &&
              mcDpskRungIndexFor(Modulation::MFSK16_FAST) == 1 &&
              mcDpskRungIndexFor(Modulation::DBPSK) == -1 &&
              mcDpskRungIndexFor(Modulation::DQPSK) == 2 &&
              mcDpskRungIndexFor(Modulation::QPSK) == -1,
          "rung index of each constellation");
    // MC-DPSK words 13..15 (16-FSK at the bottom), above the OFDM rungs 1..12.
    CHECK(encodeMcDpskRungCommand(0) == 13 && encodeMcDpskRungCommand(1) == 14 &&
              encodeMcDpskRungCommand(2) == 15 &&
              encodeMcDpskRungCommand(-1) == 0 && encodeMcDpskRungCommand(3) == 0,
          "command encoding");
    CHECK(decodeMcDpskRungCommand(0) == -1 && decodeMcDpskRungCommand(13) == 0 &&
              decodeMcDpskRungCommand(14) == 1 && decodeMcDpskRungCommand(15) == 2 &&
              decodeMcDpskRungCommand(1) == -1 &&
              decodeMcDpskRungCommand(11) == -1 && decodeMcDpskRungCommand(12) == -1 &&
              decodeMcDpskRungCommand(16) == -1 && decodeMcDpskRungCommand(0x1F) == -1,
          "command decoding (0, OFDM rungs and unknown words carry no MC-DPSK command)");
    CHECK(mcDpskRungBelow(Modulation::DQPSK) == Modulation::MFSK16_FAST &&
              mcDpskRungBelow(Modulation::MFSK16_FAST) == Modulation::MFSK16 &&
              mcDpskRungBelow(Modulation::DBPSK) == Modulation::MFSK16 &&
              mcDpskRungBelow(Modulation::MFSK16) == Modulation::MFSK16,
          "the rung a sender may drop to unannounced");
    CHECK(mcDpskBitsPerSymbolTime(Modulation::MFSK16, 8) == 4 &&
              mcDpskBitsPerSymbolTime(Modulation::MFSK16_FAST, 8) == 4 &&
              mcDpskFrameTiming(Modulation::MFSK16_FAST, 8, 1024, 3).data_only_symbols == 244 &&
              mcDpskFrameTiming(Modulation::MFSK16, 8, 1024, 3).data_only_symbols == 486 &&
              mcDpskBitsPerSymbolTime(Modulation::DBPSK, 8) == 8 &&
              mcDpskBitsPerSymbolTime(Modulation::DQPSK, 8) == 16,
          "coded bits per symbol time on the 8-carrier profile");
    for (int r = 0; r < kMcDpskRungCount; ++r) {
        CHECK(decodeMcDpskRungCommand(encodeMcDpskRungCommand(r)) == r, "codec round trip");
        CHECK(decodeOfdmRungCommand(encodeMcDpskRungCommand(r)) == kRungIdxNone,
              "an MC-DPSK word names no OFDM rung");
    }
    CHECK(decodeOfdmRungCommand(0) == kRungIdxNone &&
              decodeOfdmRungCommand(kRungIdxQpskR14) == kRungIdxQpskR14 &&
              decodeOfdmRungCommand(kRungIdxQam32R23) == kRungIdxQam32R23 &&
              decodeOfdmRungCommand(kRungIdxQpskR23 | kRungAuthorityStartupProbeFlag) ==
                  kRungIdxQpskR23,
          "OFDM rung words (the startup-probe flag is not part of the rung)");

    // Up-crossing gate: the pick must name OFDM on `run` consecutive clean bursts; any loss or an
    // MC-DPSK pick restarts the count; a failed crossing doubles the run (cap 8x), a held one
    // resets it.
    {
        UpCrossingGate gate;
        gate.reset();
        CHECK(gate.run() == 1, "first run: one clean burst (a late crossing costs ~10x a failed one)");
        CHECK(gate.observe(false, kRungIdxQpskR12) == kRungIdxNone &&
                  gate.observe(true, kRungIdxNone) == kRungIdxNone &&
                  gate.observe(true, kRungIdxQpskR12) == kRungIdxQpskR12,
              "a loss or an MC-DPSK pick commands nothing; a clean burst naming OFDM commands it");
        gate.crossingFailed();
        CHECK(gate.run() == 2, "a failed crossing doubles the run");
        CHECK(gate.observe(true, kRungIdxQpskR12) == kRungIdxNone &&
                  gate.observe(false, kRungIdxQpskR12) == kRungIdxNone &&
                  gate.observe(true, kRungIdxQpskR12) == kRungIdxNone &&
                  gate.observe(true, kRungIdxNone) == kRungIdxNone &&
                  gate.observe(true, kRungIdxQpskR14) == kRungIdxNone &&
                  gate.observe(true, kRungIdxQpskR14) == kRungIdxQpskR14,
              "a loss or an MC-DPSK pick restarts the run");
        gate.observe(true, kRungIdxQpskR12);  // completes that run
        gate.crossingFailed();
        gate.crossingFailed();
        gate.crossingFailed();
        CHECK(gate.run() == 8, "backoff capped at 8x the first run");
        gate.crossingHeld();
        CHECK(gate.run() == 1, "a crossing that holds resets the run");
        CHECK(UpCrossingGate::kHeldGroups == 2, "a crossing holds after two delivering groups");
    }
    // Down-crossing time (ski rental): T* = tau * r_o / r_m, tau = the extra wait to return through
    // MC-DPSK. DBPSK 3 x 52 bytes per 43.6 s round against an OFDM RTO of 24 s: a link that delivered
    // 207 B/s (8PSK R2/3) waits ~26 min; a tenth of that, a tenth of the time; a link that delivered
    // nothing crosses on the evidence; MC-DPSK returning no slower than OFDM resumes: cross at once.
    {
        const auto cost = followReturnCost(24350, 3, 52, 43552, 5376, 1920);
        CHECK(cost.tau_ms == static_cast<uint32_t>(43552 / 2.0 + 3 * 5376 + 1920 - 24350 / 2.0),
              "tau = the MC-DPSK return minus the OFDM resume");
        const uint64_t good = followSkiRentalMs(207.0, cost);
        CHECK(good > 20 * 60000 && good < 30 * 60000, "a link that delivered 8PSK R2/3 waits minutes");
        const uint64_t weak = followSkiRentalMs(20.7, cost);
        CHECK(weak * 9 < good && weak * 11 > good, "T* scales with what OFDM delivered");
        CHECK(followSkiRentalMs(0.0, cost) == 0, "a link that delivered nothing crosses on the evidence");
        CHECK(kFollowPatienceMs < good, "the operator's patience binds a link that was delivering");
        CHECK(followReturnCost(120000, 3, 52, 43552, 5376, 1920).tau_ms == 0,
              "returning through MC-DPSK costs nothing: tau 0");
        CHECK(followSkiRentalMs(207.0, followReturnCost(24350, 0, 52, 43552, 5376, 1920)) == 0,
              "no MC-DPSK model: the evidence decides");
    }
    // Fallback spell window (ski rental on the burst length): DBPSK 3 x 52-byte frames of 5.4 s; a
    // return costs 1.5 x 10.75 s more with 3-frame bursts, so a link that delivered 207 B/s keeps
    // one-frame bursts ~33 min; a tenth of that rate, a tenth of the time; nothing delivered, or a
    // one-frame window anyway: the full window at once.
    {
        const uint64_t good = followFallbackSmallWindowMs(207.0, 5376, 1920, 3, 52, 400);
        CHECK(good > 20 * 60000 && good < 45 * 60000,
              "a delivering link keeps single frames through any dip a QSO sits through");
        const uint64_t weak = followFallbackSmallWindowMs(20.7, 5376, 1920, 3, 52, 400);
        CHECK(weak * 9 < good && weak * 11 > good, "the single-frame span scales with what OFDM delivered");
        CHECK(followFallbackSmallWindowMs(0.0, 5376, 1920, 3, 52, 400) == 0 &&
                  followFallbackSmallWindowMs(207.0, 5376, 1920, 1, 52, 400) == 0,
              "nothing delivered, or a one-frame window: no single-frame phase");
    }

    // The first probe follows as many clean bursts as a failed probe costs. Production geometry
    // (8 carriers, 1024 samples/symbol). A DBPSK session's frames have 3 codewords (kept across the
    // constellation change): a failed DQPSK probe is a 3-frame burst (3 x 2.82 s) plus its 24.8 s
    // timeout = 33.3 s, a clean DBPSK cycle 3 x 5.38 s + the 1.92 s ACK = 18.1 s -> 2 bursts. With
    // 4 codewords the DBPSK window is 2 and DQPSK's 3; the probe goes with the lower rung's window
    // (mcDpskProbeBurstFrames): 2 x 3.69 s + its 23.5 s timeout = 30.9 s over 2 x 7.10 s + 1.92 s =
    // 16.1 s -> 2 (a full 3-frame probe priced 42.0 s -> 3).
    const int kDbpskRung = mcDpskRungIndexFor(Modulation::MFSK16_FAST);  // the middle rung
    CHECK(mcDpskFirstProbeAfterCleanBursts(kDbpskRung, 8, 1024, 3) == 2,
          "first probe after 2 clean middle-rung bursts at the production 3-codeword geometry");
    CHECK(mcDpskFirstProbeAfterCleanBursts(kDbpskRung, 8, 1024, 4) == 2,
          "first probe after 2 clean middle-rung bursts with 4 codewords per frame (2-frame probe)");
    {
        const auto lo4 = mcDpskFrameTiming(Modulation::DBPSK, 8, 1024, 4);
        const auto hi4 = mcDpskFrameTiming(Modulation::DQPSK, 8, 1024, 4);
        CHECK(mcDpskProbeBurstFrames(lo4, hi4) == 2 && mcDpskWindowSizeForTiming(hi4) == 3,
              "the 4-codeword probe carries the DBPSK window (2), not DQPSK's (3)");
        const auto lo3 = mcDpskFrameTiming(Modulation::DBPSK, 8, 1024, 3);
        const auto hi3 = mcDpskFrameTiming(Modulation::DQPSK, 8, 1024, 3);
        CHECK(mcDpskProbeBurstFrames(lo3, hi3) == mcDpskWindowSizeForTiming(hi3),
              "at the production geometry the probe is a full window (no cap)");
    }
    CHECK(mcDpskFirstProbeAfterCleanBursts(mcDpskRungIndexFor(Modulation::DQPSK), 8, 1024, 3) ==
              McDpskRateController::kMinFirstProbeAfterCleanBursts,
          "no rung above DQPSK: the minimum");

    // Rungs: 0 = 16-FSK, 1 = 16-FSK-F, 2 = DQPSK; the walk below runs between rungs 1 and 2.
    McDpskRateController c;
    c.reset(1, 2);
    CHECK(c.firstProbeAfterCleanBursts() == 2, "the run is the caller's");
    c.reset(1, 1);
    CHECK(c.firstProbeAfterCleanBursts() == McDpskRateController::kMinFirstProbeAfterCleanBursts,
          "never below the minimum (one clean burst is no trend)");
    c.reset(1, 2);
    const int k0 = c.firstProbeAfterCleanBursts();
    // UP: k0 clean bursts at the commanded rung, then a probe.
    for (int i = 0; i < k0 - 1; ++i) {
        CHECK(!c.observe(1, true) && c.command() == 1, "clean bursts below the probe count hold");
    }
    CHECK(c.observe(1, true) && c.command() == 2, "the k0-th clean burst probes DQPSK");
    // Bursts still at DBPSK were on the air before the sender heard the command (the receiver
    // decodes seconds behind, the sender queues bursts back to back): neutral, clean or not.
    CHECK(!c.observe(1, true) && c.command() == 2, "a clean burst at another rung is neutral");
    CHECK(!c.observe(1, false) && c.command() == 2, "a lossy burst at another rung is neutral");
    // The probe fails: a loss AT DQPSK steps down and doubles the clean run.
    CHECK(c.observe(2, false) && c.command() == 1 && c.probeAfterCleanBursts() == 2 * k0,
          "a failed probe steps down and doubles the clean run");
    for (int i = 0; i < 2 * k0 - 1; ++i) {
        CHECK(!c.observe(1, true) && c.command() == 1, "the doubled clean run must complete");
    }
    CHECK(c.observe(1, true) && c.command() == 2, "second probe after the doubled run");
    // The probe's first burst arrives clean at DQPSK: held, backoff reset.
    CHECK(!c.observe(2, true) && c.command() == 2 && c.probeAfterCleanBursts() == k0,
          "a clean probe burst holds DQPSK and resets the backoff");
    CHECK(!c.observe(2, true) && c.command() == 2, "top rung (DQPSK): clean bursts hold");
    // DOWN on any loss above the bottom rung.
    CHECK(c.observe(2, false) && c.command() == 1 && c.probeAfterCleanBursts() == 2 * k0,
          "a loss at DQPSK steps down and doubles the backoff");
    // A loss at DBPSK steps down to the bottom rung (16-FSK); a loss there changes nothing but the
    // streak.
    CHECK(c.observe(1, false) && c.command() == 0, "a loss at DBPSK steps down to 16-FSK");
    CHECK(!c.observe(0, false) && c.command() == 0, "a loss at 16-FSK holds 16-FSK");
    // Unknown rung: the evidence is taken at the commanded rung.
    c.reset(2, k0);
    CHECK(c.observe(-1, false) && c.command() == 1, "a loss at an unknown rung counts at the command");
    // A clean burst without the next rung's margin does not count toward a probe, and resets the run.
    c.reset(1, k0);
    for (int i = 0; i < k0 - 1; ++i) c.observe(1, true, true);
    CHECK(!c.observe(1, true, false) && c.command() == 1, "a clean burst without margin resets the run");
    for (int i = 0; i < k0 - 1; ++i) {
        CHECK(!c.observe(1, true, true) && c.command() == 1, "the run restarts after a no-margin burst");
    }
    CHECK(c.observe(1, true, true) && c.command() == 2, "k0 clean bursts with margin probe");
    // lowest_allowed: a loss never steps below the rung the readings name (16-FSK only when they
    // pick it): at DBPSK with the floor at DBPSK a loss holds; with the floor at 16-FSK it steps down.
    c.reset(1, k0);
    for (int i = 0; i < k0 - 1; ++i) c.observe(1, true);
    CHECK(!c.observe(1, false, true, /*lowest_allowed=*/1) && c.command() == 1,
          "a loss at DBPSK whose readings do not name 16-FSK holds DBPSK");
    CHECK(!c.observe(1, true) && c.command() == 1, "and resets the clean run");
    CHECK(c.observe(1, false, true, 0) && c.command() == 0,
          "with the readings naming 16-FSK a loss steps down");
    c.reset(2, k0);
    CHECK(c.observe(2, false, true, 1) && c.command() == 1,
          "a loss at DQPSK still steps down to DBPSK above the floor");
    // The backoff is capped.
    c.reset(1, k0);
    for (int round = 0; round < 10; ++round) {
        while (c.command() == 1) c.observe(1, true);
        c.observe(2, false);
    }
    CHECK(c.probeAfterCleanBursts() == k0 * McDpskRateController::kMaxBackoffFactor,
          "repeated failed probes cap the clean run");
}

// BUG-MCDPSK-RTO-FULL-WINDOW: the MC-DPSK timeout as a function of frames outstanding (the table
// Connection hands the ARQ). DBPSK, production geometry, 3 codewords: a full 3-frame window waits
// 43.55 s; one frame waits its own round trip, 5.4 s on air + 5.4 s decode + ACK 1.9 s + hold 6.4 s
// + 3 s = 22.0 s.
void test_mcdpsk_inflight_timeout_table() {
    const auto timing = mcDpskFrameTiming(Modulation::DBPSK, 8, 1024, 3);
    const size_t window = mcDpskWindowSizeForTiming(timing);
    const uint32_t hold = mcDpskPartialSackHoldMs(timing);
    const uint32_t full = computeMCDPSKAckTimeoutMs(timing, window, hold);
    const uint32_t one = computeMCDPSKAckTimeoutMs(timing, 1, hold);
    CHECK(window == 3 && full == 43552, "DBPSK full-window timeout is the 43.6 s scalar");
    CHECK(one == 22048, "a one-frame DBPSK resend waits 22.0 s");
    uint32_t prev = 0;
    for (size_t n = 1; n <= window; ++n) {
        const uint32_t t = computeMCDPSKAckTimeoutMs(timing, n, hold);
        CHECK(t > prev, "the timeout grows with the frames outstanding");
        prev = t;
    }
}

// BUG-CONNECT-BOOST-NO-EVIDENCE: the fading basis is a bet calibrated on strong links.
// With no physical measurement to bound it, the reading (a lower bound on the channel SNR) is the
// selection; with one, the boost stands up to physical mean + margin.
void test_connect_selection_needs_physical_evidence() {
    // The failing GUI run (ITU Good -3 dB, seed 42): data-aided reading -3.9 dB, fading 0.53, no
    // physical sample (every producer needs signal power above the noise). The affine map turned
    // it into 7.1 dB -> DQPSK R1/4, which never decoded.
    const float weak = connectSelectionSnrDb(-3.9f, 0.53f, true, /*affine=*/true, 0.0f, 0);
    CHECK(std::fabs(weak - (-3.9f)) < 1e-4f,
          "no physical measurement: the reading is the selection (affine basis)");
    CHECK(selectLadderRung(weak, 0.53f).modulation == Modulation::MFSK16_FAST,
          "a -3.9 dB reading on Good picks the middle rung (16-FSK-F, above the 16-FSK crossover), not DQPSK");
    CHECK(std::fabs(connectSelectionSnrDb(-3.9f, 0.53f, true, /*affine=*/false, 0.0f, 0) -
                    (-3.9f)) < 1e-4f,
          "no physical measurement: the reading is the selection (flat basis)");

    // With a physical measurement the boost stands, capped at physical + margin (unchanged path).
    CHECK(std::fabs(connectSelectionSnrDb(12.4f, 0.50f, true, true, 15.3f, 3) -
                    (15.3f + kPhysicalEntryCapMarginDb)) < 1e-4f,
          "a binding physical cap sets the selection (Good 20 dB GUI case: 17.3)");
    CHECK(std::fabs(connectSelectionSnrDb(12.4f, 0.50f, true, true, 25.0f, 3) -
                    kConnectAffineDialEquivDb) < 1e-4f,
          "a non-binding physical cap keeps the calibrated boost");


    // AWGN never had a basis.
    CHECK(std::fabs(connectSelectionSnrDb(-3.9f, 0.05f, true, true, 0.0f, 0) - (-3.9f)) < 1e-4f,
          "AWGN: the reading, with or without a physical measurement");
}

// §RETX-PACING (docs/RETX_PACING_DESIGN_2026_07_03.md §1.2): the pure deferral policy —
// T_defer(n) = clamp(frac·Tc·2^(n−1) − elapsed, 0, T_cycle/2), Tc = 0.423/f_D, abs cap
// 8000 ms — across the whole channel family (Good/Moderate/Poor fallback + measured f_D).
void test_retx_trough_defer() {
    // f_D fallback = design Doppler by fading class (invalid coherence -> raw fading index):
    // Good 0.1 Hz -> Tc 4230 ms, half-cycle 5000 ms.
    CHECK(retxTroughDeferMs(0.0f, 0.40f, 0.0f, false, 1, 0) == 4230,
          "Good fallback n=1 elapsed=0 defers one full Tc (4230 ms)");
    // Elapsed-listening subtraction (fast-NACK path, ~3 s already spent listening).
    CHECK(retxTroughDeferMs(0.0f, 0.40f, 0.0f, false, 1, 3000) == 1230,
          "elapsed listening time is subtracted from the hold");
    // The ~18 s RTO path already out-waited Tc -> defer exactly 0 (add nothing on top).
    CHECK(retxTroughDeferMs(0.0f, 0.40f, 0.0f, false, 1, 10000) == 0,
          "RTO path (elapsed >= target) must defer 0");
    // x2 escalation at n=2 (2*4230=8460) hits the T_cycle/2 trough-dwell cap (5000).
    CHECK(retxTroughDeferMs(0.0f, 0.40f, 0.0f, false, 2, 0) == 5000,
          "n=2 escalation is capped at half the fade cycle (Good: 5000 ms)");
    // The fading index alone places no channel beyond Good (fadingIndexClassInput): 0.85 or 1.50
    // without a coherence verdict paces as Good.
    CHECK(retxTroughDeferMs(0.0f, 0.85f, 0.0f, false, 1, 0) == 4230,
          "an index above the Good boundary without a verdict paces as Good (Tc 4230 ms)");
    CHECK(retxTroughDeferMs(0.0f, 1.50f, 0.0f, false, 1, 0) == 4230,
          "the index alone never paces as Poor");
    // Moderate comes from the coherence verdict: 0.5 Hz -> Tc 846 ms, half-cycle 1000 ms.
    CHECK(retxTroughDeferMs(0.0f, 0.40f, 0.20f, true, 1, 0) == 846,
          "confident-Moderate coherence: n=1 defers Tc = 846 ms");
    CHECK(retxTroughDeferMs(0.0f, 0.40f, 0.20f, true, 2, 0) == 1000,
          "confident-Moderate coherence: n=2 capped at half cycle (1000 ms)");
    // Poor's design Doppler stays in the class map: 1.0 Hz -> Tc 423 ms.
    CHECK(designDopplerForFadingIndex(kRepresentativeModerateFadingIndex) == kModerateHFDesignDopplerHz,
          "the Moderate class's design Doppler (0.5 Hz)");
    // Measured Doppler (valid coherence feed) takes priority over the class fallback.
    CHECK(retxTroughDeferMs(0.2f, 0.85f, 0.0f, true, 1, 0) == 2115,
          "measured f_D=0.2 Hz overrides the Moderate fallback (Tc 2115 ms)");
    // Coherence-ADJUSTED fallback: a Moderate fading index with a confident-Good coherence
    // verdict re-classes to Good (0.1 Hz) — same refinement the rate ladder uses.
    CHECK(retxTroughDeferMs(0.0f, 0.85f, 0.60f, true, 1, 0) == 4230,
          "confident-Good coherence re-classes a Moderate fading index to Good Tc");
    // frac knob scales Tc (0.5 * 4230 = 2115).
    CHECK(retxTroughDeferMs(0.0f, 0.40f, 0.0f, false, 1, 0, 0.5f) == 2115,
          "frac=0.5 halves the deferral");
    // Absolute engineering clamp: estimator garbage (f_D=0.01 -> Tc 42.3 s, half-cycle
    // 50 s) can never hold longer than ~one burst-time.
    CHECK(retxTroughDeferMs(0.01f, 0.40f, 0.0f, true, 1, 0) == kRetxTroughDeferAbsCapMs,
          "hold is absolutely capped at 8000 ms regardless of estimator garbage");
    // Degenerate inputs are safe no-ops.
    CHECK(retxTroughDeferMs(0.0f, 0.40f, 0.0f, false, 0, 0) == 4230,
          "zero_rounds is floored at 1 (a round just failed when this is called)");
}

// ═══ #58 increment 3 — ConnectSnrPool (BUG-CONNECT-SNR-VARIANCE) ═══
// Pure pool math (param-driven).

void test_connect_snr_pool_population_and_identity() {
    ConnectSnrPool pool;
    // Population contract enforced in addReading: the training snapshot (MCDPSK
    // non-data-aided) has a DIFFERENT calibration basis and must never enter; idle/
    // sync-quality sources never enter either.
    CHECK(!pool.addReading(12.0f, SNRSource::MCDPSK_IN_BAND, false),
          "training (non-data-aided) MCDPSK reading never enters the pool");
    CHECK(!pool.addReading(12.0f, SNRSource::IDLE_IN_BAND, false),
          "idle reading never enters the pool");
    CHECK(!pool.addReading(12.0f, SNRSource::SYNC_QUALITY, false),
          "sync-quality proxy never enters the pool");
    CHECK(!pool.addReading(NAN, SNRSource::MCDPSK_IN_BAND, true),
          "non-finite reading never enters the pool");
    CHECK(pool.empty(), "rejected readings leave the pool empty");
    CHECK(std::isnan(pool.clusteredDbMeanDb(4230, true, UINT64_MAX)),
          "empty pool aggregates to NAN (callers fall back to the scalar)");
    CHECK(pool.effectiveCount(4230, true, UINT64_MAX) == 0, "empty pool N_eff=0");

    // N=1 identity: a single reading's aggregate IS the reading — with the knob ON
    // the pick is byte-identical to the scalar path by construction.
    CHECK(pool.addReading(11.5f, SNRSource::MCDPSK_IN_BAND, true),
          "data-aided MCDPSK reading enters the pool");
    CHECK(std::fabs(pool.clusteredDbMeanDb(4230, true, UINT64_MAX) - 11.5f) < 1e-4f,
          "N=1 identity: aggregate == the single reading");
    CHECK(pool.effectiveCount(4230, true, UINT64_MAX) == 1, "single reading N_eff=1");

    // Ring capacity: oldest drops, size caps at 4 (frames: one reading each).
    ConnectSnrPool ring;
    for (int i = 0; i < 10; ++i) {
        ring.addReading(static_cast<float>(i), SNRSource::MCDPSK_IN_BAND, true);
    }
    CHECK(ring.size() == ConnectSnrPool::kCapacity && ConnectSnrPool::kCapacity == 4,
          "ring caps at 4 readings");
    // All same-age (no ticks) -> one cluster; mean of the SURVIVING readings 6..9.
    CHECK(std::fabs(ring.clusteredDbMeanDb(4230, true, UINT64_MAX) - 7.5f) < 1e-4f,
          "ring keeps the newest 4 (oldest six dropped)");
}

// BUG-CONNECT-POOL-DOUBLE-INSERT: the binding fed a channel-quality frame twice (setMeasuredSNR, then
// setChannelQuality with the frame's fading and physical SNR) into 8 slots; it now feeds it once into 4.
// The proof is identity: the same frame sequence through the old form (double insert, capacity 8) and
// the new (single insert, capacity 4) gives the same aggregates after every frame, for every consumer's
// arguments (entry pick and follow: handshake-only, no age gate or the burst span; wire: all readings,
// 3 Tc; Tc from 1 ms to the AWGN UINT32_MAX).
void test_connect_snr_pool_single_insert_is_identity() {
    BasicConnectSnrPool<8> old_pool;
    ConnectSnrPool new_pool;
    uint32_t rng = 0x2026C10Au;
    auto next = [&]() {
        rng = rng * 1664525u + 1013904223u;
        return rng >> 8;
    };
    auto uniform = [&](float lo, float hi) {
        return lo + (hi - lo) * static_cast<float>(next() & 0xFFFF) / 65535.0f;
    };
    const SNRSource sources[] = {SNRSource::MCDPSK_IN_BAND, SNRSource::MCDPSK_IN_BAND,
                                 SNRSource::OFDM_BROADBAND, SNRSource::IDLE_IN_BAND};
    const uint64_t tcs[] = {1, 300, 4230, UINT32_MAX};
    const uint64_t ages[] = {UINT64_MAX, 2500, 12690};
    int compared = 0, mismatches = 0;
    double worst_db = 0.0;
    for (int frame = 0; frame < 4000; ++frame) {
        if (frame % 500 == 0) {  // a connection boundary
            old_pool.clear();
            new_pool.clear();
        }
        const float snr = uniform(-12.0f, 30.0f);
        const SNRSource source = sources[next() % 4];
        const bool data_aided = (next() % 4) != 0;
        const float fading = (next() % 3) ? uniform(0.0f, 1.5f) : NAN;
        const float physical = (next() % 2) ? uniform(-5.0f, 35.0f) : NAN;
        // The old binding: both calls, the first without fading or physical SNR.
        old_pool.addReading(snr, source, data_aided);
        old_pool.addReading(snr, source, data_aided, fading, physical);
        new_pool.addReading(snr, source, data_aided, fading, physical);
        const uint64_t elapsed = (next() % 4) ? next() % 3000 : next() % 40;
        old_pool.tick(elapsed);
        new_pool.tick(elapsed);
        for (const uint64_t tc : tcs) {
            for (const bool hs : {true, false}) {
                for (const uint64_t age : ages) {
                    ++compared;
                    const float a = old_pool.clusteredDbMeanDb(tc, hs, age);
                    const float b = new_pool.clusteredDbMeanDb(tc, hs, age);
                    const float fa = old_pool.clusteredFadingIndex(tc, hs, age);
                    const float fb = new_pool.clusteredFadingIndex(tc, hs, age);
                    uint32_t na = 0, nb = 0;
                    const float pa = old_pool.physicalMeanDb(hs, age, na);
                    const float pb = new_pool.physicalMeanDb(hs, age, nb);
                    const bool same_nan = std::isfinite(a) == std::isfinite(b) &&
                                          std::isfinite(fa) == std::isfinite(fb) &&
                                          std::isfinite(pa) == std::isfinite(pb);
                    // The SNR sums differ only in summation order (s+s+t+t vs s+t): last-bit rounding.
                    const double d = std::isfinite(a) ? std::fabs(double(a) - double(b)) : 0.0;
                    worst_db = std::max(worst_db, d);
                    if (!same_nan || d > 1e-4 ||
                        (std::isfinite(fa) && fa != fb) || (std::isfinite(pa) && pa != pb) ||
                        na != nb ||
                        old_pool.effectiveCount(tc, hs, age) != new_pool.effectiveCount(tc, hs, age)) {
                        ++mismatches;
                    }
                }
            }
        }
    }
    std::cout << "  connect pool double/8 vs single/4: " << compared << " aggregate sets, "
              << mismatches << " differ, worst SNR mean difference " << worst_db << " dB\n";
    CHECK(mismatches == 0, "single insert into 4 gives the double insert into 8's aggregates exactly");
}

void test_connect_snr_pool_tc_clustering() {
    // Two readings < Tc apart are ONE fade sample (the channel has not decorrelated):
    // they merge into one cluster (dB-average), N_eff stays 1.
    ConnectSnrPool pool;
    const uint64_t tc_ms = 4230;  // Good-class design Tc (0.423/0.1 Hz)
    pool.addReading(11.0f, SNRSource::MCDPSK_IN_BAND, true);
    pool.tick(1000);  // 1 s < Tc
    pool.addReading(13.0f, SNRSource::MCDPSK_IN_BAND, true);
    CHECK(pool.effectiveCount(tc_ms, true, UINT64_MAX) == 1,
          "readings < Tc apart cluster to ONE effective sample");
    CHECK(std::fabs(pool.clusteredDbMeanDb(tc_ms, true, UINT64_MAX) - 12.0f) < 1e-4f,
          "clustered pair contributes its dB-average");

    // A third reading > Tc later is a genuinely decorrelated second sample; the
    // final statistic is the dB-mean of CLUSTER means (12 and 6), not of raw readings.
    pool.tick(9000);  // 9 s > 2 Tc since the second reading
    pool.addReading(6.0f, SNRSource::MCDPSK_IN_BAND, true);
    CHECK(pool.effectiveCount(tc_ms, true, UINT64_MAX) == 2,
          "a > Tc-separated reading is a second effective sample");
    CHECK(std::fabs(pool.clusteredDbMeanDb(tc_ms, true, UINT64_MAX) - 9.0f) < 1e-4f,
          "aggregate = dB-mean of cluster means ((12 + 6)/2), not of raw readings");

    // AWGN-class Tc (UINT32_MAX from coherenceTimeMsForDoppler on fD<=0): everything
    // clusters to one stationary sample whose dB-average is the right estimate.
    CHECK(pool.effectiveCount(UINT32_MAX, true, UINT64_MAX) == 1,
          "infinite Tc (AWGN class) clusters everything to one sample");
}

void test_connect_snr_pool_trough_suppression() {
    // Trough suppression: a lone 3.9 dB trough reading buys a ~90 bps DBPSK session on a channel
    // carrying ~2 kbps; the pool rescues it to OFDM entry. The class input is the entry
    // classification of a high fading reading (0.85): Good, the index carrying no Moderate
    // information (fadingIndexClassInput).
    const float cls = entryClassificationFadingIndex(0.85f, 1);
    ConnectSnrPool pool;
    const uint64_t tc_ms = 846;
    pool.addReading(3.9f, SNRSource::MCDPSK_IN_BAND, true);
    pool.tick(10000);  // a CONNECT retry arrives >= ~10 s later (> 2 Tc even on Good)
    pool.addReading(12.8f, SNRSource::MCDPSK_IN_BAND, true);
    const float mean = pool.clusteredDbMeanDb(tc_ms, true, UINT64_MAX);
    CHECK(std::fabs(mean - 8.35f) < 1e-3f,
          "dB-mean of decorrelated trough+healthy readings = 8.35");
    // The aggregate is basis-free (a raw-population statistic); the fade basis composes exactly
    // ONCE downstream.
    const float sel_pool = connectSelectionSnrDb(mean, cls, true, /*affine_basis_enabled=*/false,
                                                 kNonBindingPhysicalDb, 1);
    CHECK(std::fabs(sel_pool - (mean + kConnectSnrFadeBasisDb)) < 1e-4f,
          "the basis applies exactly once, downstream of the aggregation");
    CHECK(selectLadderRung(sel_pool, cls).waveform == WaveformMode::OFDM_CHIRP,
          "trough suppression: OFDM entry instead of the 90 bps DBPSK session");
}

void test_connect_snr_pool_wire_freshness() {
    ConnectSnrPool pool;
    const uint64_t tc_ms = 4230;
    const uint64_t fresh_ms = tc_ms * kConnectWireSnrFreshTcMultiple;

    // OFDM_BROADBAND readings enter TAGGED and serve only the wire aggregation
    // (handshake_only=false); the entry pick filters them out.
    CHECK(pool.addReading(16.5f, SNRSource::OFDM_BROADBAND, false),
          "broadband control-frame reading enters the pool (wire population)");
    CHECK(std::isnan(pool.clusteredDbMeanDb(tc_ms, true, UINT64_MAX)),
          "entry-pick aggregation excludes OFDM_BROADBAND readings");
    CHECK(std::isfinite(pool.clusteredDbMeanDb(tc_ms, false, fresh_ms)),
          "wire aggregation sees the fresh broadband reading");

    // Aging past 3*Tc: the pool no longer describes the CURRENT link -> no wire value
    // -> the caller embeds the -10 sentinel, which encodes to wire byte 0 (the
    // receiver's existing 'peer SNR n/a' rendering; no receiver change).
    pool.tick(fresh_ms + 1);
    CHECK(std::isnan(pool.clusteredDbMeanDb(tc_ms, false, fresh_ms)),
          "readings older than 3*Tc age out of the wire aggregate");
    CHECK(v2::encodeSNR(kConnectSnrStaleSentinelDb) == 0,
          "stale sentinel (the SNR byte's floor) encodes to wire byte 0");
    CHECK(v2::decodeSNR(0) < 0.0f,
          "wire byte 0 decodes below the receiver's >=0 validity gate (renders n/a)");

    // A fresh reading revives the wire value.
    pool.addReading(19.5f, SNRSource::OFDM_BROADBAND, false);
    CHECK(std::fabs(pool.clusteredDbMeanDb(tc_ms, false, fresh_ms) - 19.5f) < 1e-4f,
          "a fresh decode restores an honest wire value");
}

void test_connect_fading_pool_aggregate() {
    // #58 increment 4 (BUG-CONNECT-FADING-VARIANCE): the fading index rides each
    // pooled reading and aggregates over the SAME Tc clusters as the SNR mean.
    const uint64_t tc_ms = 4230;  // Good-class design Tc

    // Single-reading identity: with one fading-carrying reading the aggregate IS
    // that reading — knob-ON with N=1 is byte-identical to the scalar path.
    ConnectSnrPool pool;
    pool.addReading(11.5f, SNRSource::MCDPSK_IN_BAND, true, 0.66f);
    CHECK(std::fabs(pool.clusteredFadingIndex(tc_ms, true, UINT64_MAX) - 0.66f) < 1e-4f,
          "N=1 identity: fading aggregate == the single reading");

    // Absent fading (setMeasuredSNR-only feed): the reading still counts for the
    // SNR aggregate but contributes nothing to (and does not poison) the fading
    // aggregate; an all-absent pool aggregates fading to NAN (scalar fallback).
    ConnectSnrPool absent;
    absent.addReading(12.0f, SNRSource::MCDPSK_IN_BAND, true);
    CHECK(std::isfinite(absent.clusteredDbMeanDb(tc_ms, true, UINT64_MAX)),
          "fading-less reading still feeds the SNR aggregate");
    CHECK(std::isnan(absent.clusteredFadingIndex(tc_ms, true, UINT64_MAX)),
          "all-absent fading aggregates to NAN (callers fall back to the scalar)");
    absent.addReading(12.0f, SNRSource::MCDPSK_IN_BAND, true, 0.50f);
    CHECK(std::fabs(absent.clusteredFadingIndex(tc_ms, true, UINT64_MAX) - 0.50f) < 1e-4f,
          "NAN-fading readings are skipped, not averaged as zero");

    // Cluster semantics match the SNR aggregate: readings < Tc apart are ONE fade
    // sample (their fading values average within the cluster); a > Tc-separated
    // reading is a second effective sample and the statistic is the MEAN of
    // cluster means (bounded [0,2] statistic — no heavy tail for a median to
    // guard against, and at N_eff=2 the median IS the mean).
    pool.tick(1000);  // 1 s < Tc: same fade sample
    pool.addReading(12.5f, SNRSource::MCDPSK_IN_BAND, true, 0.74f);
    CHECK(std::fabs(pool.clusteredFadingIndex(tc_ms, true, UINT64_MAX) - 0.70f) < 1e-4f,
          "readings < Tc apart cluster: fading is the within-cluster mean");
    pool.tick(9000);  // > 2 Tc: decorrelated second sample
    pool.addReading(13.0f, SNRSource::MCDPSK_IN_BAND, true, 0.30f);
    CHECK(std::fabs(pool.clusteredFadingIndex(tc_ms, true, UINT64_MAX) - 0.50f) < 1e-4f,
          "aggregate = mean of cluster means ((0.70 + 0.30)/2), not of raw readings");

    // The screenshot bug (rig dial-20 Watterson Good): a SINGLE CONNECT frame read
    // fading 0.66 -> classified Moderate under the OLD 0.65 boundary -> QPSK R1/4
    // entry on a true-Good channel (BUG-MPG20-OVER-DEMOTE-R14). PRIMARY fix: the
    // boundary now sits at the ML midpoint (kFadingGoodMax = 0.76), so 0.66 classes
    // Good on the single frame — no pool needed.
    CHECK(classifyChannel(0.66f) == ChannelClassification::GOOD,
          "single 0.66 frame now classes Good directly (0.76 boundary)");
    // The pool remains the SNR-variance decorrelator and averages residual fading
    // spread: two decorrelated Good readings still aggregate comfortably Good.
    ConnectSnrPool bug;
    bug.addReading(12.0f, SNRSource::MCDPSK_IN_BAND, true, 0.66f);
    bug.tick(10000);  // CONNECT retry > 2 Tc later
    bug.addReading(14.0f, SNRSource::MCDPSK_IN_BAND, true, 0.44f);
    const float pooled_fading = bug.clusteredFadingIndex(tc_ms, true, UINT64_MAX);
    CHECK(std::fabs(pooled_fading - 0.55f) < 1e-4f,
          "pooled fading = (0.66 + 0.44)/2 = 0.55");
    CHECK(classifyChannel(pooled_fading) == ChannelClassification::GOOD,
          "pooled fading stays in the Good class");
}

}  // namespace

// BUG-STALE-SNR-SENTINEL-DRIVES-DECISIONS. kConnectSnrStaleSentinelDb (-10.0) means
// "no measurement" on the wire, where it is correct (encodes to byte 0 -> peer renders
// n/a). It is ALSO a finite float that every numeric consumer accepts silently, and the
// IONOS rig caught it driving three consecutive demotes (R2/3 -> R1/2 -> R1/4) on a link
// that was transferring a file. This screen is what keeps it out of decisions.
void test_stale_snr_sentinel_is_screened_from_decisions() {
    CHECK(isStaleSnrSentinel(kConnectSnrStaleSentinelDb),
          "the sentinel itself must be recognised");
    CHECK(isStaleSnrSentinel(std::numeric_limits<float>::quiet_NaN()),
          "a non-finite reading is equally 'no measurement'");
    const float sentinel = kConnectSnrStaleSentinelDb;  // -20 dB
    CHECK(isStaleSnrSentinel(sentinel - 0.4f) && isStaleSnrSentinel(sentinel + 0.4f),
          "the 0.5 dB tolerance must match the GUI's n/a render, so display and "
          "decision agree on what counts as no-measurement");
    CHECK(!isStaleSnrSentinel(-10.0f),
          "-10 dB is a real reading since the 16-FSK handshake (it was the sentinel)");

    // The whole point: real readings must survive the screen untouched. A floor-adjacent
    // but genuine value must NOT be discarded, or the screen becomes its own bug.
    CHECK(!isStaleSnrSentinel(sentinel + 1.0f),
          "1 dB above the sentinel is outside the tolerance band and must be treated as a measurement");
    CHECK(!isStaleSnrSentinel(0.0f) && !isStaleSnrSentinel(5.0f) &&
              !isStaleSnrSentinel(20.0f),
          "ordinary operating SNRs must never be screened out");

    // Cost asymmetry that justifies the direction: mistaking a real -10 dB channel for
    // "unknown" costs nothing (no rung is usable there and every floor is >= 5 dB), while
    // mistaking "unknown" for -10 dB collapses a healthy link to the most conservative
    // geometry. The screen must therefore err toward "unknown" at the floor.
    CHECK(isStaleSnrSentinel(kConnectSnrStaleSentinelDb + 0.25f),
          "at the encodable floor the screen must err toward 'no measurement'");

    // THE SEAM. Connection::decisionSnrDb() is a one-line delegation to this, so testing
    // the selector here covers the wiring.
    CHECK(std::fabs(decisionSnrFromWire(kConnectSnrStaleSentinelDb, 14.5f) - 14.5f) < 1e-4f,
          "a stale wire value must fall back to the last real measurement");
    CHECK(std::fabs(decisionSnrFromWire(std::numeric_limits<float>::quiet_NaN(), 9.0f) - 9.0f)
              < 1e-4f,
          "a non-finite wire value must fall back too");
    CHECK(std::fabs(decisionSnrFromWire(17.25f, 3.0f) - 17.25f) < 1e-4f,
          "a FRESH wire value must be used as-is — the fallback must not shadow real data");
    // Degenerate but reachable: if there is no real measurement either, the selector must
    // pass the fallback through unchanged rather than inventing a number. The caller keeps
    // whatever validity contract measured_snr_db_ carries; this must not paper over it.
    CHECK(decisionSnrFromWire(kConnectSnrStaleSentinelDb, kConnectSnrStaleSentinelDb) ==
              kConnectSnrStaleSentinelDb,
          "with no real measurement the selector must not fabricate one");
}


// ── The ACK timeout must be a FUNCTION of frames outstanding ──
// A timeout computed once per mode change from arq_.getWindowSize() makes the tail of a
// transfer — ONE frame outstanding, ~1.27 s of airtime — still wait the full-window value
// (a rig transfer spent 57 s delivering the last ~1.4 KB of a 50 KB file that way).
//
// This pins the properties the in-flight table depends on. It is a DIFFERENT defect from
// an adaptive RTO floor: that only stops the configured value flooring the RFC6298
// estimate, and it does not help here because srtt is averaged over all round
// trips — mostly full bursts — so the estimator never learns the tail is cheap.
void test_inflight_ack_timeout_scales_with_frames() {
    const auto mod = Modulation::QAM8;
    const auto rate = CodeRate::R2_3;
    const int cw = 12;

    auto timeout_for = [&](size_t n) {
        const uint32_t sack_hold = connection_policy::wideOFDMSackDelayMs(mod, rate, n, cw);
        return connection_policy::computeWideOFDMAckTimeoutMs(mod, rate, n, sack_hold, cw);
    };

    // MONOTONE: more frames in flight can never mean a shorter wait. This is what makes
    // a table indexed by outstanding count safe to consult at any point in a burst.
    uint32_t prev = 0;
    for (size_t n = 1; n <= selective_repeat_arq_policy::kMaxWindow; ++n) {
        const uint32_t t = timeout_for(n);
        CHECK(t >= prev, "ack timeout must be monotone in frames outstanding (n=" << n << ")");
        prev = t;
    }

    // The tail must be MATERIALLY cheaper than a full window, or the change buys nothing.
    const uint32_t t1 = timeout_for(1);
    const uint32_t t8 = timeout_for(8);
    const uint32_t t16 = timeout_for(selective_repeat_arq_policy::kMaxWindow);
    CHECK(t1 * 2 < t8, "a 1-frame tail must cost less than half an 8-frame window's wait");
    CHECK(t1 * 4 < t16, "and far less than a full 16-frame window's");

    // IDENTITY: evaluated at the window size, the table entry the ARQ would use must equal
    // what the legacy scalar path computes — the knob is a reduction for SMALL bursts, not
    // a re-tuning of the configured bound.
    for (size_t win : {size_t{4}, size_t{8}, size_t{16}}) {
        const uint32_t sack_hold = connection_policy::wideOFDMSackDelayMs(mod, rate, win, cw);
        const uint32_t scalar = connection_policy::computeWideOFDMAckTimeoutMs(
            mod, rate, win, sack_hold, cw);
        CHECK(timeout_for(win) == scalar,
              "table[window] must reproduce the legacy scalar exactly (win=" << win << ")");
    }
}

void test_tone_ack_defer_uses_independent_rx_evidence() {
    CHECK(!shouldDeferToneBurstAck(false, 0, false, false),
          "a genuinely quiet receiver should transmit its ACK immediately");
    CHECK(shouldDeferToneBurstAck(true, 0, false, false),
          "a busy carrier sense must defer the ACK");
    CHECK(shouldDeferToneBurstAck(false, 1, false, false),
          "declared burst airtime must defer the ACK even when CCA fades idle");
    CHECK(shouldDeferToneBurstAck(false, 0, true, false),
          "decoder RX evidence must cover asynchronous descriptor-loss ACKs");
    CHECK(!shouldDeferToneBurstAck(false, 0, true, true),
          "fresh evidence must not defer the causally-safe group-boundary ACK");
}

// BUG-ASYNC-ACK-ALWAYS-DROPPED: a pending ACK is held by decoder evidence NEWER than the decode
// that produced it, never by that decode itself (its age outlasted every deadline).
// BUG-BACKSTOP-RACES-RTO: the backstop's re-confirm must END before the sender keys its resend:
// key-up -> anchor training start <= lead-in + full chirp anchor (150 + 1200 ms), then the 14.6 s
// window, the ACK and a 500 ms guard. A 4-frame QPSK R1/2 group (RTO 15.7 s) never fits; an
// 8-frame one at R1/2 (24.4 s) fits a 3.4 s ACK.
void test_anchored_backstop_reconfirm_fit() {
    CHECK(kAnchoredBackstopWindowMs == 14610, "backstop window = 12 s ceiling + descriptor + margin");
    const uint32_t threshold = static_cast<uint32_t>(kDefaultTxLeadInMs) +
                               kWideOFDMFullAnchorExtraMs + kAnchoredBackstopWindowMs + 3400 +
                               kBackstopReconfirmGuardMs;
    CHECK(threshold == 19860, "fit threshold for a 3.4 s ACK");
    CHECK(!anchoredBackstopReconfirmFits(15728, 3400), "4-frame R1/2 group: the ACK lands on the resend");
    CHECK(anchoredBackstopReconfirmFits(24398, 3400), "8-frame R1/2 group: the ACK ends before the resend");
    CHECK(anchoredBackstopReconfirmFits(threshold, 3400), "ending exactly at the guard fits");
    CHECK(!anchoredBackstopReconfirmFits(threshold - 1, 3400), "one ms short does not");
    CHECK(anchoredBackstopReconfirmFits(18590, 850) && !anchoredBackstopReconfirmFits(18590, 3400),
          "a shorter ACK fits where the 100 ms rung does not");
    // BUG-DEFERRED-ACK-INTO-RESEND: a deferred ACK polled `since` ms after the group's anchor.
    // Key-up -> anchor <= 1350 ms; a 3.4 s ACK with the 500 ms guard must end by RTO 15728.
    CHECK(!deferredToneAckCannotEndBeforeResend(-1, 3400, 15728), "no anchor: other gates decide");
    CHECK(!deferredToneAckCannotEndBeforeResend(9000, 3400, 0), "no RTO: other gates decide");
    CHECK(!deferredToneAckCannotEndBeforeResend(10478, 3400, 15728),
          "1350 + 10478 + 3400 + 500 = 15728: ends exactly at the guard");
    CHECK(deferredToneAckCannotEndBeforeResend(10479, 3400, 15728), "one ms later it cannot");
    CHECK(deferredToneAckCannotEndBeforeResend(12500, 3400, 15728),
          "held to the 12 s provisional ceiling, a 3.4 s ACK lands on the resend (GUI seed 46)");
    CHECK(!deferredToneAckCannotEndBeforeResend(12500, 408, 15728),
          "a 0.4 s ACK still ends before it");
    // BUG-ACK-OUTLIVES-RESEND: the cap before keying, from the same arithmetic. Every symbol duration
    // it returns ends by the resend (the deferred check agrees), one ms more does not.
    CHECK(toneAckSymbolMsCapSinceAnchor(-1, 16976, 34) == UINT32_MAX, "no anchor: unknown");
    CHECK(toneAckSymbolMsCapSinceAnchor(5000, 0, 34) == UINT32_MAX, "no RTO: unknown");
    CHECK(toneAckSymbolMsCapSinceAnchor(17000, 16976, 34) == UINT32_MAX,
          "an anchor older than the RTO is another group's: unknown, not a 12 ms ACK");
    for (const int64_t since : {0LL, 4000LL, 8700LL, 10000LL, 14000LL}) {
        const uint32_t cap = toneAckSymbolMsCapSinceAnchor(since, 16976, 34);
        CHECK(!deferredToneAckCannotEndBeforeResend(since, cap * 34, 16976),
              "an ACK at the cap ends before the resend");
        CHECK(deferredToneAckCannotEndBeforeResend(since, (cap + 1) * 34, 16976),
              "one ms per symbol longer does not");
    }
    // Seed 502: RTO 16976, keyed ~10.4 s after the anchor (7.2 s burst + 3.7 s decode lag - lead):
    // the 200 ms rung (6.8 s) no longer fits; 100 ms (3.4 s) does.
    CHECK(toneAckSymbolMsCapSinceAnchor(10400, 16976, 34) < 200 &&
              toneAckSymbolMsCapSinceAnchor(10400, 16976, 34) >= 100,
          "a lagging receiver's ACK drops to the rung that still ends before the resend");
}

void test_deferred_tone_ack_policy() {
    using A = DeferredAckAction;
    // Evidence novelty for a decode-driven ACK.
    CHECK(!deferredToneAckSeesNewInbound(false, false, 1000, 1000, true),
          "the ACK's own decode is not evidence that the peer is still transmitting");
    CHECK(deferredToneAckSeesNewInbound(false, false, 1500, 1000, true),
          "a substantive stamp after the deferral means the peer is still on the air");
    CHECK(!deferredToneAckSeesNewInbound(true, false, 1500, 1000, true) &&
              !deferredToneAckSeesNewInbound(true, true, 1500, 1000, true),
          "a physically-complete group ACK ignores decoder evidence");
    // The backstop TIMER's re-confirm keeps the age rule (BUG-BACKSTOP-RACES-RTO).
    CHECK(deferredToneAckSeesNewInbound(false, true, 1000, 1000, true),
          "a timer re-confirm is held by any evidence within the descriptor-loss hold");
    CHECK(!deferredToneAckSeesNewInbound(false, true, 1000, 1000, false),
          "a timer re-confirm with no evidence for the whole hold is free to send");
    CHECK(toneAckIsTimerReconfirm(10000, 10000) && toneAckIsTimerReconfirm(10200, 10000) &&
              !toneAckIsTimerReconfirm(10000 + kBackstopAckProvenanceMs + 1, 10000) &&
              !toneAckIsTimerReconfirm(9000, 10000),
          "only an ACK emitted right after the backstop stamp is the timer's");
    // Quiet confirmation.
    CHECK(decideDeferredToneAck(false, false, false, 1, false) == A::HOLD &&
              decideDeferredToneAck(false, false, false, 2, false) == A::HOLD,
          "fewer than three consecutive quiet polls hold (F127: fade nulls)");
    CHECK(decideDeferredToneAck(false, false, false, kDeferredAckQuietPolls, false) == A::SEND,
          "three quiet polls send, well before the deadline");
    // Inside the window, any sensor holds.
    CHECK(decideDeferredToneAck(true, false, false, 0, false) == A::HOLD &&
              decideDeferredToneAck(false, true, false, 0, false) == A::HOLD &&
              decideDeferredToneAck(false, false, true, 0, false) == A::HOLD,
          "declared airtime, CCA busy or new decoder evidence hold the ACK");
    // At the deadline.
    CHECK(decideDeferredToneAck(false, false, true, 0, true) == A::DROP,
          "new decoder evidence at the deadline drops (F127: the peer is transmitting)");
    CHECK(decideDeferredToneAck(true, false, false, 0, true) == A::DROP,
          "declared airtime at the deadline drops (F176)");
    CHECK(decideDeferredToneAck(false, true, false, 0, true) == A::SEND,
          "energy-only busy at the deadline sends (F129: mislearned CCA floor)");
    // The bug, end to end: an async ACK deferred right after its decode, then a quiet channel.
    const bool stale_only =
        deferredToneAckSeesNewInbound(false, false, /*last*/ 5000, /*armed*/ 5000, true);
    CHECK(decideDeferredToneAck(false, false, stale_only, kDeferredAckQuietPolls, false) == A::SEND,
          "an async ACK on a quiet channel is sent, not dropped (BUG-ASYNC-ACK-ALWAYS-DROPPED)");
    // Budget: 2.5 s default, or the remaining declared airtime + 0.5 s, capped at 12 s.
    CHECK(deferredToneAckBudgetMs(0) == kAckCcaDeferMs &&
              deferredToneAckBudgetMs(48ull * 4000) == 4500 &&
              deferredToneAckBudgetMs(48ull * 60000) == 12000,
          "defer budget covers the declared airtime, bounded at 12 s");
}

void test_silent_singleton_carries_descriptor_policy() {
    using ultra::protocol::connection_policy::silentSingletonCarriesDescriptor;
    using ultra::protocol::kRungIdxQpskR14;
    using ultra::protocol::kRungIdxQpskR23;
    using ultra::protocol::kRungIdxQam8R23;
    CHECK(silentSingletonCarriesDescriptor(true, 1, kRungIdxQpskR23, 1),
          "a QPSK R2/3 singleton after a silent round carries a descriptor");
    CHECK(silentSingletonCarriesDescriptor(true, 1, kRungIdxQam8R23, 3),
          "and after several");
    CHECK(!silentSingletonCarriesDescriptor(true, 1, kRungIdxQpskR23, 0),
          "a singleton on a heard link stays descriptor-less");
    CHECK(!silentSingletonCarriesDescriptor(true, 1, kRungIdxQpskR14, 2),
          "the bottom rung's silence is the down-crossing's evidence");
    CHECK(!silentSingletonCarriesDescriptor(true, 2, kRungIdxQpskR23, 2),
          "a group already carries one");
    CHECK(!silentSingletonCarriesDescriptor(false, 1, kRungIdxQpskR23, 2),
          "MC-DPSK / no burst transport: unchanged (wideband and 500 Hz OFDM both pad)");
    CHECK(silentSingletonCarriesDescriptor(true, 1, kRungIdxQpskR14, 2,
                                           /*silence_is_crossing_evidence=*/false),
          "a link with no down-crossing (500 Hz) pads at the bottom rung too");
}

void test_unconfirmed_rung_singleton_carries_descriptor_policy() {
    using ultra::protocol::connection_policy::unconfirmedRungSingletonCarriesDescriptor;
    CHECK(unconfirmedRungSingletonCarriesDescriptor(true, 1, true),
          "a singleton on a rung the peer has not confirmed carries the descriptor");
    CHECK(!unconfirmedRungSingletonCarriesDescriptor(true, 1, false),
          "once an ACK confirms the rung, singletons stay descriptor-less");
    CHECK(!unconfirmedRungSingletonCarriesDescriptor(true, 2, true),
          "a group already carries one");
    CHECK(!unconfirmedRungSingletonCarriesDescriptor(false, 1, true),
          "MC-DPSK / no burst transport: unchanged");
}

void test_flat_fading_rung_command_is_climb_only() {
    using ultra::protocol::kRungIdxNone;
    using ultra::protocol::kRungIdxQpskR34;
    using ultra::protocol::kRungIdxQam8R23;
    using ultra::protocol::kRungIdxQam16R23;
    CHECK(flatFadingRungCommand(kRungIdxQam8R23, kRungIdxQpskR34, false) == kRungIdxQam8R23,
          "a live incumbent is held against a demotion");
    CHECK(flatFadingRungCommand(kRungIdxQam8R23, kRungIdxQpskR34, true) == kRungIdxQpskR34,
          "a dead incumbent is left");
    CHECK(flatFadingRungCommand(kRungIdxQpskR34, kRungIdxQam8R23, false) == kRungIdxQam8R23,
          "climbs pass");
    CHECK(flatFadingRungCommand(kRungIdxQam8R23, kRungIdxQam8R23, false) == kRungIdxQam8R23 &&
              flatFadingRungCommand(kRungIdxQam8R23, kRungIdxNone, false) == kRungIdxNone &&
              flatFadingRungCommand(kRungIdxNone, kRungIdxQam16R23, false) == kRungIdxQam16R23,
          "hold / no command / no incumbent pass unchanged");
}

void test_awgn_selection_takes_physical_over_distorted_reading() {
    // AWGN class (fading 0): within the two error budgets the reading stands.
    CHECK(std::fabs(connectSelectionSnrDb(9.0f, 0.0f, true, false, 11.5f, 3, 1.0f) - 9.0f) < 1e-4f,
          "a reading within 3 dB of the physical stands");
    CHECK(std::fabs(connectSelectionSnrDb(9.0f, 0.0f, true, false, 9.5f, 3, 1.0f) - 9.0f) < 1e-4f,
          "agreeing readings: unchanged");
    // The 500 Hz handshake behind an IF filter (GUI): data-aided 4.6 against physical 12.8.
    CHECK(std::fabs(connectSelectionSnrDb(4.6f, 0.0f, true, false, 12.8f, 3, 1.0f) - 12.8f) < 1e-4f,
          "a distortion-limited reading yields to the physical channel SNR");
    CHECK(std::fabs(connectSelectionSnrDb(4.6f, 0.0f, true, false, 0.0f, 0, 1.0f) - 4.6f) < 1e-4f,
          "no physical evidence: the reading stands");
    CHECK(std::fabs(connectSelectionSnrDb(4.6f, 0.0f, true, false, 12.8f, 1, 0.0f) - 4.6f) < 1e-4f,
          "one physical sample proves no steadiness: the reading stands");
    CHECK(std::fabs(connectSelectionSnrDb(4.6f, 0.0f, true, false, 12.8f, 3, 6.0f) - 4.6f) < 1e-4f,
          "scattered physical samples (a fade read as AWGN): the reading stands");
    CHECK(std::fabs(connectSelectionSnrDb(4.6f, 0.0f, true, false, 12.8f, 3) - 4.6f) < 1e-4f,
          "no spread given (the follow's pick): the rule is off");
    CHECK(std::fabs(connectSelectionSnrDb(12.0f, 0.0f, true, false, 8.0f, 3, 1.0f) - 12.0f) < 1e-4f,
          "a physical BELOW the reading never lowers an AWGN selection");
}

void test_anchored_backstop_payload_evidence_forbids_fake_crater() {
    CHECK(shouldGradeAnchoredBackstopAsCrater(/*payload_seen=*/false),
          "an anchored timeout with no decoded payload may retain zero-progress recovery");
    CHECK(!shouldGradeAnchoredBackstopAsCrater(/*payload_seen=*/true),
          "decoded fallback payload must never be reported to the selector as k=0/M=5");
}

void test_scripted_disconnect_quit_requires_protocol_completion() {
    using ultra::protocol::connection_policy::scriptedDisconnectQuitReady;

    CHECK(!scriptedDisconnectQuitReady(false, 8000),
          "the former fixed 8-second deadline must not quit while DISCONNECTING");
    CHECK(!scriptedDisconnectQuitReady(false, 30000),
          "the protocol timeout duration must not substitute for an observed state transition");
    CHECK(!scriptedDisconnectQuitReady(false, 100000),
          "even a very old request must not be labelled complete without state evidence");
    CHECK(!scriptedDisconnectQuitReady(true, 1999),
          "an observed disconnect retains its short diagnostic log grace");
    CHECK(scriptedDisconnectQuitReady(true, 2000),
          "an observed disconnect may quit exactly at the log-grace boundary");
}

void test_ladder_papr_correction() {
    // Peak-limited TX: OFDM judged at measured - offset, MC-DPSK at the measured SNR.
    const float awgn_floor = ofdmEntryFloorAwgnDb();
    const float awgn = 0.0f;   // fading index -> AWGN class
    const float good = 0.30f;  // -> GOOD class
    bool same = true;
    for (float snr = 0.0f; snr <= 30.0f; snr += 0.5f) {
        same = same &&
               selectLadderRungPaprCorrected(snr, awgn, 0.0f).id == selectLadderRung(snr, awgn).id &&
               selectLadderRungPaprCorrected(snr, good, 0.0f).id == selectLadderRung(snr, good).id;
    }
    CHECK(same, "PAPR correction: a zero offset reproduces the plain ladder at every SNR");
    // A measured 7 dB AWGN reading on a TX whose OFDM peak costs enough to judge OFDM 0.5 dB under the
    // active floor: the MC-DPSK pick is made at the measured 7 dB on the MC-DPSK rungs' own floors -
    // DQPSK (6 dB) - not at "just under the OFDM floor" (which, at a low floor, is the deepest
    // fallback).
    const float offset_under_floor = 7.0f - (awgn_floor - 0.5f);
    CHECK(selectLadderRung(7.0f, awgn).id == LadderRungId::OFDM_CHIRP &&
              selectLadderRungPaprCorrected(7.0f, awgn, offset_under_floor).id == LadderRungId::ROBUST,
          "PAPR correction: AWGN 7 dB with OFDM judged under its floor stays MC-DPSK, at DQPSK");
    CHECK(selectLadderRungPaprCorrected(awgn_floor + 3.5f, awgn, 3.4f).id == LadderRungId::OFDM_CHIRP,
          "PAPR correction: OFDM still entered once it clears its floor after the offset");
    // The waveform follow judges against its own floors (validated on the session's data-scale
    // readings): between the entry floor and the follow floor the connect pick enters OFDM and the
    // follow stays on MC-DPSK.
    {
        const float shift = ofdmFollowFloorShiftDb(awgn);
        CHECK(std::fabs(awgn_floor + shift - kOFDMFollowFloorAwgnDb) < 1e-4f,
              "follow floor shift: the AWGN follow floor is the validated 2.5 dB");
        if (shift > 0.5f) {
            const float judged_between = awgn_floor + 0.5f * shift;  // over the entry, under the follow
            CHECK(selectLadderRungPaprCorrected(judged_between, awgn, 0.0f, 0.0f).id ==
                          LadderRungId::OFDM_CHIRP &&
                      selectLadderRungPaprCorrected(judged_between, awgn, 0.0f, shift).waveform ==
                          WaveformMode::MC_DPSK,
                  "follow floor shift: the entry enters OFDM where the follow keeps MC-DPSK");
        }
    }
    CHECK(selectLadderRungPaprCorrected(ofdmEntryFloorGoodDb() + 2.0f, good, 3.4f).waveform ==
                  WaveformMode::MC_DPSK &&
              selectLadderRungPaprCorrected(ofdmEntryFloorGoodDb() + 4.0f, good, 3.4f).waveform ==
                  WaveformMode::OFDM_CHIRP,
          "PAPR correction: the Good floor shifts by the offset the same way");
    CHECK(selectLadderRungPaprCorrected(awgn_floor - 2.0f, awgn, 3.4f).id ==
              selectLadderRung(awgn_floor - 2.0f, awgn).id,
          "PAPR correction: below the OFDM floor the MC-DPSK pick is the measured-SNR one");
    // Peak control lifts the OFDM body above the DPSK payload (offset -2.9 dB): OFDM
    // is judged ABOVE the reading, so a reading under the floor enters OFDM once reading + 2.9
    // clears it; below that the MC-DPSK pick is still the measured-SNR one.
    CHECK(selectLadderRung(awgn_floor - 2.0f, awgn).waveform == WaveformMode::MC_DPSK &&
              selectLadderRungPaprCorrected(awgn_floor - 2.0f, awgn, -2.9f).id ==
                  LadderRungId::OFDM_CHIRP,
          "PAPR correction: a negative offset enters OFDM below the reading's floor");
    CHECK(selectLadderRungPaprCorrected(awgn_floor - 3.5f, awgn, -2.9f).id ==
              selectLadderRung(awgn_floor - 3.5f, awgn).id,
          "PAPR correction: a negative offset still leaves a reading too far under the floor "
          "on its MC-DPSK pick");
}

// BUG-TNC-BITRATE-NOMINAL: a TNC's BITRATE reports the rung's information rate, from the same frame
// capacity and airtime the ARQ uses: ordered by rung, OFDM above MC-DPSK, and within the raw ceiling.
static void test_session_data_rate_orders_the_rungs() {
    using namespace connection_policy;
    const uint32_t q12 = sessionDataRateBps(WaveformMode::OFDM_CHIRP, Modulation::QPSK,
                                            CodeRate::R1_2, 8, 0, 0);
    const uint32_t q34 = sessionDataRateBps(WaveformMode::OFDM_CHIRP, Modulation::QPSK,
                                            CodeRate::R3_4, 8, 0, 0);
    const uint32_t fsk = sessionDataRateBps(WaveformMode::MC_DPSK, Modulation::MFSK16,
                                            CodeRate::R1_4, 3, 8, 1024);
    const uint32_t dq = sessionDataRateBps(WaveformMode::MC_DPSK, Modulation::DQPSK,
                                           CodeRate::R1_4, 3, 8, 1024);
    CHECK(q12 > 0 && q34 > q12, "a higher OFDM code rate carries more");
    CHECK(fsk > 0 && dq > fsk, "DQPSK carries more than 16-FSK");
    CHECK(q12 > dq, "OFDM QPSK R1/2 carries more than any MC-DPSK rung");
    // Raw ceiling: 47 data carriers x 2 bits x 1/2 x 46.875 symbols/s (minus the CP) ~ 2.2 kbps.
    CHECK(q12 < 2300, "the rate never exceeds the rung's raw ceiling");
    CHECK(sessionDataRateBps(WaveformMode::MC_DPSK, Modulation::DQPSK, CodeRate::R1_4, 3, 0, 0) == 0,
          "an unknown MC-DPSK geometry reports no rate");
}

int main() {
    test_session_data_rate_orders_the_rungs();
    // The base burst-airtime ceiling is latched once: pin it to the production 8600 ms.
    setenv("ULTRA_MAX_BURST_AIRTIME_MS", "8600", 1);

    test_fading_labels_and_capabilities();
    test_ladder_rung_selection();
    test_ladder_papr_correction();
    test_wide_ofdm_timing_and_timeout();
    test_narrow_ofdm_timing_and_timeout();
    test_mc_dpsk_window_timing();
    test_ofdm_profile_selection();
    test_negotiated_mode_selection();
    test_channel_snr_pick();
    test_auto_data_mode_boundaries();
    test_recommend_cw_count();
    test_candidate_specific_burst_geometry();
    test_unified_burst_ack_timeout();
    test_fading_index_classes();
    test_connect_affine_basis();
    test_connect_selection_needs_physical_evidence();
    test_mcdpsk_rate_controller();
    test_mcdpsk_inflight_timeout_table();
    test_retx_trough_defer();
    test_connect_snr_pool_population_and_identity();
    test_connect_snr_pool_tc_clustering();
    test_connect_snr_pool_single_insert_is_identity();
    test_connect_snr_pool_trough_suppression();
    test_connect_snr_pool_wire_freshness();
    test_connect_fading_pool_aggregate();
    test_stale_snr_sentinel_is_screened_from_decisions();
    test_inflight_ack_timeout_scales_with_frames();
    test_tone_ack_defer_uses_independent_rx_evidence();
    test_deferred_tone_ack_policy();
    test_anchored_backstop_reconfirm_fit();
    test_anchored_backstop_payload_evidence_forbids_fake_crater();
    test_silent_singleton_carries_descriptor_policy();
    test_unconfirmed_rung_singleton_carries_descriptor_policy();
    test_flat_fading_rung_command_is_climb_only();
    test_awgn_selection_takes_physical_over_distorted_reading();
    test_scripted_disconnect_quit_requires_protocol_completion();

    if (tests_failed != 0) {
        std::cout << "ConnectionPolicy: " << (tests_run - tests_failed)
                  << "/" << tests_run << " passed\n";
        return 1;
    }

    std::cout << "ConnectionPolicy: " << tests_run << "/" << tests_run << " passed\n";
    return 0;
}
