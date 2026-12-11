// round_timing (L6, T1): one DATA round, term by term, on ultra::airtime - and the table of what the
// old wideband model (connection_policy::unifiedBurstAckTimeoutMs) prices against it, every rung.
//
// T1 asserts only identities (the burst term is airtime's exact count inside its keying; the RTO is
// the sum of its terms). The table is the evidence the consumer move (T2) is judged on.

#include "protocol/connection_policy.hpp"
#include "protocol/round_timing.hpp"
#include "protocol/waveform_selection.hpp"
#include "ultra/airtime.hpp"
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"

#include <algorithm>
#include <cstdio>
#include <iostream>
#include <string>

using namespace ultra;
using namespace ultra::protocol;
namespace cp = ultra::protocol::connection_policy;
namespace rt = ultra::protocol::round_timing;
namespace tba = ultra::waveform::tone_burst_ack;

static int g_failures = 0;
static int g_checks = 0;
#define CHECK(cond, msg)                                       \
    do {                                                       \
        ++g_checks;                                            \
        if (!(cond)) {                                         \
            ++g_failures;                                      \
            std::cerr << "FAIL: " << (msg) << "\n";            \
        }                                                      \
    } while (0)

static uint32_t ceilMs(uint64_t samples) {
    return static_cast<uint32_t>((samples * 1000 + 47999) / 48000);
}

// The two wideband formulas as they stood before T2 (frozen at d913b4c5): T2 must reproduce them
// exactly through round_timing.
static uint32_t frozenBurstRto(uint32_t burst_ms, uint32_t remaining_data_ms,
                               uint32_t max_data_frame_ms, Modulation control_mod,
                               uint32_t reliability_extra_anchor_ms) {
    const cp::OFDMFrameTiming control_timing = cp::wideOFDMFrameTiming(control_mod, CodeRate::R1_4);
    const uint32_t rx_response_ms = remaining_data_ms / 2u + 3000u;
    const uint32_t decode_margin_ms = std::max<uint32_t>(700, max_data_frame_ms / 2u) + 700u;
    const uint64_t total = static_cast<uint64_t>(burst_ms) + rx_response_ms + decode_margin_ms +
                           control_timing.ack_ms + 1500u + reliability_extra_anchor_ms;
    return static_cast<uint32_t>(std::min<uint64_t>(total, 0xFFFFFFFFull));
}
static uint32_t frozenWindowRto(Modulation mod, CodeRate rate, size_t window_size,
                                uint32_t sack_delay_ms, int cw_count) {
    const int cw = v2::sanitizeFixedFrameCodewords(cw_count);
    const cp::OFDMFrameTiming timing = cp::wideOFDMFrameTiming(mod, rate, cw);
    const size_t window_frames = std::max<size_t>(1, window_size);
    const uint32_t tx_burst_ms = cp::wideOFDMBurstAirtimeMs(mod, rate, window_frames, cw);
    const uint32_t hold = std::max<uint32_t>(
        sack_delay_ms, cp::wideOFDMSackDelayMs(mod, rate, window_frames, cw));
    const uint32_t decode = std::max<uint32_t>(700, timing.data_ms / 2) + 700;
    return std::max<uint32_t>(tx_burst_ms + timing.ack_ms + hold + decode,
                              cp::kWideOFDMAckTimeoutFloorMs);
}

int main() {
    const airtime::Keying keying{static_cast<uint32_t>(cp::kDefaultTxLeadInMs),
                                 static_cast<uint32_t>(cp::kDefaultTxTailMs), 0};

    // Identities, on one shape.
    {
        airtime::BurstShape b;
        b.frame = {airtime::Waveform::OfdmWide, Modulation::QPSK, CodeRate::R1_2, 8};
        b.frames = 5;
        b.chirp = true;
        const rt::DataRound r = rt::dataRound(b, keying, tba::kSymbolMsMidSNR);
        CHECK(r.burst_samples == airtime::burstSamples(b), "the burst term is airtime's count");
        CHECK(r.burst_ms == ceilMs(airtime::keyedSamples(keying, airtime::burstSamples(b))),
              "the burst is priced inside its keying");
        CHECK(r.ack_ms == ceilMs(airtime::toneAckSamples(tba::kSymbolMsMidSNR)) && r.ack_ms == 850,
              "the ACK term is the tone ACK (34 x 25 ms)");
        CHECK(r.rto_ms == r.burst_ms + r.rx_response_ms + r.decode_ms + r.ack_ms + r.guard_ms,
              "the RTO is the sum of its terms");
        const uint64_t frame = airtime::frameSamples(b.frame);
        CHECK(r.rx_response_ms == ceilMs(4 * frame) / 2 + rt::kReceiverResponseFixedMs,
              "the receiver's envelope covers the frames after the first");
        const rt::DataRound s = rt::dataRoundForSamples(airtime::burstSamples(b), 4 * frame, frame,
                                                        keying, tba::kSymbolMsMidSNR);
        CHECK(s.rto_ms == r.rto_ms, "a built burst of the same samples prices the same round");
    }

    // T2 identity: every rung x codewords x frames x control modulation x SACK delay.
    {
        int mismatches = 0, cases = 0;
        const Modulation controls[] = {Modulation::QPSK, Modulation::BPSK};
        for (const auto& rung : kWideCoherentLadder) {
            for (int cw = 1; cw <= 16; ++cw) {
                for (size_t n = 1; n <= 16; ++n) {
                    for (Modulation ctl : controls) {
                        for (uint32_t sack : {0u, 300u, 5000u}) {
                            ++cases;
                            const uint32_t b = cp::unifiedBurstAckTimeoutMs(rung.mod, rung.rate, cw,
                                                                            n, ctl, sack);
                            const uint64_t fs = cp::wideOFDMWireFrameSamplesForCodewords(
                                rung.mod, rung.rate, v2::sanitizeFixedFrameCodewords(cw));
                            const uint64_t ws = cp::wideOFDMWireBurstSamples(
                                rung.mod, rung.rate, n, v2::sanitizeFixedFrameCodewords(cw),
                                false, ctl);
                            const uint32_t fb = frozenBurstRto(
                                cp::postProcessedTxDurationFromSamplesMs(ws),
                                cp::sampleDurationCeilMs((n - 1) * fs), cp::sampleDurationCeilMs(fs),
                                ctl, n > 1 ? cp::kWideOFDMFullAnchorExtraMs : 0u);
                            if (b != fb) ++mismatches;
                            if (cp::computeWideOFDMAckTimeoutMs(rung.mod, rung.rate, n, sack, cw) !=
                                frozenWindowRto(rung.mod, rung.rate, n, sack, cw))
                                ++mismatches;
                        }
                    }
                }
            }
        }
        // the physical-geometry entry directly, over a sweep of its ms inputs
        for (uint32_t burst : {0u, 1u, 5000u, 60000u, 0xFFFFFFF0u})
            for (uint32_t rem : {0u, 1u, 999u, 40000u})
                for (uint32_t fr : {0u, 1399u, 1401u, 9000u})
                    for (uint32_t extra : {0u, cp::kWideOFDMFullAnchorExtraMs}) {
                        ++cases;
                        if (cp::unifiedBurstAckTimeoutFromPhysicalGeometryMs(
                                burst, rem, fr, Modulation::QPSK, extra) !=
                            frozenBurstRto(burst, rem, fr, Modulation::QPSK, extra))
                            ++mismatches;
                    }
        std::printf("T2 identity: %d cases, %d mismatches\n", cases, mismatches);
        CHECK(mismatches == 0, "round_timing reproduces the pre-T2 wideband RTOs bit for bit");
        const rt::LegacyWideRound lr = rt::wideBurstRoundAsPricedToday(10000, 4000, 1500, 200,
                                                                       cp::kWideOFDMFullAnchorExtraMs);
        CHECK(lr.rto_ms == lr.burst_ms + lr.rx_response_ms + lr.decode_ms + lr.legacy_control_ack_ms +
                               lr.guard_ms + lr.legacy_anchor_slack_ms,
              "the legacy burst round is the sum of its named terms");
    }

    // T2b: the legacy burst RTO covers the round priced with its real terms (worst case: lost-tail
    // envelope, p99.9 jitter) at every rung x codewords x frames, for the symbol lengths wideband
    // ACKs use (12/25/50 ms); 100 and 200 ms are reported, not required.
    {
        for (uint32_t sym : {12u, 25u, 50u, 100u, 200u}) {
            int cases = 0, uncovered = 0;
            long worst = 1L << 30;
            std::string worst_at;
            for (const auto& rung : kWideCoherentLadder) {
                for (int cw = 1; cw <= 16; ++cw) {
                    for (size_t n = 1; n <= 16; ++n) {
                        const uint64_t fs = cp::wideOFDMWireFrameSamplesForCodewords(
                            rung.mod, rung.rate, v2::sanitizeFixedFrameCodewords(cw));
                        const uint64_t ws = cp::wideOFDMWireBurstSamples(
                            rung.mod, rung.rate, n, v2::sanitizeFixedFrameCodewords(cw), false,
                            Modulation::QPSK);
                        const uint32_t burst = cp::postProcessedTxDurationFromSamplesMs(ws);
                        const uint32_t rem = cp::sampleDurationCeilMs((n - 1) * fs);
                        const uint32_t fr = cp::sampleDurationCeilMs(fs);
                        const uint32_t legacy = cp::unifiedBurstAckTimeoutMs(rung.mod, rung.rate, cw, n,
                                                                             Modulation::QPSK, 0);
                        const rt::MeasuredWideRound m = rt::wideBurstRoundMeasured(burst, rem, fr, sym);
                        const long spare = static_cast<long>(legacy) - static_cast<long>(m.rto_ms);
                        ++cases;
                        if (spare < worst) {
                            worst = spare;
                            worst_at = std::string(modulationToString(rung.mod)) + " " +
                                       codeRateToString(rung.rate) + " cw=" + std::to_string(cw) +
                                       " N=" + std::to_string(n);
                        }
                        if (spare < 0) ++uncovered;
                    }
                }
            }
            std::printf("T2b cover, %3u ms ACK symbols: %d geometries, least spare %ld ms (%s), %d uncovered\n",
                        sym, cases, worst, worst_at.c_str(), uncovered);
            if (sym <= 50u) {
                CHECK(uncovered == 0, "the legacy RTO covers the measured worst-case round at a "
                                      "wideband ACK symbol");
            }
        }
        const rt::MeasuredWideRound m = rt::wideBurstRoundMeasured(9000, 7000, 1100, 25);
        CHECK(m.rto_ms == m.burst_ms + m.response_ms + m.ack_ms + m.jitter_ms,
              "the measured round is the sum of its named terms");
        CHECK(m.response_ms == rt::receiverResponseFromMs(7000) + rt::decodeLagFromMs(1100),
              "a burst with a tail prices the lost-tail envelope");
        CHECK(rt::wideBurstRoundMeasured(1000, 0, 0, 12).response_ms >= rt::kMeasuredCleanResponseMaxMs,
              "the response is never below the measured clean maximum");
    }

    // The table: every wideband rung at its recommended frame size and a full window's burst
    // (capped by the airtime ceiling as the sender caps it), old model against round_timing.
    //   old       connection_policy::unifiedBurstAckTimeoutMs (descriptor chirp always, a second
    //             full anchor reserved, the ACK priced as a control frame)
    //   warm/cold round_timing with the descriptor chirp dropped (a warm burst after a warm one)
    //             or kept; ACK at 25 ms (T2's no-regression arm floors it at 100 ms: column a100)
    std::printf("%-12s %3s %3s | %7s | %7s %7s %7s | %8s %8s\n", "rung", "cw", "N", "old",
                "warm25", "cold25", "a100", "old-w25", "old-a100");
    for (const auto& rung : kWideCoherentLadder) {
        const int cw = cp::recommendCWCount(rung.mod, rung.rate, WaveformMode::OFDM_CHIRP);
        const size_t window = cp::ofdmWindowSize(rung.mod, rung.rate);
        const size_t n = cp::wideOFDMBurstFrameBudget(rung.mod, rung.rate, cw, window,
                                                      cp::configuredBaseBurstAirtimeMs());
        const uint32_t old_rto = cp::unifiedBurstAckTimeoutMs(rung.mod, rung.rate, cw, n,
                                                              Modulation::QPSK, 0);
        airtime::BurstShape b;
        b.frame = {airtime::Waveform::OfdmWide, rung.mod, rung.rate, cw};
        b.frames = n;
        b.chirp = false;
        const rt::DataRound warm = rt::dataRound(b, keying, tba::kSymbolMsMidSNR);
        b.chirp = true;
        const rt::DataRound cold = rt::dataRound(b, keying, tba::kSymbolMsMidSNR);
        b.chirp = false;
        const rt::DataRound a100 = rt::dataRound(b, keying, tba::kSymbolMsMargSNR);
        std::printf("%-6s %-5s %3d %3zu | %7u | %7u %7u %7u | %8d %8d\n",
                    modulationToString(rung.mod), codeRateToString(rung.rate), cw, n, old_rto,
                    warm.rto_ms, cold.rto_ms, a100.rto_ms,
                    static_cast<int>(old_rto) - static_cast<int>(warm.rto_ms),
                    static_cast<int>(old_rto) - static_cast<int>(a100.rto_ms));
        CHECK(cold.rto_ms > warm.rto_ms, "the descriptor chirp is priced only when it is sent");
    }

    std::cout << "RoundTiming: " << (g_checks - g_failures) << "/" << g_checks << " passed\n";
    return g_failures == 0 ? 0 : 1;
}
