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
