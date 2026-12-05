#pragma once

// connection_policy_follow.hpp - waveform follow: up-crossing gate, down-crossing timing.

#include "waveform_selection.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace ultra {
namespace protocol {
namespace connection_policy {

// WAVEFORM FOLLOW: a session crosses between MC-DPSK and wideband OFDM as the channel changes
// (docs/WAVEFORM_FOLLOW_DESIGN_2026_11_11.md), with dual-listen receivers
// (docs/DUAL_LISTEN_DESIGN_2026_11_11.md, INV-DUAL-LISTEN-001): the receiver decodes either waveform
// at any time and follows what arrives; only the sender switches. Always on (Connection::
// waveformFollowActive gates it per QSO: an operator pin, ULTRA_LOCK_RATE or a forced profile keeps
// a session on its waveform). Its switch ULTRA_WAVEFORM_FOLLOW was deleted 2026-12-04 ("0" off; the
// crossing by agreement, "1", went earlier the same day).

// The receiver's evidence for an UP-crossing (MC-DPSK -> OFDM): after each clean MC-DPSK burst the
// connect-time pick runs on the readings of the current MC-DPSK spell; when it names an OFDM rung
// on `run` consecutive clean bursts, the receiver commands that rung. The run starts at ONE burst:
// the two errors cost very differently. Crossing one burst late forgoes (OFDM - MC-DPSK) x one
// MC-DPSK cycle, ~(1000 - 50) bps x 18 s ~ 2 KB; a crossing that fails costs its probation at
// MC-DPSK's rate, ~11-30 s x 50 bps ~ 70-190 bytes. And one burst is no snapshot: its three
// frames span ~15 s, four coherence times of ITU Good. The run doubles after each failed crossing,
// up to 8x (the marginal channel), and resets when a crossing holds (kHeldGroups).
class UpCrossingGate {
public:
    static constexpr int kMinRun = 1;
    static constexpr int kMaxBackoffFactor = 8;
    // A crossing holds once OFDM has delivered this many groups: one delivering group followed by
    // a collapse is a failed crossing, or a marginal channel would cycle at the first run.
    static constexpr int kHeldGroups = 2;

    void reset(int first_run = kMinRun) {
        first_run_ = std::max(kMinRun, first_run);
        run_ = first_run_;
        streak_ = 0;
    }
    int run() const { return run_; }

    // ofdm_rung: the pick's OFDM rung (kRungIdx*) for this burst, kRungIdxNone when it names an
    // MC-DPSK rung. Returns the rung to command, or kRungIdxNone.
    uint8_t observe(bool clean, uint8_t ofdm_rung) {
        if (!clean || ofdm_rung == kRungIdxNone) {
            streak_ = 0;
            return kRungIdxNone;
        }
        if (++streak_ < run_) {
            return kRungIdxNone;
        }
        streak_ = 0;
        return ofdm_rung;
    }
    void crossingFailed() {
        streak_ = 0;
        run_ = std::min(run_ * 2, first_run_ * kMaxBackoffFactor);
    }
    void crossingHeld() { run_ = first_run_; }

private:
    int first_run_ = kMinRun;
    int run_ = kMinRun;
    int streak_ = 0;
};

// The sender's rule: this many rounds in a row without progress at one rung (the collapse
// escape's own evidence, Connection::zero_progress_rounds_: timeouts and empty ACKs alike, reset by
// any progress and by any rung change, so a ladder that is still moving keeps its chance).
inline constexpr int kFollowRoundsWithoutProgressToCross = 2;

// Waveform follow, down on an OFDM link that stopped delivering: when crossing pays. It is the
// ski-rental decision. While OFDM delivers nothing, staying forgoes what MC-DPSK would carry, r_m
// (bytes/s). Crossing costs, once the channel is back, the extra wait to return through MC-DPSK: the
// up-crossing command rides the ACK that ends the first MC-DPSK round after the return, while OFDM
// would have resumed at its own next resend; at a uniform phase the expected difference is
//   tau = (rto_m / 2 + burst_m + ack_m) - rto_o / 2,
// worth tau * r_o, r_o = what OFDM delivered while it worked (measured: Connection's spell meter).
// The deterministic online optimum crosses when the rent paid equals that price,
//   T* = tau * r_o / r_m,
// never worse than twice the hindsight optimum whatever the outage lasts. MC-DPSK carries a few
// percent of OFDM (~3.6 B/s at the middle rung against 43-278 B/s from QPSK R1/4 to 16QAM R2/3),
// so T* runs to minutes for a link that was delivering - past what the air and an operator allow:
// Connection waits min(T*, kFollowPatienceMs) (GUI: crossing after 25-40 s cost 15-30 % on 40 s
// QSB dips and 2 min fades). A link where OFDM delivered nothing has r_o = 0 and crosses on the
// evidence alone; one that barely beat MC-DPSK crosses soon after.
struct FollowReturnCost {
    double mcdpsk_bytes_per_s = 0.0;  // r_m, a round per retransmission timeout
    uint32_t tau_ms = 0;
};
inline FollowReturnCost followReturnCost(uint32_t ofdm_rto_ms, size_t mcdpsk_window,
                                         size_t mcdpsk_payload_bytes, uint32_t mcdpsk_rto_ms,
                                         uint32_t mcdpsk_frame_ms, uint32_t mcdpsk_ack_ms) {
    FollowReturnCost c;
    if (mcdpsk_rto_ms == 0 || mcdpsk_window == 0 || mcdpsk_payload_bytes == 0) {
        return c;
    }
    c.mcdpsk_bytes_per_s = static_cast<double>(mcdpsk_window * mcdpsk_payload_bytes) * 1000.0 /
                           static_cast<double>(mcdpsk_rto_ms);
    const double via_mcdpsk_ms = mcdpsk_rto_ms / 2.0 +
                                 static_cast<double>(mcdpsk_window) * mcdpsk_frame_ms +
                                 mcdpsk_ack_ms;
    c.tau_ms = static_cast<uint32_t>(std::max(0.0, via_mcdpsk_ms - ofdm_rto_ms / 2.0));
    return c;
}
// A fallback MC-DPSK spell (crossed down from an OFDM link that was delivering) starts with one-frame
// bursts. The way back up rides the ACK of the first MC-DPSK burst that starts after the channel
// returns, so the burst length IS the return latency: with full-window bursts OFDM resumed 8-27 s
// later than without follow - the whole dip cost (BUG-FOLLOW-DIP-COST). The full window carries more
// while the drop lasts. With bursts of B and a cycle C = B + ACK + guards, a return at a uniform
// instant of the cycle waits C/2 for the next burst start, then B + ACK: E = C/2 + B + ack, so w-frame
// bursts return 1.5 x (round_W - round_1) later than one-frame bursts. Ski rental: one frame costs
// r_m(W) - r_m(1) bytes per second of spell and saves that much OFDM time on return:
//   T_w = 1.5 x (round_W - round_1) x r_o / (r_m(W) - r_m(1)),  round_w = w x frame + ack + guards,
// ~25 min at 8PSK R2/3 (a dip of any length a QSO sits through); a link that delivered little gets
// the full window within minutes, one that delivered nothing at once.
inline uint64_t followFallbackSmallWindowMs(double ofdm_bytes_per_s, uint32_t frame_ms,
                                            uint32_t ack_ms, size_t full_window,
                                            size_t payload_bytes, uint32_t guards_ms) {
    if (full_window <= 1 || frame_ms == 0 || payload_bytes == 0 || !(ofdm_bytes_per_s > 0.0)) {
        return 0;
    }
    const auto round_ms = [&](size_t w) {
        return static_cast<double>(w) * frame_ms + ack_ms + guards_ms;
    };
    const auto rate = [&](size_t w) {
        return static_cast<double>(w * payload_bytes) * 1000.0 / round_ms(w);
    };
    const double gain = rate(full_window) - rate(1);
    if (!(gain > 0.0)) {
        return 0;
    }
    const double saved_ms = 1.5 * (round_ms(full_window) - round_ms(1));
    return static_cast<uint64_t>(std::min(saved_ms * ofdm_bytes_per_s / gain, 3.6e6));
}

// The operator's patience with a silent link that was delivering, the one policy choice here (the
// ski-rental T* above runs to minutes, unrealistic on the air). Fading deep enough to take OFDM out
// lasts about a second on an ITU Good channel (Rayleigh average fade duration at -14 dB, 0.1 Hz) and
// slow QSB troughs come back within tens of seconds; a band silent for a minute has usually changed
// (absorption, MUF) and is not coming back soon, and a minute of nothing already reads as a dead
// link. A link that was delivering waits min(T*, this); one that barely beat MC-DPSK waits T*.
inline constexpr uint64_t kFollowPatienceMs = 60000;

// T* (ms) for a link that delivered ofdm_bytes_per_s; 0 = cross on the evidence alone.
inline uint64_t followSkiRentalMs(double ofdm_bytes_per_s, const FollowReturnCost& c) {
    if (!(ofdm_bytes_per_s > 0.0) || !(c.mcdpsk_bytes_per_s > 0.0)) {
        return 0;
    }
    const double t = static_cast<double>(c.tau_ms) * ofdm_bytes_per_s / c.mcdpsk_bytes_per_s;
    return static_cast<uint64_t>(std::min(t, 3.6e6));  // an hour bounds the arithmetic
}

}  // namespace connection_policy
}  // namespace protocol
}  // namespace ultra
