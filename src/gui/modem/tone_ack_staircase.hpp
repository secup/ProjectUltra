#pragma once
// The tone-burst ACK's symbol duration (§15.5 staircase) from the receiver's recent frames' CHANNEL
// SNRs - one rule for every frontend: the GUI and the headless TNC (BUG-TNC-ACK-FIXED-25MS).
//
// Rule.
// - The reading: each decoded frame's channel SNR (the dial, INV-SNR-SCALE-001: the same channel
//   whichever waveform carried the frame), the forward link's, the proxy for the reverse link the ACK
//   rides. The median of the last kRing frames (one erasure-slot or trough snapshot cannot move it -
//   BUG-STAIRCASE-SNAPSHOT-INPUT), or the latest frame when that is lower: fast to lengthen, slow to
//   shorten (BUG-ACK-STAIRCASE-SLOW-ON-DROP: after a 20 -> 5 dB drop the median alone holds the
//   pre-drop SNR for three frames and 12 ms ACKs are lost at 0.3-6 dB; a lost ACK costs the sender's
//   whole round, 8-17 s, a needlessly long one at most ~3 s of air).
// - The column: fading when the frames measured fading (>= kFadingAwgnMax), on the median of the last
//   kRing MEASURED fading indices (a frame without one, NaN, is skipped): one frame's index is noisy
//   at low SNR (AWGN 3 dB: 0.00, then 0.35 on the next frame), and that single reading would move an
//   AWGN link's ACK from 0.85 s to the 6.8 s fading floor, past the sender's retransmit timeout
//   (BUG-ACK-STAIRCASE-FADING-SPIKE).
// - The table: tone_burst_constants.hpp, symbolMsForChannelSnr (the sweep's edges on the dial).
// Until 2026-12-11 the staircase read the frame's waveform-specific reading: an OFDM LTS reading
// (1.9-5.4 dB under the dial by the rung's LTS level) in either column, an MC-DPSK data-aided one
// (5.4 dB under the dial on AWGN, and carrying a fade's loss) in the AWGN column only and never
// shorter than the 25 ms baseline (BUG-MCDPSK-ACK-STAIRCASE-BYPASSED), and nothing at all from a
// frame read off its chirp (BUG-ACK-STAIRCASE-NON-SNR-SOURCE). A channel SNR is one quantity on one
// scale, so none of those cases remain; a frame without one leaves the staircase as it was.
// Lock-free: noteFrame runs on the modem RX path, choose on the protocol's ACK callback (which holds
// the protocol mutex, so neither may call into the protocol).
#include <cmath>
#include "protocol/waveform_selection.hpp"  // kFadingAwgnMax
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>

namespace ultra {
namespace gui {

class ToneAckStaircase {
public:
    static constexpr size_t kRing = 5;

    struct Choice {
        uint32_t symbol_ms = waveform::tone_burst_ack::kBaselineSymbolMs;
        float snr_used = 0.0f;     // the channel SNR the rung was chosen on (dB, the dial)
        float snr_current = 0.0f;  // the latest frame's channel SNR
        bool measured = false;     // a frame has measured the channel (else the 25 ms baseline)
        float fading_index = 0.0f;
        bool fading_present = false;
    };

    // A decoded frame of this link: its channel SNR (dB on the dial; NaN when the frame measured
    // none, which leaves the staircase as it was) and its fading index (NaN: unmeasured).
    void noteFrame(float channel_db, float fading_index) {
        // A frame without a channel SNR of this link (another station's, one whose span measured
        // nothing) leaves the staircase as it was, its fading column included.
        if (!std::isfinite(channel_db)) return;
        // NaN = the decoder measured no fading index (an MC-DPSK DATA frame): no evidence either
        // way, so it does not enter the column's median. Counted as 0 ("AWGN"), four MC-DPSK frames
        // outvoted the first OFDM group after an up-crossing that measured 0.385 on ITU Good, and
        // its ACK went out at 25 ms at 1.1 dB, under the 25 ms fading edge (+2 dB): lost, and the
        // sender re-sent the delivered object at 16-FSK-F (TNC Good 8 dB seed 506,
        // BUG-ACK-STAIRCASE-UNMEASURED-FADING).
        if (std::isfinite(fading_index)) {
            fading_.store(fading_index, std::memory_order_relaxed);
            const uint32_t fslot = fading_idx_.fetch_add(1, std::memory_order_relaxed) % kRing;
            fading_ring_[fslot].store(fading_index, std::memory_order_relaxed);
        }
        current_.store(channel_db, std::memory_order_relaxed);
        const uint32_t slot = idx_.fetch_add(1, std::memory_order_relaxed) % kRing;
        ring_[slot].store(channel_db, std::memory_order_relaxed);
    }

    // The duration for an ACK sent now.
    Choice choose() const {
        Choice c;
        const size_t n_snr = std::min<size_t>(idx_.load(std::memory_order_relaxed), kRing);
        c.fading_index = fading_.load(std::memory_order_relaxed);
        // Over the frames seen so far (a new session's first frames are not diluted by
        // placeholder values): the median of n, the mean of two, the frame itself alone.
        const size_t n = std::min<size_t>(fading_idx_.load(std::memory_order_relaxed), kRing);
        if (n >= 1) {
            std::array<float, kRing> f;
            for (size_t i = 0; i < n; ++i) f[i] = fading_ring_[i].load(std::memory_order_relaxed);
            std::sort(f.begin(), f.begin() + n);
            c.fading_index = (n == 2) ? 0.5f * (f[0] + f[1]) : f[n / 2];
        }
        c.fading_present = n >= 1 && c.fading_index >= protocol::kFadingAwgnMax;
        if (n_snr == 0) return c;  // no frame measured the channel yet: the 25 ms baseline
        c.measured = true;
        c.snr_current = current_.load(std::memory_order_relaxed);
        std::array<float, kRing> v;
        for (size_t i = 0; i < n_snr; ++i) v[i] = ring_[i].load(std::memory_order_relaxed);
        std::sort(v.begin(), v.begin() + n_snr);
        const float median = (n_snr == 2) ? 0.5f * (v[0] + v[1]) : v[n_snr / 2];
        c.snr_used = std::min(median, c.snr_current);
        c.symbol_ms = waveform::tone_burst_ack::symbolMsForChannelSnr(c.snr_used, c.fading_present);
        return c;
    }

private:
    std::atomic<float> current_{0.0f};
    std::atomic<float> fading_{0.0f};
    std::array<std::atomic<float>, kRing> ring_{{0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
    std::array<std::atomic<float>, kRing> fading_ring_{{0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
    std::atomic<uint32_t> idx_{0};         // frames with a channel SNR
    std::atomic<uint32_t> fading_idx_{0};  // measured fading indices only
};

}  // namespace gui
}  // namespace ultra
