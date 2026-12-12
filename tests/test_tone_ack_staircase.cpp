// The tone-burst ACK's symbol duration (gui/modem/tone_ack_staircase.hpp), shared by the GUI and the
// TNC: BUG-ACK-STAIRCASE-SLOW-ON-DROP (a drop lengthens the next ACK at once), BUG-TNC-ACK-FIXED-25MS
// (one rule for both frontends). Since 2026-12-11 it reads each frame's CHANNEL SNR (the dial,
// INV-SNR-SCALE-001), whatever waveform carried the frame: the edges below are the sweep's
// (tone_burst_constants.hpp) less snr_scale::kAckSweepToDialDb (0.92 dB, phy/core/snr_scale.hpp):
//   AWGN    12 ms from +0.08, 25 from -2.92, 50 from -5.92, 100 from -8.92, 200 below
//   fading  12 ms from +12.08, 25 from +1.08, 50 from -2.92, 100 from -8.92, 200 below
#include "gui/modem/tone_ack_staircase.hpp"

#include <cmath>
#include <iostream>

using ultra::gui::ToneAckStaircase;
namespace tba = ultra::waveform::tone_burst_ack;

namespace {
int failures = 0;
#define CHECK(cond, msg)                                  \
    do {                                                  \
        if (!(cond)) {                                    \
            ++failures;                                   \
            std::cout << "FAIL: " << msg << "\n";         \
        }                                                 \
    } while (0)
}  // namespace

int main() {
    // The table on the dial, edge by edge (the sweep's edges + the margin - snr_scale::kAckSweepToDialDb).
    // (each edge checked 0.03 dB either side: the float sum lands within an ulp of it)
    CHECK(tba::symbolMsForChannelSnr(0.11f) == 12 && tba::symbolMsForChannelSnr(0.05f) == 25,
          "AWGN 12 ms edge on the dial: -1 + 2 (margin) - 0.92 = +0.08");
    CHECK(tba::symbolMsForChannelSnr(-2.89f) == 25 && tba::symbolMsForChannelSnr(-2.95f) == 50,
          "AWGN 25 ms edge on the dial: -2.92");
    CHECK(tba::symbolMsForChannelSnr(-5.89f) == 50 && tba::symbolMsForChannelSnr(-5.95f) == 100,
          "AWGN 50 ms edge on the dial: -5.92");
    CHECK(tba::symbolMsForChannelSnr(-8.89f) == 100 && tba::symbolMsForChannelSnr(-8.95f) == 200,
          "AWGN 100 ms edge on the dial: -8.92");
    CHECK(tba::symbolMsForChannelSnr(12.11f, true) == 12 && tba::symbolMsForChannelSnr(12.05f, true) == 25,
          "fading 12 ms edge on the dial: 11 + 2 - 0.92 = 12.08");
    CHECK(tba::symbolMsForChannelSnr(1.11f, true) == 25 && tba::symbolMsForChannelSnr(1.05f, true) == 50,
          "fading 25 ms edge on the dial: +1.08");
    {
        ToneAckStaircase s;
        const auto c = s.choose();
        CHECK(c.symbol_ms == 25 && !c.measured, "no frame yet: the 25 ms baseline, unmeasured");
    }
    {
        // A frame without a channel SNR (one read off its chirp, a stranger's) leaves the staircase
        // as it was: ITU Good 1 dB, then such a frame.
        ToneAckStaircase s;
        for (int i = 0; i < 5; ++i) s.noteFrame(1.0f, 0.5f);
        const uint32_t before = s.choose().symbol_ms;
        s.noteFrame(NAN, NAN);
        CHECK(before == 50 && s.choose().symbol_ms == before,
              "a frame without a channel SNR must not move a fading 1 dB link's ACK (50 ms)");
        // Another station's frame carries its own path's fading index: not this link's column.
        for (int i = 0; i < 5; ++i) s.noteFrame(NAN, 0.02f);
        CHECK(s.choose().fading_present && s.choose().symbol_ms == 50,
              "strangers' AWGN-reading frames must not move this fading link to the AWGN column");
    }
    {
        // ITU Good at 20 dB, then the channel drops to 5 dB.
        ToneAckStaircase s;
        for (int i = 0; i < 5; ++i) s.noteFrame(20.0f, 0.5f);
        CHECK(s.choose().symbol_ms == 12, "a clean fading channel at 20 dB: 12 ms");
        s.noteFrame(5.0f, 0.5f);
        const auto c = s.choose();
        CHECK(c.symbol_ms == 25 && c.snr_used == 5.0f,
              "the first frame after the drop lengthens the ACK at once (5 dB fading: 25 ms), "
              "though the median still reads 20 dB");
        s.noteFrame(20.0f, 0.5f);
        CHECK(s.choose().symbol_ms == 12, "a lone trough lengthened one ACK only");
        s.noteFrame(1.0f, 0.5f);
        CHECK(s.choose().symbol_ms == 50, "1 dB on fading: 50 ms (expected airtime)");
        s.noteFrame(-5.0f, 0.5f);
        CHECK(s.choose().symbol_ms == 100, "-5 dB on fading: 100 ms");
        s.noteFrame(-9.0f, 0.5f);
        CHECK(s.choose().symbol_ms == 200, "-9 dB on fading: the 200 ms floor");
    }
    {
        // A single high frame after a run of low ones does not shorten the ACK (the median holds).
        ToneAckStaircase s;
        for (int i = 0; i < 5; ++i) s.noteFrame(1.0f, 0.5f);
        s.noteFrame(20.0f, 0.5f);
        CHECK(s.choose().symbol_ms == 50, "one crest after a low run: still the low run's ACK");
    }
    {
        ToneAckStaircase s;
        for (int i = 0; i < 5; ++i) s.noteFrame(3.0f, 0.05f);
        CHECK(s.choose().symbol_ms == 12, "AWGN at 3 dB: the AWGN column, 12 ms");
    }
    {
        // One scale: an MC-DPSK session's frames are judged like any other. Its CONNECT measured the
        // fading index (AWGN here); its DATA frames measure none (NaN).
        ToneAckStaircase s;
        s.noteFrame(-5.5f, 0.02f);  // the CONNECT
        for (int i = 0; i < 4; ++i) s.noteFrame(-5.5f, NAN);
        CHECK(!s.choose().fading_present && s.choose().symbol_ms == 50,
              "an MC-DPSK session at AWGN -5.5 dB: the 50 ms rung");
        for (int i = 0; i < 5; ++i) s.noteFrame(-10.0f, NAN);
        CHECK(s.choose().symbol_ms == 200, "AWGN -10 dB (16-FSK): the 200 ms floor");
        for (int i = 0; i < 5; ++i) s.noteFrame(10.0f, NAN);
        CHECK(s.choose().symbol_ms == 12,
              "an MC-DPSK link at AWGN 10 dB keys 12 ms ACKs (before 2026-12-11 never below 25 ms)");
    }
    {
        // BUG-ACK-STAIRCASE-FADING-SPIKE: AWGN 0.5 dB, one frame's fading index reads 0.35 (noise).
        // The column follows the median: the ACK stays on the AWGN column.
        ToneAckStaircase s;
        for (int i = 0; i < 4; ++i) s.noteFrame(0.5f, 0.02f);
        s.noteFrame(0.5f, 0.35f);
        const auto c = s.choose();
        CHECK(!c.fading_present && c.symbol_ms == 12,
              "one noisy fading reading on AWGN must not pick the fading column");
        // A real fading channel reads fading on most frames: the column follows.
        for (int i = 0; i < 3; ++i) s.noteFrame(1.5f, 0.5f);
        CHECK(s.choose().fading_present, "three of five fading frames: the fading column");
    }
    {
        // BUG-ACK-STAIRCASE-UNMEASURED-FADING (TNC ITU Good 8 dB seed 506): an MC-DPSK spell, whose
        // decoder measures no fading index (NaN), then the first OFDM group after the up-crossing
        // reads 1.1 dB with a fading index of 0.385. Counted as 0, the four MC-DPSK frames made the
        // median "AWGN" and the ACK went out at 25 ms, under its fading edge; it was lost.
        ToneAckStaircase s;
        for (int i = 0; i < 4; ++i) s.noteFrame(1.0f, NAN);
        s.noteFrame(1.1f, 0.385f);
        const auto c = s.choose();
        CHECK(c.fading_present, "unmeasured MC-DPSK frames do not outvote a measured fading index");
        CHECK(c.symbol_ms >= 50, "1 dB on fading: 50 ms or longer, not 25 ms");
    }
    {
        // No fading measurement at all: the AWGN column.
        ToneAckStaircase s;
        for (int i = 0; i < 5; ++i) s.noteFrame(3.0f, NAN);
        const auto c = s.choose();
        CHECK(!c.fading_present && c.symbol_ms == 12, "no fading measurement: the AWGN column");
    }
    {
        // A fresh staircase sized on one frame (the tone CONNECT_ACK on its CONNECT): that frame alone.
        ToneAckStaircase s;
        s.noteFrame(-3.5f, 0.0f);
        const auto c = s.choose();
        CHECK(c.measured && c.snr_used == -3.5f && c.symbol_ms == 50,
              "one frame at AWGN -3.5 dB: the 50 ms rung on that frame alone");
    }
    if (failures) {
        std::cout << "ToneAckStaircase: " << failures << " failure(s)\n";
        return 1;
    }
    std::cout << "ToneAckStaircase: all checks passed\n";
    return 0;
}
