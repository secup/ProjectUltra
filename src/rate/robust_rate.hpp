#pragma once

// rate's choice among the robust rungs in a call (docs/design/rate.md, The controller): each
// burst's frames say how every neighbouring rung would have done, and the receiver commands the
// rung with the most goodput, one step at a time. Up only on a burst that carried frames, and a
// rung that was stepped up to and carried nothing waits 1, 2, 4 .. 16 bursts before the next try:
// link's fresh send count after each obeyed command then cannot keep a transfer alive forever.

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "rate/decode_odds.hpp"
#include "rate/ladder_rate.hpp"

namespace ultra::rate {

// The bursts whose frames rate weighs: one burst is one look at a fading channel (<= 19 s of
// air), two give a second, later look while a change is still answered within two turns.
inline constexpr std::size_t kWindowBursts = 2;

// The longest wait, in bursts, before stepping up again to a rung that carried nothing: probes of
// a rung the channel never carries then take about 2 bursts in 17 (a try lasts two: the window's
// second look).
inline constexpr int kMaxHoldBursts = 16;
// How far the first OFDM rung must beat this one, joined, to be tried: a crossing that fails costs
// more than one that is put off (docs/design/rate.md, The controller).
inline constexpr double kCrossingGain = 1.5;

class RobustRate {
   public:
    // full_rate: every rung's full rate (LadderRate), rung 4's for the crossing up.
    RobustRate(RungCode first, const LadderRate& full_rate);

    // A burst's frames, read at `rung`, the rung its chirp's mark names (empty: nothing to
    // weigh). Returns the rung to want next (link::RungCommander::want): the rung of the most
    // expected goodput among `rung`, every rung below it, and the one above it when the burst
    // carried a frame and that rung's wait is over; above rung 3 that is OFDM rung 4, the crossing
    // up (its odds from the frames' carrier SNR on rung 4's carrier curve). Down steps go as far
    // as the readings say, up steps one rung.
    RungCode burst(RungCode rung, std::span<const FrameReading> frames);

    // The expected goodput of `rung` on the frames weighed, file bytes per second: its full rate
    // times their mean odds, what the robust rungs are weighed by; and over the sends a frame
    // takes, a failed copy joined with the next (rate.md, Sends a frame takes), what the crossing
    // up is.
    double goodput(RungCode rung) const;
    double joinedGoodput(RungCode rung) const;

    // Active again after the OFDM side (rate.md, The crossing and the connect pick): `rung`, a
    // robust rung, settled, the window empty (the other side's readings are of another
    // waveform's shape), every wait kept.
    void enter(RungCode rung);

    // A crossing up that did not hold (the engine's to judge: a drop back across before the OFDM
    // side settled a window of its own, kOfdmWindowBursts with an accepted member, or a command to
    // cross that never settled): the first OFDM rung's wait doubles, 1, 2, 4 .. kMaxHoldBursts,
    // and that many robust bursts settled from now, the return burst first, may not step up to it.
    // crossingHeld: one that held; the wait clears.
    void crossingFailed();
    void crossingHeld();

    // How many of the next bursts settled may not step up to `rung`; 0: the next one may.
    std::int64_t waitBefore(RungCode rung) const;

   private:
    void noteStep(RungCode rung, bool carried);
    void wait(RungCode rung);               // an up step to `rung` failed: its wait doubles
    bool mayStepUpTo(RungCode rung) const;  // within burst(), this burst counted

    RungCode current_;
    RungCode previous_;  // the rung of the burst before
    LadderRate full_rate_;
    std::vector<std::vector<FrameReading>> window_;  // the last kWindowBursts bursts' frames
    std::array<int, kMaxRungCode + 1> hold_{};       // the next wait before an up step, per rung
    std::array<std::int64_t, kMaxRungCode + 1> held_until_{};  // the burst it may be tried at
    std::int64_t bursts_ = 0;
};

}  // namespace ultra::rate
