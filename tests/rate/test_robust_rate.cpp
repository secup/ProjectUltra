#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "rate/decode_odds.hpp"
#include "rate/robust_rate.hpp"

namespace ultra::rate {

namespace {

// Each robust rung's goodput when every frame decodes: twice the rung below's.
double fullRate(RungCode rung) {
    return static_cast<double>(1U << (rung.value - 1U));
}

// A burst of three frames at `rung`, each with `information` bits per coded bit and carrier
// SNR `carrier_snr_db`, decoded or not.
std::vector<FrameReading> burstAt(std::uint8_t rung, double information, double carrier_snr_db,
                                  bool decoded) {
    return std::vector<FrameReading>(3, FrameReading{.rung = RungCode{rung},
                                                     .bit_information = information,
                                                     .carrier_snr_db = carrier_snr_db,
                                                     .decoded = decoded});
}

}  // namespace

// The expected goodput is a rung's full rate times the mean of every weighed frame's odds there.
// Spread frames at 12 dB carrier read 11.5 dB on 16-FSK's scale (the pair's shift, -0.47 dB), 7
// widths over rung 2's x50: rung 2 at its full rate.
ULTRA_TEST(goodputIsTheFullRateTimesTheMeanOdds) {
    RobustRate rate(RungCode{1}, fullRate);
    const std::vector<FrameReading> frames = burstAt(1, 0.545, 12.0, true);
    rate.burst(RungCode{1}, frames);
    CHECK_NEAR(rate.goodput(RungCode{2}), 2.0 * decodeOdds(frames[0], RungCode{2}), 1e-12);
    CHECK(rate.goodput(RungCode{2}) > 1.99);
}

// On a channel that carries everything the receiver climbs one rung a burst, and stays on top.
ULTRA_TEST(aStrongChannelClimbsOneRungABurst) {
    RobustRate rate(RungCode{1}, fullRate);
    CHECK(rate.burst(RungCode{1}, burstAt(1, 0.95, 30.0, true)) == RungCode{2});
    CHECK(rate.burst(RungCode{2}, burstAt(2, 0.95, 30.0, true)) == RungCode{3});
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.95, 30.0, true)) == RungCode{3});
}

// A long clean run on AWGN at -8 dB, at the readings measured there (rate.md, The curves): spread
// frames read 9.42 dB carrier (-8 dB plus spread's 17.42 dB offset), 16-FSK R1/2 frames 9.41 dB
// and 0.889 bits. Through the pair's shift rung 2 reads 0.95 (goodput 1.9 against rung 1's 1),
// so rung 1 wants rung 2 on its first burst, and the receiver holds rung 2 through the run:
// DQPSK R1/4 reads dead there (-2.3 dB on its scale).
ULTRA_TEST(aLongCleanRunOfSpreadFramesClimbsToRungTwo) {
    RobustRate rate(RungCode{1}, fullRate);
    RungCode rung = rate.burst(RungCode{1}, burstAt(1, 0.9, 9.42, true));
    CHECK(rung == RungCode{2});
    for (int burst = 0; burst < 20; ++burst)
        rung = rate.burst(rung, rung == RungCode{1} ? burstAt(1, 0.9, 9.42, true)
                                                    : burstAt(2, 0.889, 9.41, true));
    CHECK(rung == RungCode{2});
}

// No up step on a burst that carried nothing at its rung, however good its frames read; an empty
// burst keeps the rung.
ULTRA_TEST(anUpStepNeedsAFrameCarried) {
    RobustRate rate(RungCode{1}, fullRate);
    CHECK(rate.burst(RungCode{1}, burstAt(1, 0.95, 30.0, false)) == RungCode{1});
    CHECK(rate.burst(RungCode{2}, {}) == RungCode{2});
}

// When the channel fails the top rung the receiver steps down: one burst that carries nothing
// after one that carried all is a draw it holds (two looks); the second sends it down, to the
// best rung below.
ULTRA_TEST(aFailingChannelStepsDownOnItsSecondLook) {
    RobustRate rate(RungCode{3}, fullRate);
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.95, 30.0, true)) == RungCode{3});
    // DQPSK at 0 dB carrier: dead at its own rung, 16-FSK R1/2 nearly certain.
    rate.burst(RungCode{3}, burstAt(3, 0.1, 0.0, false));
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.1, 0.0, false)) == RungCode{2});
}

// A rung the readings overrate (here 16-FSK R1/2: spread frames at 8.97 dB carrier predict it
// 91 %, and it carries nothing) is tried again after 1, 2, 4 .. 16 bursts. A try lasts two bursts
// (the window's second look), so over 400 bursts the receiver spends about 2 in 17 there, under 1
// in 7; each try comes no sooner after the one before than that one did, until the wait reaches 16.
ULTRA_TEST(anOverratedRungIsTriedLessAndLessOften) {
    RobustRate rate(RungCode{1}, fullRate);
    RungCode rung{1};
    std::size_t at_two = 0;
    std::vector<std::size_t> tries;
    for (std::size_t burst = 0; burst < 400; ++burst) {
        const bool up = rung == RungCode{2};
        at_two += up ? 1 : 0;
        const RungCode before = rung;
        rung = rate.burst(rung, up ? burstAt(2, 0.3, 0.0, false) : burstAt(1, 0.6, 8.97, true));
        if (before == RungCode{1} && rung == RungCode{2}) tries.push_back(burst);
    }
    CHECK(at_two * 7 < 400);
    CHECK(tries.size() >= 6);
    for (std::size_t k = 2; k < tries.size(); ++k)
        CHECK(tries[k] - tries[k - 1] >= tries[k - 1] - tries[k - 2] ||
              tries[k] - tries[k - 1] >= 16);
}

// Codex on the rate branch: a fade that leaves only the bottom rung usable sent the receiver one
// rung down a burst, through a dead middle rung. DQPSK frames at -7.5 dB carrier (-13.4 dB on
// AWGN, where spread decodes all and 16-FSK R1/2 none) read 3.65 dB on spread's scale and 4.2 dB
// on 16-FSK's: spread R3/14 0.80, 16-FSK R1/2 1.2 % (goodput 0.024 against 0.80), so the second
// look goes straight to rung 1.
ULTRA_TEST(aDeepFadeStepsDownToTheBestRungAtOnce) {
    RobustRate rate(RungCode{3}, fullRate);
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.95, 30.0, true)) == RungCode{3});
    rate.burst(RungCode{3}, burstAt(3, 0.05, -7.5, false));
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.05, -7.5, false)) == RungCode{1});
    CHECK(rate.goodput(RungCode{1}) > 10.0 * rate.goodput(RungCode{2}));
}

}  // namespace ultra::rate
