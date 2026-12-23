#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "rate/decode_odds.hpp"
#include "rate/robust_rate.hpp"

namespace ultra::rate {

namespace {

constexpr double kNone = -std::numeric_limits<double>::infinity();

// The engine's full rates at deaf-afters 4800 and 9600 (engine::fullRate, file bytes
// per second: 27, 61, 121 and 746 bps): rung 4 about six times rung 3.
constexpr LadderRate kEngineRate = ladderOf([](RungCode rung) {
    constexpr std::array<double, 4> kBelowFive{3.410641, 7.583418, 15.069319, 93.262170};
    return rung.value >= 1 && rung.value <= 4 ? kBelowFive[rung.value - 1U] : 0.0;
});

// Each robust rung's goodput when every frame decodes: twice the rung below's.
constexpr double fullRate(RungCode rung) {
    return static_cast<double>(1U << (rung.value - 1U));
}
constexpr LadderRate kFullRate = ladderOf(fullRate);
// The same ladder with no OFDM rate: the robust side's own rules, no crossing up to win.
constexpr LadderRate kRobustOnly = ladderOf([](RungCode rung) {
    return rungOfCode(rung)->waveform == Waveform::Ofdm ? 0.0 : fullRate(rung);
});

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
// Spread frames at AWGN -5 dB read 12.28 dB carrier and 0.977 bits per coded bit (the mean of 90
// held-out frames, rate.md, Validation); through that information, their own modulation's, they
// read spread R3/7 15 widths over its x50: rung 2 at its full rate.
ULTRA_TEST(goodputIsTheFullRateTimesTheMeanOdds) {
    RobustRate rate(Band::Wide, RungCode{1}, kFullRate);
    const std::vector<FrameReading> frames = burstAt(1, 0.977, 12.28, true);
    rate.burst(RungCode{1}, frames);
    CHECK_NEAR(rate.goodput(RungCode{2}), 2.0 * decodeOdds(frames[0], RungCode{2}), 1e-12);
    CHECK(rate.goodput(RungCode{2}) > 1.99);
}

// Frames that read the rung above six widths over its x50 give it 1 / (1 + e^-6) of its full rate
// (99.75 %): rung 2 from spread R3/14 frames through their bit information alone (one modulation:
// no carrier SNR heard), rung 3 from spread R3/7 frames through their carrier SNR and the pair's
// shift.
ULTRA_TEST(sixWidthsOverTheRungAbovesX50GiveItNearlyItsFullRate) {
    const double nearly = 1.0 / (1.0 + std::exp(-6.0));
    const std::optional<RobustCurves> curves_two = robustCurves(Band::Wide, RungCode{2});
    const std::optional<RobustCurves> curves_three = robustCurves(Band::Wide, RungCode{3});
    const std::optional<double> shift = carrierShiftDb(Band::Wide, kSpreadScale, kDqpskScale);
    CHECK(curves_two.has_value() && curves_three.has_value() && shift.has_value());
    if (!curves_two || !curves_three || !shift) return;
    const DecodeCurve two = curves_two->information;
    RobustRate rate(Band::Wide, RungCode{1}, kFullRate);
    rate.burst(RungCode{1}, burstAt(1, two.x50 + 6.0 * two.width, kNone, true));
    CHECK_NEAR(rate.goodput(RungCode{2}), fullRate(RungCode{2}) * nearly, 1e-9);
    const DecodeCurve three = curves_three->carrier_snr_db;
    RobustRate upper(Band::Wide, RungCode{2}, kFullRate);
    upper.burst(RungCode{2}, burstAt(2, 0.9, three.x50 + 6.0 * three.width - *shift, true));
    CHECK_NEAR(upper.goodput(RungCode{3}), fullRate(RungCode{3}) * nearly, 1e-9);
}

// On a channel that carries everything the receiver climbs one rung a burst, and from the top
// robust rung crosses to the first OFDM one; without an OFDM rate it stays on top. A spread frame
// without a chirp reading carries no odds to rung 4 (no carrier shift), so on this ladder, each
// rung twice the one below, the first DQPSK burst beside a spread one only ties rung 3 and the
// crossing waits a burst; at the engine's rates it does not (below).
ULTRA_TEST(aStrongChannelClimbsOneRungABurst) {
    RobustRate rate(Band::Wide, RungCode{1}, kFullRate);
    CHECK(rate.burst(RungCode{1}, burstAt(1, 0.95, 30.0, true)) == RungCode{2});
    CHECK(rate.burst(RungCode{2}, burstAt(2, 0.95, 30.0, true)) == RungCode{3});
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.95, 30.0, true)) == RungCode{3});
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.95, 30.0, true)) == kOfdmRungCodes.front());
    RobustRate robust(Band::Wide, RungCode{3}, kRobustOnly);
    CHECK(robust.burst(RungCode{3}, burstAt(3, 0.95, 30.0, true)) == RungCode{3});
}

// A spread frame without a chirp reading counts as no decode at rung 4, yet at the engine's rates
// it does not hold the crossing for a DQPSK-only window: from rung 2, three strong spread frames
// wish rung 3, and the first burst of six DQPSK frames at 16.34 dB carrier (rung 4 at 0.9975
// through the shift) wishes rung 4 with the spread burst still in the window. By hand: a third of
// the frames fail alone (0.335) and the 6 pairs of 45 with no reading in them fail joined (0.134),
// so a frame takes 1 + 0.335 / (1 - 0.134 / 0.335) = 1.56 sends and rung 4 is worth 93.26 / 1.56.
ULTRA_TEST(atTheEnginesRatesOneStrongDqpskBurstCrossesBesideASpreadBurst) {
    const RungCode four = kOfdmRungCodes.front();
    RobustRate rate(Band::Wide, RungCode{2}, kEngineRate);
    CHECK(rate.burst(RungCode{2}, burstAt(2, 0.95, 30.0, true)) == RungCode{3});
    const std::vector<FrameReading> dqpsk(6, FrameReading{.rung = RungCode{3},
                                                          .bit_information = 0.95,
                                                          .carrier_snr_db = 16.34,
                                                          .decoded = true});
    CHECK(rate.burst(RungCode{3}, dqpsk) == four);
    CHECK_NEAR(rate.joinedGoodput(four), 59.8, 0.1);
    CHECK(rate.joinedGoodput(four) > 3.5 * rate.joinedGoodput(RungCode{3}));
}

// A spread frame reads rung 4 by its chirp (decodeOdds): a strong spread burst left in the window
// counts there beside the DQPSK burst, at its chirp's odds, instead of as no decode. Rung 2 still
// climbs to rung 3 first: the up step is the neighbour.
ULTRA_TEST(aSpreadBurstInTheWindowReadsRungFourByItsChirp) {
    const RungCode four = kOfdmRungCodes.front();
    std::vector<FrameReading> spread = burstAt(2, 0.95, 30.0, true);
    for (FrameReading& frame : spread)
        frame.chirp_snr_db = 30.0;
    RobustRate rate(Band::Wide, RungCode{2}, kEngineRate);
    CHECK(rate.burst(RungCode{2}, spread) == RungCode{3});
    const std::vector<FrameReading> dqpsk = burstAt(3, 0.95, 16.34, true);
    CHECK(rate.burst(RungCode{3}, dqpsk) == four);
    const double chirp = decodeOdds(spread.front(), four);
    CHECK(chirp > 0.99);
    CHECK_NEAR(rate.joinedGoodput(four),
               kEngineRate[ladderIndex(four)] * (chirp + decodeOdds(dqpsk.front(), four)) / 2.0,
               1e-4);
}

// A weak fading channel at the engine's rates: rung 3 decodes everything and its frames read rung 4
// at odds of 0.12. Copies never joined would make it worth 0.12 x 93.3 = 11.2 of rung 3's 15.1. A
// second copy joined with the first lies 3 dB higher and decodes at 0.56, so a frame takes
// 1 + 0.88 / (1 - 0.44 / 0.88) = 2.7 sends, 34 a second: the receiver crosses.
ULTRA_TEST(aJoinedSecondCopyIsWorthTheCrossing) {
    const RungCode four = kOfdmRungCodes.front();
    const std::optional<double> shift =
        carrierShiftDb(Band::Wide, kDqpskScale, CarrierScale{rungOfCode(four)->modulation, four});
    const std::optional<DecodeCurve> curve = carrierCurve(Band::Wide, four);
    CHECK(shift.has_value() && curve.has_value());
    if (!shift || !curve) return;
    const double at = curve->x50 + curve->width * std::log(0.12 / 0.88);
    RobustRate rate(Band::Wide, RungCode{3}, kEngineRate);
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.95, at - *shift, true)) == four);
    CHECK_NEAR(rate.joinedGoodput(four), 33.9, 0.5);
}

// A long clean run on AWGN at -11 dB, where rung 2 decodes all its frames, at the readings measured
// there (the means of 90 held-out frames, rate.md, Validation): rung 1's frames 0.648 bits and
// 6.35 dB carrier, rung 2's 0.640 bits and 6.27 dB. By bit information rung 2 reads 0.996 (goodput
// 1.99 against rung 1's 1), so rung 1 wants rung 2 on its first burst, and the receiver holds rung
// 2 through the run: DQPSK R1/4 reads dead there (-6.7 dB on its scale, x50 2.07).
ULTRA_TEST(aLongCleanRunOfSpreadFramesClimbsToRungTwo) {
    RobustRate rate(Band::Wide, RungCode{1}, kFullRate);
    RungCode rung = rate.burst(RungCode{1}, burstAt(1, 0.648, 6.35, true));
    CHECK(rung == RungCode{2});
    for (int burst = 0; burst < 20; ++burst)
        rung = rate.burst(rung, rung == RungCode{1} ? burstAt(1, 0.648, 6.35, true)
                                                    : burstAt(2, 0.640, 6.27, true));
    CHECK(rung == RungCode{2});
}

// No up step on a burst that carried nothing at its rung, however good its frames read; an empty
// burst keeps the rung.
ULTRA_TEST(anUpStepNeedsAFrameCarried) {
    RobustRate rate(Band::Wide, RungCode{1}, kFullRate);
    CHECK(rate.burst(RungCode{1}, burstAt(1, 0.95, 30.0, false)) == RungCode{1});
    CHECK(rate.burst(RungCode{2}, {}) == RungCode{2});
}

// When the channel fails the top rung the receiver steps down: one burst that carries nothing
// after one that carried all is a draw it holds (two looks); the second sends it down, to the
// best rung below.
ULTRA_TEST(aFailingChannelStepsDownOnItsSecondLook) {
    RobustRate rate(Band::Wide, RungCode{3}, kRobustOnly);
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.95, 30.0, true)) == RungCode{3});
    // DQPSK at 0 dB carrier: dead at its own rung; spread R3/7 nearly certain (11.4 dB there).
    rate.burst(RungCode{3}, burstAt(3, 0.1, 0.0, false));
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.1, 0.0, false)) == RungCode{2});
}

// A rung the readings overrate (here spread R3/7: spread R3/14 frames at 0.6 bits predict it
// 98 %, and it carries nothing) is tried again after 1, 2, 4 .. 16 bursts. A try lasts two bursts
// (the window's second look), so over 400 bursts the receiver spends about 2 in 17 there, under 1
// in 7; each try comes no sooner after the one before than that one did, until the wait reaches 16.
ULTRA_TEST(anOverratedRungIsTriedLessAndLessOften) {
    RobustRate rate(Band::Wide, RungCode{1}, kFullRate);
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

// A fade that leaves only the bottom rung usable sent the receiver one rung down a burst, through a
// dead middle rung. DQPSK frames at -12 dB carrier read -1.60 dB on the spread modem's scale (the
// pair's shift, +10.40 dB): rung 1 0.031, rung 2 0.16 %, so the second look goes straight to rung
// 1, the best rung.
ULTRA_TEST(aDeepFadeStepsDownToTheBestRungAtOnce) {
    RobustRate rate(Band::Wide, RungCode{3}, kRobustOnly);
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.95, 30.0, true)) == RungCode{3});
    rate.burst(RungCode{3}, burstAt(3, 0.05, -12.0, false));
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.05, -12.0, false)) == RungCode{1});
    CHECK(rate.goodput(RungCode{1}) > rate.goodput(RungCode{2}));
    CHECK(rate.goodput(RungCode{1}) > rate.goodput(RungCode{3}));
}

// Active again after the OFDM side (rate.md, The crossing and the connect pick): the window starts
// empty, so nothing is weighed yet, and a wait from before is kept.
ULTRA_TEST(enteringAgainEmptiesTheWindowAndKeepsTheWaits) {
    const RungCode first_ofdm = kOfdmRungCodes.front();
    RobustRate rate(Band::Wide, RungCode{3}, kFullRate);
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.95, 30.0, true)) == first_ofdm);
    CHECK(rate.goodput(RungCode{3}) > 0.0);
    rate.crossingFailed();
    rate.enter(RungCode{3});
    CHECK(rate.goodput(RungCode{3}) == 0.0);
    CHECK(rate.waitBefore(first_ofdm) == 1);
    rate.enter(RungCode{2});
    CHECK(rate.waitBefore(first_ofdm) == 1);
}

// A crossing up that does not hold makes the robust side skip 1, 2, 4 .. 16 robust bursts before it
// may cross again, the return burst first (the exact turns, the return included); one that holds
// clears the wait.
ULTRA_TEST(aCrossingThatDoesNotHoldSkipsOneTwoFourToSixteenRobustBursts) {
    const RungCode first_ofdm = kOfdmRungCodes.front();
    RobustRate rate(Band::Wide, RungCode{3}, kFullRate);
    CHECK(rate.waitBefore(first_ofdm) == 0);
    for (const std::int64_t skipped : {1, 2, 4, 8, 16, 16}) {
        rate.crossingFailed();
        rate.enter(RungCode{3});
        for (std::int64_t burst = 0; burst < skipped; ++burst) {
            CHECK(rate.waitBefore(first_ofdm) == skipped - burst);
            rate.burst(RungCode{3}, burstAt(3, 0.95, 30.0, true));
        }
        CHECK(rate.waitBefore(first_ofdm) == 0);
    }
    rate.crossingHeld();
    rate.crossingFailed();
    CHECK(rate.waitBefore(first_ofdm) == 1);  // a wait of 1 again: the return burst
}

}  // namespace ultra::rate

namespace ultra::rate {

// Above rung 3 the robust side's up neighbour is OFDM rung 4 (rate.md, The crossing and the connect
// pick): DQPSK frames read rung 4 on its carrier curve through the DQPSK-to-rung-4 shift, and a
// carried burst there, six widths over rung 4's x50, crosses up. Rung 2 never skips to it.
ULTRA_TEST(rungFourIsTheUpNeighbourOfRungThree) {
    const RungCode four = kOfdmRungCodes.front();
    const std::optional<DecodeCurve> curve = carrierCurve(Band::Wide, four);
    const std::optional<CarrierScale> scale = carrierScale(four);
    CHECK(curve && scale);
    if (!curve || !scale) return;
    const std::optional<double> shift = carrierShiftDb(Band::Wide, kDqpskScale, *scale);
    CHECK(shift.has_value());
    if (!shift) return;
    const double carrier = curve->x50 + 6.0 * curve->width - *shift;
    RobustRate rate(Band::Wide, RungCode{3}, kFullRate);
    const std::vector<FrameReading> frames = burstAt(3, 0.95, carrier, true);
    CHECK(rate.burst(RungCode{3}, frames) == four);
    CHECK_NEAR(rate.joinedGoodput(four), fullRate(four) * curve->at(carrier + *shift), 1e-9);
    RobustRate two(Band::Wide, RungCode{2}, kFullRate);
    CHECK(two.burst(RungCode{2}, burstAt(2, 0.95, 40.0, true)) == RungCode{3});
}

// A call whose band carries no DQPSK rung (500 Hz, full rate 0) steps past it: up from rung 2 to
// rung 4, which a spread frame reads by its chirp. A chirp at -2 dB is worth the crossing on the
// 500 Hz tables and not on wideband's. Wideband, rung 3 is rung 2's neighbour.
ULTRA_TEST(aRungTheBandDoesNotCarryIsSteppedOver) {
    constexpr LadderRate kNarrow =
        ladderOf([](RungCode rung) { return rung == RungCode{3} ? 0.0 : fullRate(rung); });
    std::vector<FrameReading> frames = burstAt(2, 0.95, 40.0, true);
    for (FrameReading& frame : frames)
        frame.chirp_snr_db = -2.0;
    RobustRate misread(Band::Narrow, RungCode{2}, kNarrow);
    CHECK(misread.burst(RungCode{2}, frames) == RungCode{2});
    for (FrameReading& frame : frames)
        frame.band = Band::Narrow;
    RobustRate rate(Band::Narrow, RungCode{2}, kNarrow);
    CHECK(rate.burst(RungCode{2}, frames) == RungCode{4});
    for (FrameReading& frame : frames)
        frame = {.rung = RungCode{2},
                 .bit_information = 0.95,
                 .carrier_snr_db = 40.0,
                 .decoded = true,
                 .chirp_snr_db = 20.0};
    RobustRate wide(Band::Wide, RungCode{2}, kFullRate);
    CHECK(wide.burst(RungCode{2}, frames) == RungCode{3});
}

// At the engine's rates the crossing's own step: a window of DQPSK frames at 4.5 dB carrier
// crosses, joined copies counted and no margin asked; at 3.5 dB it stays.
ULTRA_TEST(theCrossingComesWhereJoinedCopiesMakeRungFourWorthMore) {
    for (const auto& [carrier, wanted] : {std::pair{4.5, 4}, std::pair{3.5, 3}}) {
        RobustRate rate(Band::Wide, RungCode{3}, kEngineRate);
        const std::vector<FrameReading> frames(6, burstAt(3, 0.50, carrier, true).front());
        CHECK(rate.burst(RungCode{3}, frames).value == wanted);
    }
}

// A crossing that did not hold keeps rung 4 out of reach for its wait, however strong the frames.
ULTRA_TEST(aFailedCrossingHoldsRungThreeForItsWait) {
    const RungCode four = kOfdmRungCodes.front();
    RobustRate rate(Band::Wide, RungCode{3}, kFullRate);
    rate.crossingFailed();
    rate.enter(RungCode{3});
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.95, 40.0, true)) == RungCode{3});
    CHECK(rate.burst(RungCode{3}, burstAt(3, 0.95, 40.0, true)) == four);
}

}  // namespace ultra::rate
