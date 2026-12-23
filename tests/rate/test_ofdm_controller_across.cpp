#include <optional>

#include "check.hpp"
#include "ofdm_controller_fixture.hpp"
#include "rate/decode_odds.hpp"

namespace ultra::rate {

// Below rung 4 the OFDM side weighs the robust rungs from each member's carrier SNR (rate.md, The
// crossing and the connect pick): a burst nothing OFDM would carry, whose members' LTS reads spread
// R3/7 six widths over its x50 through the rung's shift, drops across to spread; DQPSK, which no
// OFDM reading reaches (the held-out check refused the pair), reads nothing. A member whose LTS the
// meter reads none (below its resolution) casts no vote across, so half the members without one
// leave spread's odds as they were; the burst with none at all, alone, never drops: no evidence is
// never a drop.
ULTRA_TEST(aDeadOfdmBurstDropsAcrossOnItsCarrierSnr) {
    const RungCode four = kOfdmRungCodes.front();
    const std::optional<CarrierScale> scale = carrierScale(four);
    const std::optional<RobustCurves> spread = robustCurves(Band::Wide, RungCode{2});
    CHECK(scale && spread);
    if (!scale || !spread) return;
    const std::optional<double> shift = carrierShiftDb(Band::Wide, *scale, kSpreadScale);
    CHECK(shift.has_value());
    if (!shift) return;
    const double carrier = spread->carrier_snr_db.x50 + 6.0 * spread->carrier_snr_db.width - *shift;
    auto controller = controllerFor(config(four));
    Burst dead(four, -20.0, false);
    for (OfdmSlot& slot : dead.slots)
        slot.carrier_snr_db = carrier;
    const RungCode wish = controller.burst(dead.view);
    CHECK(wish.value >= 1 && wish.value <= 2);
    CHECK_NEAR(controller.expected(RungCode{2}),
               rateOf(RungCode{2}, spread->carrier_snr_db.at(carrier + *shift),
                      spread->carrier_snr_db.at(carrier + *shift + kTwoCopiesDb)),
               1e-9);
    CHECK(controller.expected(RungCode{3}) == 0.0);
    auto halved = controllerFor(config(four));
    Burst half(four, -20.0, false);
    for (std::size_t i = 0; i < half.slots.size(); i += 2)
        half.slots[i].carrier_snr_db = carrier;
    CHECK(halved.burst(half.view) == wish);
    CHECK_NEAR(halved.expected(RungCode{2}), controller.expected(RungCode{2}), 1e-9);
    auto blind = controllerFor(config(four));
    const Burst unheard(four, -20.0, false);
    CHECK(blind.burst(unheard.view) == kNoRung);
    CHECK(blind.expected(RungCode{3}) == 0.0);
}

// A burst whose members' LTS all read none says nothing of the robust rungs: alone it never drops,
// and after a burst with one robust vote that vote stands. One reading among thirteen members
// carries the burst's robust odds; announced members rx never reported failed and left no copy:
// with one read of three announced, a third decode alone and three of the six pairs can.
ULTRA_TEST(aBurstWithoutAReadingAddsNoRobustEvidence) {
    const RungCode four = kOfdmRungCodes.front();
    const std::optional<CarrierScale> scale = carrierScale(four);
    const std::optional<RobustCurves> spread = robustCurves(Band::Wide, RungCode{2});
    CHECK(scale && spread);
    if (!scale || !spread) return;
    const std::optional<double> shift = carrierShiftDb(Band::Wide, *scale, kSpreadScale);
    CHECK(shift.has_value());
    if (!shift) return;
    const double carrier = spread->carrier_snr_db.x50 + 6.0 * spread->carrier_snr_db.width - *shift;
    const double once = spread->carrier_snr_db.at(carrier + *shift);
    const double joined = spread->carrier_snr_db.at(carrier + *shift + kTwoCopiesDb);
    const double one = rateOf(RungCode{2}, once, joined);
    auto controller = controllerFor(config(four));
    Burst voted(four, -20.0, false);
    voted.slots.front().carrier_snr_db = carrier;
    const RungCode wish = controller.burst(voted.view);
    CHECK(wish.value >= 1 && wish.value <= 2);
    CHECK_NEAR(controller.expected(RungCode{2}), one, 1e-9);
    const Burst blind(four, -20.0, false);
    CHECK(controller.burst(blind.view) == wish);
    CHECK_NEAR(controller.expected(RungCode{2}), one, 1e-9);
    auto alone = controllerFor(config(four));
    CHECK(alone.burst(blind.view) == kNoRung);
    auto erased = controllerFor(config(four));
    Burst few(four, -20.0, false, 1);
    few.slots.front().carrier_snr_db = carrier;
    few.view.announced = 3;
    erased.burst(few.view);
    CHECK_NEAR(erased.expected(RungCode{2}),
               rateOf(RungCode{2}, once / 3.0, (joined + 2.0 * once) / 6.0), 1e-9);
}

// A robust vote lives as long as its burst's place in the window: bursts without a reading after it
// neither add to it nor dilute it, and once it has left, a blind window never drops.
ULTRA_TEST(aRobustVoteLivesFourBursts) {
    const RungCode four = kOfdmRungCodes.front();
    auto controller = controllerFor(config(four));
    Burst voted(four, 0.0, true);
    voted.slots.front().carrier_snr_db = 0.0;
    (void)controller.burst(voted.view);
    const double vote = controller.expected(RungCode{2});
    CHECK(vote > 0.0);
    const Burst blind(four, -20.0, false);
    for (std::size_t i = 1; i < kOfdmWindowBursts; ++i) {
        const RungCode wish = controller.burst(blind.view);
        CHECK_NEAR(controller.expected(RungCode{2}), vote, 1e-9);
        if (i >= 2) CHECK(wish.value >= 1 && wish.value <= 2);  // rung 4 is dead: across
    }
    CHECK(controller.burst(blind.view) == kNoRung);
    CHECK(controller.expected(RungCode{2}) == 0.0);
}

}  // namespace ultra::rate
