// rate's 500 Hz tables (narrow_curves.hpp): every rung the band carries is read on its own curve
// and scale, none it does not, and a frame is read on the tables of the band it was heard on.

#include <cstddef>
#include <optional>

#include "check.hpp"
#include "rate/connect_pick.hpp"
#include "rate/decode_odds.hpp"
#include "rate/ladder_rate.hpp"

namespace ultra::rate {

namespace {

// A ladder that doubles each rung the band carries.
LadderRate doubling(Band band) {
    double rate = 1.0;
    return ladderOf([&, band](RungCode rung) {
        rate *= 2.0;
        return carries(band, rung) ? rate : 0.0;
    });
}

}  // namespace

// The robust rungs the band carries have curves, the DQPSK rung none; every rung with a curve has a
// chirp shift, and every OFDM rung a shift to spread, the drop out of OFDM.
ULTRA_TEST(everyRungTheNarrowBandCarriesHasItsTables) {
    for (const Rung& rung : kRungs) {
        const bool carried = carries(Band::Narrow, rung);
        const std::optional<CarrierScale> scale = carrierScale(rung.code);
        CHECK(scale.has_value());
        if (!scale) continue;
        CHECK(carrierCurve(Band::Narrow, rung.code).has_value() == carried);
        CHECK(chirpShiftDb(Band::Narrow, *scale).has_value() == carried);
        CHECK(robustCurves(Band::Narrow, rung.code).has_value() == (carried && !isOfdm(rung.code)));
        CHECK(carrierShiftDb(Band::Narrow, *scale, kSpreadScale).has_value() == isOfdm(rung.code));
    }
}

// Each faster rung needs a stronger Connect for even odds, and the pick follows: the most robust
// rung at -20 dB, the fastest at 60, never down in between and never the rung the band lacks.
ULTRA_TEST(theNarrowPickRisesWithTheConnectsChirpSnr) {
    std::optional<double> last_even;
    for (const Rung& rung : kRungs) {
        const std::optional<DecodeCurve> curve = carrierCurve(Band::Narrow, rung.code);
        const std::optional<CarrierScale> scale = carrierScale(rung.code);
        if (!curve || !scale) continue;
        const double even = curve->x50 - chirpShiftDb(Band::Narrow, *scale).value_or(1e9);
        CHECK(!last_even || even > *last_even);
        last_even = even;
    }
    const LadderRate rates = doubling(Band::Narrow);
    CHECK(connectPick(Band::Narrow, -20.0, rates) == kRungs.front().code);
    CHECK(connectPick(Band::Narrow, 60.0, rates) == kRungs.back().code);
    std::size_t last = 0;
    for (int half_db = -40; half_db <= 120; ++half_db) {
        const RungCode pick = connectPick(Band::Narrow, 0.5 * half_db, rates).value_or(kNoRung);
        CHECK(carries(Band::Narrow, pick) && ladderIndex(pick) >= last);
        last = ladderIndex(pick);
    }
}

// The same readings heard on the two bands are two different frames: a spread frame whose chirp
// reads -2 dB would decode at rung 4 behind a 500 Hz filter and not wideband.
ULTRA_TEST(aFrameIsReadOnTheTablesOfItsBand) {
    FrameReading frame{.rung = RungCode{2},
                       .bit_information = 0.95,
                       .carrier_snr_db = 15.0,
                       .decoded = true,
                       .chirp_snr_db = -2.0};
    const double wide = decodeOdds(frame, RungCode{4});
    frame.band = Band::Narrow;
    const double narrow = decodeOdds(frame, RungCode{4});
    CHECK(narrow > 0.85 && wide < 0.05);
    CHECK(narrow == connectOdds(Band::Narrow, -2.0, RungCode{4}).value_or(-1.0));
    CHECK(decodeOdds(frame, RungCode{3}) == 0.0);
}

}  // namespace ultra::rate
