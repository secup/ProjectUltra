#include <cstdint>
#include <limits>
#include <optional>

#include "base/rung.hpp"
#include "check.hpp"
#include "rate/decode_odds.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"

namespace ultra::rate {

namespace {

constexpr double kNone = -std::numeric_limits<double>::infinity();

FrameReading readAt(std::uint8_t rung, double information, double carrier_snr_db) {
    return {.rung = RungCode{rung},
            .bit_information = information,
            .carrier_snr_db = carrier_snr_db,
            .decoded = false};
}

}  // namespace

// A frame's reading is its event's evidence at the rung its chirp named, decoded or not, when the
// event was read as that rung's data shape; another shape's event (a control frame, or a 16-FSK
// reading under a DQPSK rung) gives none.
ULTRA_TEST(aReadingIsItsEventsEvidenceAtTheMarkedShape) {
    const rx::RobustShape fsk = rx::robustDataShape(*rungOfCode(RungCode{2}));
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::FrameDecoded;
    event.modulation = fsk.modulation;
    event.code = fsk.code;
    event.evidence.bit_information = 0.42;
    event.evidence.carrier_snr_db = 7.5;
    const std::optional<FrameReading> reading = readingOf(event, RungCode{2});
    CHECK(reading && reading->rung == RungCode{2} && reading->decoded);
    CHECK(reading && reading->bit_information == 0.42 && reading->carrier_snr_db == 7.5);
    event.kind = rx::RxEventKind::FrameFailed;
    const std::optional<FrameReading> failed = readingOf(event, RungCode{2});
    CHECK(failed && !failed->decoded);
    CHECK(!readingOf(event, RungCode{3}));
    CHECK(!readingOf(event, RungCode{1}));
    event.code = {.info_bits = 160, .air_bits = 648};
    CHECK(!readingOf(event, RungCode{2}));
}

// At its own rung a frame's odds come from its bit information alone, whatever its carrier SNR
// says (no two robust rungs share a modulation, so that is the one rung it reads this way). The
// measured 50 % points (rate.md, The curves): a spread R3/14 frame at 0.260 bits per coded bit, a
// 16-FSK R1/2 frame at 0.500 (the first read's information; the passes decode on more).
ULTRA_TEST(aFrameReadsItsOwnRungThroughItsBitInformation) {
    for (const double carrier : {kNone, -10.0, 30.0}) {
        CHECK_NEAR(decodeOdds(readAt(1, 0.260, carrier), RungCode{1}), 0.5, 1e-9);
        CHECK_NEAR(decodeOdds(readAt(2, 0.500, carrier), RungCode{2}), 0.5, 1e-9);
        CHECK(decodeOdds(readAt(1, 0.95, carrier), RungCode{1}) > 0.999);
    }
}

// Across modulations the carrier SNR carries the frame over, through the pair's shift: every
// robust rung's frame read at another rung's x50 less the shift decodes there half the time; a
// frame with no carrier SNR (no payload symbol heard) never.
ULTRA_TEST(anotherModulationReadsTheCarrierSnrThroughThePairsShift) {
    for (const RobustCurves& from : kRobustCurves) {
        for (const RobustCurves& to : kRobustCurves) {
            const Modulation source = rungOfCode(from.rung)->modulation;
            const Modulation aim = rungOfCode(to.rung)->modulation;
            if (source == aim) continue;
            const double carrier = to.carrier_snr_db.x50 - *carrierShiftDb(source, aim);
            CHECK_NEAR(decodeOdds(readAt(from.rung.value, 0.9, carrier), to.rung), 0.5, 1e-9);
            CHECK(decodeOdds(readAt(from.rung.value, 0.9, kNone), to.rung) == 0.0);
        }
    }
}

// Every pair of robust rungs of two modulations has its measured shift, and no other pair has one:
// not DBPSK, which carries control frames only, nor any OFDM modulation, whose reading carried to
// a robust rung through a missing shift would count as all but certain (an OFDM QPSK reading at
// 0 dB would read 17.4 dB on 16-FSK's AWGN scale).
ULTRA_TEST(onlyTwoRobustRungsOfTwoModulationsHaveAShift) {
    for (const Rung& from : kRungs) {
        for (const Rung& to : kRungs) {
            const bool robust = robustCurves(from.code) && robustCurves(to.code);
            CHECK(carrierShiftDb(from.modulation, to.modulation).has_value() ==
                  (robust && from.modulation != to.modulation));
        }
        CHECK(!carrierShiftDb(from.modulation, Modulation::Dbpsk));
        CHECK(!carrierShiftDb(Modulation::Dbpsk, from.modulation));
    }
    CHECK(!carrierShiftDb(Modulation::Qpsk, Modulation::Fsk16));
}

// A reading carried to another modem and back never reads better than it did: each way takes the
// channel where its source reads highest against its target, so the two shifts sum to at most 0
// (spread and 16-FSK -1.46 dB, spread and DQPSK -3.36, 16-FSK and DQPSK -0.50: their readings
// disagree by channel).
ULTRA_TEST(aReadingCarriedThereAndBackNeverGains) {
    for (const RobustCurves& from : kRobustCurves) {
        for (const RobustCurves& to : kRobustCurves) {
            const Modulation source = rungOfCode(from.rung)->modulation;
            const Modulation aim = rungOfCode(to.rung)->modulation;
            if (source == aim) continue;
            CHECK(*carrierShiftDb(source, aim) + *carrierShiftDb(aim, source) <= 0.0);
        }
    }
}

// Only a pair of robust rungs has odds, in every build: a reading or a target off the robust
// ladder (an OFDM rung, a code no rung has) gives 0, however good the reading. A spread frame at
// 20 dB carrier (2.6 dB channel SNR) reads 16-FSK R1/2 as certain.
ULTRA_TEST(onlyARobustPairHasOdds) {
    const FrameReading good = readAt(1, 0.9, 20.0);
    CHECK(decodeOdds(good, RungCode{2}) > 0.99);
    for (const std::uint8_t code :
         {std::uint8_t{4}, std::uint8_t{13}, std::uint8_t{0}, std::uint8_t{200}}) {
        CHECK(decodeOdds(readAt(code, 0.9, 0.0), RungCode{1}) == 0.0);
        CHECK(decodeOdds(readAt(code, 0.9, 30.0), RungCode{3}) == 0.0);
        CHECK(decodeOdds(good, RungCode{code}) == 0.0);
    }
}

// Each curve rises from nothing to certain within 5 widths of its x50; only the robust rungs have
// curves. No x50 is held above its code's rate: the bit information is the soft bits' as first
// read, and a station's passes (rx.md, Decode: iterative demapping) decode on more than that read
// carries, so 16-FSK R1/2 decodes half its frames at 0.500 bits (0.475 on AWGN). One read alone
// keeps the coding theorem's order (0.557 against its rate 1/2; rate.md, The curves).
ULTRA_TEST(theCurvesRiseFromNothingToCertain) {
    for (const RobustCurves& curves : kRobustCurves) {
        for (const DecodeCurve& curve : {curves.information, curves.carrier_snr_db}) {
            CHECK(curve.at(curve.x50 - 5.0 * curve.width) < 0.01);
            CHECK(curve.at(curve.x50 + 5.0 * curve.width) > 0.99);
            CHECK(curve.at(curve.x50 - 0.01) < curve.at(curve.x50 + 0.01));
        }
        CHECK(rungOfCode(curves.rung) != nullptr && robustCurves(curves.rung).has_value());
    }
    CHECK(!robustCurves(RungCode{4}).has_value());
}

}  // namespace ultra::rate
