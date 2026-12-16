#include <algorithm>
#include <cstddef>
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
// event was read as that rung's data shape; another shape's event (a control frame, or a rung-2
// reading under rung 1's mark: one modulation, another code) gives none.
ULTRA_TEST(aReadingIsItsEventsEvidenceAtTheMarkedShape) {
    const rx::RobustShape shape = rx::robustDataShape(*rungOfCode(RungCode{2}));
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::FrameDecoded;
    event.modulation = shape.modulation;
    event.code = shape.code;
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

// At a rung of its own modulation a frame's odds come from its bit information alone, whatever its
// carrier SNR says. The measured 50 % points (rate.md, The curves): a spread R3/14 frame at 0.264
// bits per coded bit, a spread R3/7 frame at 0.464 (the first read's information; the passes
// decode on more).
ULTRA_TEST(aFrameReadsItsOwnRungThroughItsBitInformation) {
    for (const double carrier : {kNone, -10.0, 30.0}) {
        CHECK_NEAR(decodeOdds(readAt(1, 0.264, carrier), RungCode{1}), 0.5, 1e-9);
        CHECK_NEAR(decodeOdds(readAt(2, 0.464, carrier), RungCode{2}), 0.5, 1e-9);
        CHECK(decodeOdds(readAt(1, 0.95, carrier), RungCode{1}) > 0.999);
    }
}

// Rungs 1 and 2 are one modem's (spread R3/14 and R3/7), whose coded bit carries the same energy
// on either (phy.md, Rung 2 on the spread modem): a frame of either reads the other through its bit
// information alone, half the time at the other's x50, with or without a carrier SNR. The climb
// from rung 1 and the drop back to it then need no payload symbol's power heard.
ULTRA_TEST(rungsOneAndTwoReadEachOtherAtHalfOddsWithoutACarrierSnr) {
    const std::optional<RobustCurves> found_one = robustCurves(RungCode{1});
    const std::optional<RobustCurves> found_two = robustCurves(RungCode{2});
    CHECK(found_one.has_value() && found_two.has_value());
    if (!found_one || !found_two) return;
    const RobustCurves& one = *found_one;
    const RobustCurves& two = *found_two;
    CHECK_NEAR(decodeOdds(readAt(1, two.information.x50, kNone), RungCode{2}), 0.5, 1e-9);
    CHECK_NEAR(decodeOdds(readAt(2, one.information.x50, kNone), RungCode{1}), 0.5, 1e-9);
    const double above = two.information.x50 + two.information.width;  // odds 1 / (1 + e^-1)
    const double below = one.information.x50 - one.information.width;
    CHECK(decodeOdds(readAt(1, above, kNone), RungCode{2}) > 0.7);
    CHECK(decodeOdds(readAt(2, below, kNone), RungCode{1}) < 0.3);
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
            const std::optional<double> shift = carrierShiftDb(source, aim);
            CHECK(shift.has_value());
            if (!shift) continue;
            const double carrier = to.carrier_snr_db.x50 - *shift;
            CHECK_NEAR(decodeOdds(readAt(from.rung.value, 0.9, carrier), to.rung), 0.5, 1e-9);
            CHECK(decodeOdds(readAt(from.rung.value, 0.9, kNone), to.rung) == 0.0);
        }
    }
}

// A shift is keyed by modulation, as rate_curves.py pools a modulation's frames: every ordered pair
// of robust rungs of two modulations has one (spread R3/14 and R3/7 share theirs with DQPSK R1/4),
// a pair of one modulation none (bit information carries it), and each entry is such a pair's,
// once: no modulation without a robust rung (16-FSK, DBPSK, an OFDM one, whose reading carried to
// a robust rung would read on a robust modem's scale: OFDM QPSK at 0 dB as 17.4 dB on spread's).
ULTRA_TEST(theShiftsAreThePairsOfTheRobustRungsModulations) {
    const auto modulation = [](const RobustCurves& curves) {
        return rungOfCode(curves.rung)->modulation;
    };
    for (const RobustCurves& from : kRobustCurves) {
        for (const RobustCurves& to : kRobustCurves) {
            const bool two = modulation(from) != modulation(to);
            CHECK(carrierShiftDb(modulation(from), modulation(to)).has_value() == two);
        }
    }
    for (const CarrierShift& shift : kCarrierShiftDb) {
        std::size_t rungs = 0;
        for (const RobustCurves& from : kRobustCurves) {
            for (const RobustCurves& to : kRobustCurves)
                rungs += modulation(from) == shift.source && modulation(to) == shift.target;
        }
        CHECK(rungs > 0 && shift.source != shift.target);
        CHECK(std::ranges::count_if(kCarrierShiftDb, [&](const CarrierShift& other) {
                  return other.source == shift.source && other.target == shift.target;
              }) == 1);
    }
}

// Only a pair of robust rungs has odds, in every build: a reading or a target off the robust
// ladder (an OFDM rung, a code no rung has) gives 0, however good the reading. A spread R3/14
// frame at 0.9 bits per coded bit reads spread R3/7 as certain.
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
// curves. No x50 is held to its code's rate: the bit information is the soft bits' as first read,
// and a station's passes (rx.md, Decode: iterative demapping) decode on more than that read
// carries, so spread R3/14 and R3/7 decode half their Poor frames at 0.197 and 0.413 bits, under
// their rates 0.214 and 0.429 (pooled 0.264 and 0.464; rate.md, The curves).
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
