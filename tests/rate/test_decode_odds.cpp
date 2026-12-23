#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

#include "base/rung.hpp"
#include "check.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/decode_odds.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"

namespace ultra::rate {

namespace {

constexpr double kNone = -std::numeric_limits<double>::infinity();

// The shift tables are constant expressions. Exercise the same lookup for every
// possible code, including robust rungs and unused values outside the wire range.
constexpr bool scalesMatchCatalog() {
    for (unsigned i = 0; i <= std::numeric_limits<std::uint8_t>::max(); ++i) {
        const auto code = static_cast<std::uint8_t>(i);
        const auto scale = ofdmScale(code);
        bool found = false;
        for (const auto& rung : kRungs) {
            if (rung.code.value != code || !isOfdm(rung)) continue;
            if (scale.ofdm != rung.code || scale.modulation != rung.modulation) return false;
            found = true;
        }
        if (!found && scale.ofdm != kNoRung) return false;
    }
    return true;
}

static_assert(scalesMatchCatalog());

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
    event.evidence.channel_snr_db = 3.5;
    const std::optional<FrameReading> reading = readingOf(event, RungCode{2});
    CHECK(reading && reading->rung == RungCode{2} && reading->decoded);
    CHECK(reading && reading->bit_information == 0.42 && reading->carrier_snr_db == 7.5);
    CHECK(reading && reading->chirp_snr_db == 3.5);
    event.kind = rx::RxEventKind::FrameFailed;
    const std::optional<FrameReading> failed = readingOf(event, RungCode{2});
    CHECK(failed && !failed->decoded);
    event.evidence.band = Band::Narrow;
    const std::optional<FrameReading> narrow = readingOf(event, RungCode{2});
    CHECK(failed && failed->band == Band::Wide && narrow && narrow->band == Band::Narrow);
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
    const std::optional<RobustCurves> found_one = robustCurves(Band::Wide, RungCode{1});
    const std::optional<RobustCurves> found_two = robustCurves(Band::Wide, RungCode{2});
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

// Across scales the carrier SNR carries the frame over, through the pair's shift: a frame of any
// rung read at another rung's carrier x50 less the shift decodes there half the time, robust to
// robust and across the boundary either way; a frame with no carrier SNR (no payload symbol heard)
// never.
ULTRA_TEST(anotherScaleReadsTheCarrierSnrThroughThePairsShift) {
    std::size_t pairs = 0;
    for (const Rung& from_rung : kRungs) {
        for (const Rung& to_rung : kRungs) {
            const std::uint8_t from = from_rung.code.value;
            const std::uint8_t to = to_rung.code.value;
            const std::optional<CarrierScale> source = carrierScale(RungCode{from});
            const std::optional<CarrierScale> aim = carrierScale(RungCode{to});
            const std::optional<DecodeCurve> curve = carrierCurve(Band::Wide, RungCode{to});
            CHECK(source && aim);
            if (!source || !aim || !curve || source == aim) continue;
            const std::optional<double> shift = carrierShiftDb(Band::Wide, *source, *aim);
            if (!shift) continue;
            ++pairs;
            const double carrier = curve->x50 - *shift;
            CHECK_NEAR(decodeOdds(readAt(from, 0.9, carrier), RungCode{to}), 0.5, 1e-9);
            CHECK(decodeOdds(readAt(from, 0.9, kNone), RungCode{to}) == 0.0);
        }
    }
    CHECK(pairs > 0);
}

// A pair without a carrier shift reads the frame's chirp through kChirpShiftDb: a spread frame
// whose chirp reads an OFDM rung's carrier x50 less the chirp's shift decodes there half the time,
// at every OFDM rung, whatever its saturated carrier SNR; without a chirp, never. An OFDM member
// never crosses by a chirp (it has none), and a pair with a carrier shift reads the carrier SNR
// whatever the chirp says.
ULTRA_TEST(aPairWithoutACarrierShiftReadsTheChirp) {
    for (const RungCode to : kOfdmRungCodes) {
        const std::optional<DecodeCurve> curve = carrierCurve(Band::Wide, to);
        const std::optional<CarrierScale> scale = carrierScale(to);
        CHECK(curve && scale);
        if (!curve || !scale) continue;
        const std::optional<double> chirp = chirpShiftDb(Band::Wide, *scale);
        CHECK(chirp.has_value() && !carrierShiftDb(Band::Wide, kSpreadScale, *scale));
        if (!chirp) continue;
        FrameReading spread = readAt(2, 0.9, 30.0);
        spread.chirp_snr_db = curve->x50 - *chirp;
        CHECK_NEAR(decodeOdds(spread, to), 0.5, 1e-9);
        spread.chirp_snr_db = std::numeric_limits<double>::quiet_NaN();
        CHECK(decodeOdds(spread, to) == 0.0);
    }
    FrameReading member = readAt(4, 0.9, 30.0);
    member.chirp_snr_db = 30.0;
    CHECK(decodeOdds(member, RungCode{3}) == 0.0);
    const RungCode four = kOfdmRungCodes.front();
    const std::optional<CarrierScale> scale = carrierScale(four);
    const std::optional<DecodeCurve> curve = carrierCurve(Band::Wide, four);
    CHECK(scale && curve);
    if (!scale || !curve) return;
    const std::optional<double> across = carrierShiftDb(Band::Wide, kDqpskScale, *scale);
    CHECK(across.has_value());
    if (!across) return;
    FrameReading dqpsk = readAt(3, 0.9, 5.0);
    dqpsk.chirp_snr_db = -40.0;
    CHECK_NEAR(decodeOdds(dqpsk, four), curve->at(5.0 + *across), 1e-12);
}

// A shift is keyed by scale, as rate_curves.py pools a scale's frames: a robust modulation's
// (spread R3/14 and R3/7 share theirs) or one OFDM rung's. The pairs are those a controller carries
// a reading between that passed the held-out check (S6 RESULTS): the two robust modulations either
// way; DQPSK to rung 4, the robust controller's neighbour across; every OFDM rung to spread, the
// OFDM controller's drop. A pair of one robust modulation has none (bit information carries it),
// nor two OFDM rungs (per-carrier information), nor a robust modulation to a rung above 4 (the
// connect pick reads the chirp), nor the two the check refused (OFDM to DQPSK, spread to rung 4).
// Each entry is such a pair's, once: no OFDM reading is carried to a robust rung on a robust
// modem's scale (OFDM QPSK at 0 dB read as 17.4 dB on spread's).
ULTRA_TEST(theShiftsAreThePairsOfScalesAcrossTheLadder) {
    const auto ofdm = [](CarrierScale scale) { return scale.ofdm != kNoRung; };
    for (const Rung& from : kRungs) {
        for (const Rung& to : kRungs) {
            const std::optional<CarrierScale> source = carrierScale(from.code);
            const std::optional<CarrierScale> aim = carrierScale(to.code);
            CHECK(source && aim);
            if (!source || !aim) continue;
            const bool robust = !ofdm(*source) && !ofdm(*aim);
            const bool across = *source == kDqpskScale && aim->ofdm == kOfdmRungCodes.front();
            const bool drop = ofdm(*source) && *aim == kSpreadScale;
            const bool carried = source != aim && (robust || across || drop);
            CHECK(carrierShiftDb(Band::Wide, *source, *aim).has_value() == carried);
        }
    }
    for (const CarrierShift& shift : kCarrierShiftDb) {
        CHECK(shift.source != shift.target && !(ofdm(shift.source) && ofdm(shift.target)));
        for (const CarrierScale scale : {shift.source, shift.target})
            CHECK(!ofdm(scale) || carrierScale(scale.ofdm) == scale);
        CHECK(std::ranges::count_if(kCarrierShiftDb, [&](const CarrierShift& other) {
                  return other.source == shift.source && other.target == shift.target;
              }) == 1);
    }
}

// A reading has no odds between two OFDM rungs (the OFDM controller's per-carrier reduction reads
// those) nor to or from a code no rung has, however good it is. A spread R3/14 frame at 0.9 bits
// per coded bit reads spread R3/7 as certain.
ULTRA_TEST(noOddsBetweenOfdmRungsOrOffTheLadder) {
    const FrameReading good = readAt(1, 0.9, 20.0);
    CHECK(decodeOdds(good, RungCode{2}) > 0.99);
    CHECK(decodeOdds(readAt(4, 0.9, 30.0), RungCode{13}) == 0.0);
    CHECK(decodeOdds(readAt(13, 0.9, 30.0), RungCode{4}) == 0.0);
    CHECK(decodeOdds(readAt(5, 0.9, 30.0), RungCode{5}) == 0.0);
    for (const std::uint8_t code : {std::uint8_t{0}, std::uint8_t{200}}) {
        CHECK(decodeOdds(readAt(code, 0.9, 30.0), RungCode{1}) == 0.0);
        CHECK(decodeOdds(readAt(code, 0.9, 30.0), RungCode{4}) == 0.0);
        CHECK(decodeOdds(good, RungCode{code}) == 0.0);
    }
}

// Each curve rises from nothing to certain within 5 widths of its x50; only the robust rungs have
// curves. No x50 is held to its code's rate: the bit information is the soft bits' as first read,
// and a station's passes (rx.md, Decode: iterative demapping) decode on more than that read
// carries, so spread R3/14 and R3/7 decode half their Poor frames at 0.197 and 0.413 bits, under
// their rates 0.214 and 0.429 (pooled 0.264 and 0.464; rate.md, The curves).
ULTRA_TEST(theCurvesRiseFromNothingToCertain) {
    const auto rises = [](const DecodeCurve& curve) {
        CHECK(curve.at(curve.x50 - 5.0 * curve.width) < 0.01);
        CHECK(curve.at(curve.x50 + 5.0 * curve.width) > 0.99);
        CHECK(curve.at(curve.x50 - 0.01) < curve.at(curve.x50 + 0.01));
    };
    for (const RobustCurves& curves : kRobustCurves) {
        rises(curves.information);
        rises(curves.carrier_snr_db);
        CHECK(rungOfCode(curves.rung) != nullptr &&
              robustCurves(Band::Wide, curves.rung).has_value());
    }
    CHECK(!robustCurves(Band::Wide, RungCode{4}).has_value());
    // Every OFDM rung has a carrier curve: the connect pick reads each.
    CHECK(kOfdmCarrierCurves.size() == kOfdmRungCodes.size());
    for (std::size_t i = 0; i < kOfdmCarrierCurves.size(); ++i) {
        CHECK(kOfdmCarrierCurves[i].rung == kOfdmRungCodes[i]);
        rises(kOfdmCarrierCurves[i].carrier_snr_db);
    }
}

// A frame of the rung's own modulation is read by its bit information, alone and joined alike: on
// spread R3/7 at 0.30 bits, 4.97 widths under x50, 3 dB more are 3.24 widths of its carrier curve
// and leave it at 0.15, whatever carrier SNR the frame claims. Two copies without any reading at
// the target are two frames that fail.
ULTRA_TEST(twoCopiesReadAsTheOneDoesWithTwiceThePower) {
    FrameReading frame{
        .rung = RungCode{2}, .bit_information = 0.30, .carrier_snr_db = 3.0, .decoded = false};
    CHECK_NEAR(decodeOdds(frame, RungCode{2}), 0.007, 0.001);
    CHECK_NEAR(joinedOdds(frame, frame, RungCode{2}), 0.150, 0.005);
    frame.carrier_snr_db = -std::numeric_limits<double>::infinity();
    CHECK_NEAR(joinedOdds(frame, frame, RungCode{2}), 0.150, 0.005);
    CHECK(joinedOdds(frame, frame, RungCode{3}) == 0.0);
}

// A copy of which nothing was heard adds no power: with it a frame is worth what it is alone, in
// either order. The mark says so, not the carrier SNR, which a heard frame may lack too (above).
ULTRA_TEST(aSilentCopyAddsNothing) {
    const FrameReading heard{
        .rung = RungCode{3}, .bit_information = 0.335, .carrier_snr_db = 4.0, .decoded = false};
    const FrameReading silent{.rung = RungCode{3},
                              .bit_information = 0.0,
                              .carrier_snr_db = -std::numeric_limits<double>::infinity(),
                              .decoded = false,
                              .silent = true};
    const double alone = decodeOdds(heard, RungCode{3});
    CHECK_NEAR(joinedOdds(heard, silent, RungCode{3}), alone, 1e-12);
    CHECK_NEAR(joinedOdds(silent, heard, RungCode{3}), alone, 1e-12);
    CHECK(joinedOdds(silent, silent, RungCode{3}) == 0.0);
}

// Nor toward an OFDM rung, which a spread frame reads by its burst's chirp: the chirp was heard,
// the silent member was not. A heard one with no carrier reading keeps its chirp.
ULTRA_TEST(aSilentSpreadMemberIsNoEvidenceForOfdm) {
    const RungCode four = kOfdmRungCodes.front();
    const FrameReading heard{.rung = RungCode{2},
                             .bit_information = 0.5,
                             .carrier_snr_db = -std::numeric_limits<double>::infinity(),
                             .decoded = false,
                             .chirp_snr_db = 10.0};
    FrameReading silent = heard;
    silent.silent = true;
    const double alone = decodeOdds(heard, four);
    CHECK(alone > 0.9);
    CHECK(decodeOdds(silent, four) == 0.0);
    CHECK(joinedOdds(silent, silent, four) == 0.0);
    CHECK_NEAR(joinedOdds(heard, silent, four), alone, 1e-12);
    CHECK_NEAR(joinedOdds(silent, heard, four), alone, 1e-12);
}

}  // namespace ultra::rate
