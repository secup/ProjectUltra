#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>

#include "base/rung.hpp"
#include "check.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/decode_odds.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"

namespace ultra::rate {

namespace {

constexpr double kNone = -std::numeric_limits<double>::infinity();

bool isSpread(const Rung& rung) {
    return rung.modulation == Modulation::Spread;
}

// Whether a controller carries a carrier SNR from one rung to the other.
bool carriedAcross(const Rung& from, const Rung& to) {
    if (isOfdm(from)) return isSpread(to);
    if (isSpread(from)) return !isOfdm(to) && !isSpread(to);
    return isSpread(to) || to.code == kOfdmRungCodes.front();
}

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

// At its own rung a frame's odds come from its bit information alone, whatever its carrier SNR
// says: half at the rung's 50 % point (the first read's information; the passes decode on more).
ULTRA_TEST(aFrameReadsItsOwnRungThroughItsBitInformation) {
    for (const RobustCurves& curves : kRobustCurves) {
        const std::uint8_t rung = curves.rung.value;
        for (const double carrier : {kNone, -10.0, 30.0}) {
            CHECK_NEAR(decodeOdds(readAt(rung, curves.information.x50, carrier), curves.rung), 0.5,
                       1e-9);
            CHECK(decodeOdds(readAt(rung, 0.95, carrier), curves.rung) > 0.999);
        }
    }
}

// Rungs 1 and 2 are one modem's, whose coded bit carries the same energy on either (phy.md, Rung 2
// on the spread modem): a frame of either reads the other through its bit information, on the
// pair's own curve, with or without a carrier SNR. The climb from rung 1 and the drop back to it
// then need no payload symbol's power heard.
ULTRA_TEST(rungsOneAndTwoReadEachOtherThroughTheirBitInformation) {
    for (const CarriedCurve& pair : kInformationCurves) {
        const std::uint8_t source = pair.source.value;
        for (const double widths : {-2.0, 0.0, 2.0}) {
            const double information = pair.curve.x50 + widths * pair.curve.width;
            for (const double carrier : {kNone, 30.0})
                CHECK_NEAR(decodeOdds(readAt(source, information, carrier), pair.target),
                           pair.curve.at(information), 1e-9);
        }
    }
}

// Across modulations the carrier SNR carries the frame over, on the pair's own curve; a frame with
// no carrier SNR (no payload symbol heard) never decodes there, whatever its chirp says.
ULTRA_TEST(anotherModulationReadsTheCarrierSnrOnThePairsCurve) {
    for (const CarriedCurve& pair : kCarrierCurves) {
        const std::uint8_t source = pair.source.value;
        const double carrier = pair.curve.x50 + pair.curve.width;
        FrameReading frame = readAt(source, 0.9, carrier);
        frame.chirp_snr_db = 40.0;
        CHECK_NEAR(decodeOdds(frame, pair.target), pair.curve.at(carrier), 1e-9);
        frame.carrier_snr_db = kNone;
        CHECK(decodeOdds(frame, pair.target) == 0.0);
    }
}

// A robust frame's pair without a carrier curve reads its chirp: a spread frame every OFDM rung,
// whatever its saturated carrier SNR; without a chirp, never. An OFDM member never crosses by a
// chirp: it has none.
ULTRA_TEST(aPairWithoutACarrierCurveReadsTheChirp) {
    for (const RungCode to : kOfdmRungCodes) {
        const std::optional<DecodeCurve> chirp = chirpCurve(Band::Wide, to);
        CHECK(chirp.has_value() && !carriedCurve(Band::Wide, RungCode{2}, to));
        if (!chirp) continue;
        FrameReading spread = readAt(2, 0.9, 30.0);
        spread.chirp_snr_db = chirp->x50;
        CHECK_NEAR(decodeOdds(spread, to), 0.5, 1e-9);
        spread.chirp_snr_db = std::numeric_limits<double>::quiet_NaN();
        CHECK(decodeOdds(spread, to) == 0.0);
    }
    FrameReading member = readAt(4, 0.9, 30.0);
    member.chirp_snr_db = 30.0;
    CHECK(decodeOdds(member, RungCode{3}) == 0.0);
}

// The carrier pairs are those a controller carries a reading between that passed the held-out check
// (S6 RESULTS), each once: the two robust modulations either way; DQPSK to rung 4, the robust
// controller's neighbour across; every OFDM rung to spread, the OFDM controller's drop. The spread
// modem's two rungs have none (bit information carries it), nor two OFDM rungs (per-carrier
// information), nor a robust rung to one above 4 (the connect pick reads the chirp), nor the two
// the check refused (OFDM to DQPSK, spread to rung 4).
ULTRA_TEST(theCarrierCurvesAreThePairsAcrossTheLadder) {
    for (const Rung& from : kRungs) {
        for (const Rung& to : kRungs) {
            const auto held = std::ranges::count_if(kCarrierCurves, [&](const CarriedCurve& pair) {
                return pair.source == from.code && pair.target == to.code;
            });
            CHECK(held == (carriedAcross(from, to) ? 1 : 0));
        }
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
// curves in bit information. No x50 is held to its code's rate: the bit information is the soft
// bits' as first read, and a station's passes (rx.md, Decode: iterative demapping) decode on more
// than that read carries. A reading carried over is never surer than the target's own.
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
    CHECK(kOfdmCarrierCurves.size() == kOfdmRungCodes.size());
    for (std::size_t i = 0; i < kOfdmCarrierCurves.size(); ++i) {
        CHECK(kOfdmCarrierCurves[i].rung == kOfdmRungCodes[i]);
        rises(kOfdmCarrierCurves[i].curve);
    }
    const auto surer = [](const DecodeCurve& curve, RungCode target) {
        const std::optional<DecodeCurve> own = carrierCurve(Band::Wide, target);
        return own && own->width < curve.width;
    };
    for (const CarriedCurve& pair : kCarrierCurves) {
        rises(pair.curve);
        CHECK(surer(pair.curve, pair.target));
    }
    for (const RungCurve& chirp : kChirpCurves) {
        rises(chirp.curve);
        CHECK(surer(chirp.curve, chirp.rung));
    }
    for (const CarriedCurve& pair : kInformationCurves) {
        rises(pair.curve);
        const std::optional<RobustCurves> own = robustCurves(Band::Wide, pair.target);
        CHECK(own && own->information.width < pair.curve.width);
    }
}

// Two copies read as one does 3 dB stronger, on the curve the one was read on: at its own rung and
// on the other spread rung, whose bit information becomes dB by the target's own two curves,
// whatever carrier SNR the frame claims. Two copies without any reading at the target are two
// frames that fail.
ULTRA_TEST(twoCopiesReadAsTheOneDoesWithTwiceThePower) {
    const double two_copies_db = 10.0 * std::log10(2.0);
    const RungCode two{2};
    const std::optional<RobustCurves> own = robustCurves(Band::Wide, two);
    CHECK(own.has_value());
    if (!own) return;
    const double bits_per_db = own->information.width / own->carrier_snr_db.width;
    for (const auto& [source, curve] : {std::pair{std::uint8_t{2}, own->information},
                                        std::pair{std::uint8_t{1}, kInformationCurves[0].curve}}) {
        FrameReading frame = readAt(source, 0.30, 3.0);
        CHECK(decodeOdds(frame, two) < 0.1);
        CHECK_NEAR(joinedOdds(frame, frame, two), curve.at(0.30 + two_copies_db * bits_per_db),
                   1e-9);
        frame.carrier_snr_db = kNone;
        CHECK_NEAR(joinedOdds(frame, frame, two), curve.at(0.30 + two_copies_db * bits_per_db),
                   1e-9);
        CHECK(joinedOdds(frame, frame, RungCode{3}) == 0.0);
    }
}

// Copies read on two curves join as surely as the less sure of them, in either order, and never
// decode less often than two tries: 3 dB is less than a width of a wide curve.
ULTRA_TEST(twoUnlikeCopiesJoinOnTheWiderCurveOrAsTwoTries) {
    const Margin sure{.db = -1.0, .width_db = 0.7};
    const Margin unsure{.db = 1.0, .width_db = 2.0};
    CHECK_NEAR(jointOdds(sure, unsure), 1.0 / (1.0 + std::exp(-3.1244 / 2.0)), 1e-4);
    CHECK(jointOdds(unsure, sure) == jointOdds(sure, unsure));
    const Margin wide{.db = 0.0, .width_db = 3.0};  // joined it reads 0.732
    CHECK_NEAR(jointOdds(wide, wide), 0.75, 1e-12);
    CHECK_NEAR(jointOdds(unsure, Margin{}), unsure.odds(), 1e-12);
    CHECK(jointOdds(Margin{}, Margin{}) == 0.0);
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
