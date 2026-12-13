#include <cmath>
#include <cstdint>
#include <limits>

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

// On a rung of its own modulation a frame's odds come from its bit information alone: a 16-FSK
// R1/4 frame at the R1/2 curve's x50 decodes there half the time and at its own rung all but
// always, whatever its carrier SNR says.
ULTRA_TEST(aFramesOwnModulationReadsItsBitInformation) {
    for (const double carrier : {kNone, -10.0, 30.0}) {
        const FrameReading frame = readAt(1, 0.545, carrier);
        CHECK_NEAR(decodeOdds(frame, RungCode{2}), 0.5, 1e-9);
        CHECK(decodeOdds(frame, RungCode{1}) > 0.999);
    }
}

// Across modulations the carrier SNR carries the frame over, through both waveforms' carrier SNR
// at one channel SNR: a 16-FSK frame read 17.2 - 5.56 dB above DQPSK's x50 decodes as DQPSK half
// the time, and back; a frame with no carrier SNR (no payload symbol heard) never.
ULTRA_TEST(anotherModulationReadsTheCarrierSnrThroughBothOffsets) {
    const double fsk_over_dqpsk =
        carrierOverChannelDb(Modulation::Fsk16) - carrierOverChannelDb(Modulation::Dqpsk);
    CHECK_NEAR(decodeOdds(readAt(2, 0.9, 2.65 + fsk_over_dqpsk), RungCode{3}), 0.5, 1e-9);
    CHECK_NEAR(decodeOdds(readAt(3, 0.9, 8.85 - fsk_over_dqpsk), RungCode{2}), 0.5, 1e-9);
    CHECK(decodeOdds(readAt(2, 0.9, kNone), RungCode{3}) == 0.0);
}

// Only a pair of robust rungs has odds, in every build: a reading or a target off the robust
// ladder (an OFDM rung, a code no rung has) gives 0, however good the reading. An OFDM QPSK
// reading at 0 dB carried to 16-FSK through no offset would read 17.2 dB there, all but certain.
ULTRA_TEST(onlyARobustPairHasOdds) {
    const FrameReading good = readAt(1, 0.9, 20.0);
    CHECK(decodeOdds(good, RungCode{2}) > 0.99);
    for (const std::uint8_t code :
         {std::uint8_t{4}, std::uint8_t{13}, std::uint8_t{0}, std::uint8_t{200}}) {
        CHECK(decodeOdds(readAt(code, 0.9, 0.0), RungCode{1}) == 0.0);
        CHECK(decodeOdds(readAt(code, 0.9, 30.0), RungCode{3}) == 0.0);
        CHECK(decodeOdds(good, RungCode{code}) == 0.0);
    }
    CHECK(std::isnan(carrierOverChannelDb(Modulation::Qpsk)));
}

// Each curve rises from nothing to certain within 5 widths of its x50, and every code's
// threshold in bit information lies above its rate (the channel coding theorem); only the robust
// rungs have curves.
ULTRA_TEST(theCurvesRiseAndEachThresholdLiesAboveItsRate) {
    for (const RobustCurves& curves : kRobustCurves) {
        for (const DecodeCurve& curve : {curves.information, curves.carrier_snr_db}) {
            CHECK(curve.at(curve.x50 - 5.0 * curve.width) < 0.01);
            CHECK(curve.at(curve.x50 + 5.0 * curve.width) > 0.99);
            CHECK(curve.at(curve.x50 - 0.01) < curve.at(curve.x50 + 0.01));
        }
        const Rung* rung = rungOfCode(curves.rung);
        CHECK(rung != nullptr && curves.information.x50 > rung->rate.value());
        CHECK(robustCurves(curves.rung).has_value());
    }
    CHECK(!robustCurves(RungCode{4}).has_value());
}

}  // namespace ultra::rate
