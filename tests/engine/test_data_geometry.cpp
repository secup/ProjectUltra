// The call's data geometry (docs/design/engine.md, One length function, one window rule).

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "link/arq.hpp"
#include "rx/data_shape.hpp"
#include "tx/ack_tx.hpp"
#include "tx/robust_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

using namespace ultra;

namespace {

constexpr RungCode kRung1{1};
constexpr RungCode kRung2{2};
constexpr RungCode kRung3{3};

}  // namespace

ULTRA_TEST(theRobustDataRungsAreTheCatalogsThree) {
    CHECK((kRobustRungCodes == std::array{kRung1, kRung2, kRung3}));
}

ULTRA_TEST(eachRungsWindowIsTheLargestWithin19Seconds) {
    // Codex's check values on #141: W 1, 3, 6 and the full bursts' lengths.
    CHECK(engine::dataWindow(kRung1) == 1 && engine::dataWindow(kRung2) == 3 &&
          engine::dataWindow(kRung3) == 6);
    CHECK(engine::fullBurstSamples(kRung1) == 550144);
    CHECK(engine::fullBurstSamples(kRung2) == 795904);
    CHECK(engine::fullBurstSamples(kRung3) == 802048);
    for (const RungCode rung : kRobustRungCodes) {
        const std::size_t w = engine::dataWindow(rung);
        CHECK(engine::fullBurstSamples(rung) <= engine::kMaxBurstSamples);
        CHECK(w == link::kMaxWindow ||
              engine::dataBurstSamples(rung, w + 1) > engine::kMaxBurstSamples);
    }
}

ULTRA_TEST(theLengthIsTheRenderedBurstsLength) {
    // One length function: what tx renders for the shape at W members.
    for (const RungCode rung : kRobustRungCodes) {
        const rx::BurstExpectation e = engine::burstExpectation(rung);
        CHECK(e.members == engine::dataWindow(rung));
        const std::vector<std::vector<std::uint8_t>> members(
            e.members, std::vector<std::uint8_t>(e.member.code.air_bits / 8, 0x5A));
        const std::vector<float> audio = tx::robustBurst(e.member.modulation, members,
                                                         e.member.code.air_bits, 0.5, {Band::Wide});
        CHECK(static_cast<SampleTime>(audio.size()) == engine::fullBurstSamples(rung));
    }
}

ULTRA_TEST(aTurnWaitsForTheLaterOfTheAckersReadinessAndTheSendersDecision) {
    // Codex on v2-engine-data: the sender cannot key its next burst before it has decided the ACK,
    // and an ACK's sync may start as late as its window allows. The two waits overlap.
    constexpr SampleTime kSender = 4800;
    constexpr SampleTime kAcker = 9600;
    const SampleTime ready =
        kSender + 480 + tx::ackShapeFor(kRung1).rendered_samples + kAcker + 480;
    const SampleTime decided = kSender + SampleTime{2} * 480 + 72000 +
                               static_cast<SampleTime>(tx::kAckLeadSamples) +
                               tx::ackShapeFor(kRung1).sync_to_end;
    CHECK(ready == 91136 && decided == 153536);
    CHECK(engine::turnSamples(kRung1, kSender, kAcker) == 550144 + decided);
    // Reversed, the sender's longer deaf-after delays both.
    CHECK(engine::turnSamples(kRung1, kAcker, kSender) == 550144 + decided + kAcker - kSender);
    const double rate = engine::fullRate(kRung1, kSender, kAcker);
    CHECK(std::abs(rate - 50 * kSampleRateHz / static_cast<double>(550144 + decided)) < 1e-9);
    CHECK(engine::fullRate(kRung3, kSender, kAcker) > engine::fullRate(kRung2, kSender, kAcker));
    CHECK(engine::fullRate(kRung2, kSender, kAcker) > rate);
}

// One scale on both sides of the crossing (rate.md): at rung 3, the last robust rung, and rung 4,
// the first OFDM one, the full rate times the physical turn is exactly the stream bytes one full
// burst carries, whichever end has the longer deaf-after.
ULTRA_TEST(theFullRateIsTheBytesOfAFullBurstOverItsTurnOnBothSides) {
    for (const RungCode rung : {RungCode{3}, RungCode{4}}) {
        const std::size_t frame_bytes =
            wire::dataCapacityBytes(wire::contentBytes(engine::dataBlockBytes(rung)));
        const double burst_bytes = static_cast<double>(engine::dataWindow(rung) * frame_bytes);
        for (const auto& [sender, acker] : {std::pair<SampleTime, SampleTime>{4800, 9600},
                                            std::pair<SampleTime, SampleTime>{9600, 4800}}) {
            const double turn_s =
                static_cast<double>(engine::turnSamples(rung, sender, acker)) / kSampleRateHz;
            CHECK(std::abs(engine::fullRate(rung, sender, acker) * turn_s - burst_bytes) < 1e-6);
        }
    }
}

// A burst with no proven rung is answered only where every rung its sender can be on (the one
// named or below) ends alike and takes one ACK shape: at the floor alone, as the catalog stands.
ULTRA_TEST(anUnprovenBurstIsAnsweredOnlyWhereEveryLowerRungEndsAlike) {
    CHECK(engine::unprovenAckShape(kNoRung) == nullptr);
    CHECK(engine::unprovenAckShape(kRung1) == &tx::ackShapeFor(kRung1));
    for (const Rung& rung : kRungs)
        if (rung.code != kRung1) CHECK(engine::unprovenAckShape(rung.code) == nullptr);
}
