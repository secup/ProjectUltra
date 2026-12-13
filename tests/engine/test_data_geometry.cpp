// The call's data geometry (docs/design/engine.md, One length function, one window rule).

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "link/arq.hpp"
#include "rx/data_shape.hpp"
#include "tx/ack_tx.hpp"
#include "tx/robust_frame.hpp"

using namespace ultra;

namespace {

constexpr RungCode kRung1{1};
constexpr RungCode kRung2{2};
constexpr RungCode kRung3{3};

}  // namespace

ULTRA_TEST(theRobustDataRungsAreTheCatalogsThree) {
    CHECK((engine::robustDataRungs() == std::vector<RungCode>{kRung1, kRung2, kRung3}));
}

ULTRA_TEST(eachRungsWindowIsTheLargestWithin19Seconds) {
    // Codex's check values on #141: W 1, 3, 6 and the full bursts' lengths.
    CHECK(engine::dataWindow(kRung1) == 1 && engine::dataWindow(kRung2) == 3 &&
          engine::dataWindow(kRung3) == 6);
    CHECK(engine::fullBurstSamples(kRung1) == 550144);
    CHECK(engine::fullBurstSamples(kRung2) == 795904);
    CHECK(engine::fullBurstSamples(kRung3) == 802048);
    for (const RungCode rung : engine::robustDataRungs()) {
        const std::size_t w = engine::dataWindow(rung);
        CHECK(engine::fullBurstSamples(rung) <= engine::kMaxBurstSamples);
        CHECK(w == link::kMaxWindow ||
              engine::dataBurstSamples(rung, w + 1) > engine::kMaxBurstSamples);
    }
}

ULTRA_TEST(theLengthIsTheRenderedBurstsLength) {
    // One length function: what tx renders for the shape at W members.
    for (const RungCode rung : engine::robustDataRungs()) {
        const rx::BurstExpectation e = engine::burstExpectation(rung);
        CHECK(e.members == engine::dataWindow(rung));
        const std::vector<std::vector<std::uint8_t>> members(
            e.members, std::vector<std::uint8_t>(e.member.code.air_bits / 8, 0x5A));
        const std::vector<float> audio =
            tx::robustBurst(e.member.modulation, members, e.member.code.air_bits, 0.5);
        CHECK(static_cast<SampleTime>(audio.size()) == engine::fullBurstSamples(rung));
    }
}

ULTRA_TEST(theFullRateIsTheWindowsPayloadOverOneTurn) {
    const link::PeerTiming timing{.my_deaf_after = 4800, .peer_deaf_after = 9600};
    // Rung 1: 53 payload bytes over its burst, two reply gaps (deaf-after + the 480 guard) and the
    // ACK.
    const double turn = 550144.0 + 4800 + 9600 + 2 * 480.0 + tx::renderedAckSamples();
    CHECK(engine::fullRateBps(kRung1, timing) > 0.0);
    CHECK(std::abs(engine::fullRateBps(kRung1, timing) - 53 * 8 * 48000.0 / turn) < 1e-9);
    CHECK(engine::fullRateBps(kRung3, timing) > engine::fullRateBps(kRung2, timing));
    CHECK(engine::fullRateBps(kRung2, timing) > engine::fullRateBps(kRung1, timing));
}
