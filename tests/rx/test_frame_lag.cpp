// The lag a station charges for hearing a frame, stated before it has a receiver: the receiver's
// own promise, its read's tail included.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "base/rung.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_lag.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

BurstExpectation burstOf(std::uint8_t rung, std::size_t members) {
    return {.member = robustDataShape(*rungOfCode(RungCode{rung})), .members = members};
}

SampleTime tailOf(Band band, const BurstExpectation& burst) {
    return frameDecisionLag(band, std::array{burst}) - receiverDecisionLag();
}

}  // namespace

// A receiver of rung 1 alone waits past a burst's last place for that place's read and nothing
// else, so its closure is this lag, the chirp's stretch on the card's clock (29 samples) and the
// rounding of a place (2).
ULTRA_TEST(aReceiversClosureIsTheLagStatedWithoutOne) {
    const BurstExpectation burst = burstOf(1, 1);
    const RobustReceiver receiver(
        Band::Wide, std::array{burst.member},
        [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return true; }, std::nullopt,
        sync::chirpOf(Band::Wide, sync::ChirpLength::Short));
    CHECK(receiver.closureLag(burst) == frameDecisionLag(Band::Wide, std::array{burst}) + 31);
}

// DQPSK reads nothing past its last symbol; 500 Hz's longer chips reach further than wideband's.
ULTRA_TEST(aFramesTailIsItsReadersOnItsBand) {
    CHECK(tailOf(Band::Wide, burstOf(3, 3)) == 0);
    CHECK(tailOf(Band::Wide, burstOf(1, 1)) > 0);
    CHECK(tailOf(Band::Narrow, burstOf(1, 1)) > tailOf(Band::Wide, burstOf(1, 1)));
}

// A later member's timing has drifted further; the longest of several bursts is what is charged.
ULTRA_TEST(theLagCoversEveryMemberAndEveryBurst) {
    CHECK(tailOf(Band::Wide, burstOf(2, 3)) > tailOf(Band::Wide, burstOf(2, 1)));
    const std::array both{burstOf(3, 3), burstOf(1, 1)};
    CHECK(frameDecisionLag(Band::Wide, both) ==
          frameDecisionLag(Band::Wide, std::array{burstOf(1, 1)}));
}

}  // namespace ultra::rx
