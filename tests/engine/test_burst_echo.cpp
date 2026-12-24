// One transmission read as two bursts (engine.md, the DATA receiver's rule 1): its chirp can be
// found twice, milliseconds apart, and both readings close. The peer hears one answer.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/receiver_events.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/known_block.hpp"
#include "wire/station.hpp"

using namespace ultra;

namespace {

constexpr wire::StationHash kMe{0x5678};
constexpr RungCode kRung{5};
constexpr SampleTime kStart = 1'000'000;
constexpr SampleTime kEcho = 491;

engine::DataReceiver answerer() {
    return {receiver_events::answererAt(kRung), kMe};
}

// The call's first frame, read in slot 0 of a burst at `start`.
rx::RxEvent decodedFirst(SampleTime start) {
    rx::RxEvent event = receiver_events::failedMember(kRung, start, 0);
    const session::DataSetup call = receiver_events::answererAt(kRung);
    const std::size_t block_bytes = engine::dataBlockBytes(Band::Wide, kRung);
    std::vector<std::uint8_t> content(wire::contentBytes(block_bytes));
    const std::vector<std::uint8_t> payload(wire::dataCapacityBytes(content.size()), 1);
    wire::packData({.seq = 0, .offset = 0, .from_origin = wire::fromOrigin(0, 0), .move_epoch = 0},
                   payload, content);
    event.kind = rx::RxEventKind::FrameDecoded;
    event.info.resize(block_bytes);
    wire::sealInfoBlock(
        content, wire::dataKey(wire::callPairKey(call.peer, kMe, call.keys.callee), call.seq),
        event.info);
    return event;
}

// The ACK of a whole burst at `start`, no member decoded.
std::optional<engine::AckJob> answerTo(engine::DataReceiver& receiver, SampleTime start) {
    (void)receiver.event(receiver_events::descriptorAt(kRung, start, false), 0);
    std::optional<engine::AckJob> ack;
    for (std::size_t k = 0; k < engine::dataWindow(Band::Wide, kRung); ++k)
        ack = receiver.event(receiver_events::failedMember(kRung, start, k), 0).ack;
    return ack;
}

}  // namespace

ULTRA_TEST(aBurstReadTwiceIsAnsweredOnce) {
    engine::DataReceiver receiver = answerer();
    const std::optional<engine::AckJob> first = answerTo(receiver, kStart);
    CHECK(first.has_value());
    if (!first) return;
    CHECK(!answerTo(receiver, kStart + kEcho).has_value());
    // The peer's next burst follows the answer.
    CHECK(answerTo(receiver, first->not_before + samplesFromMs(3'000)).has_value());
}

ULTRA_TEST(twoReadingsSideBySideAreKeptApartAndAnsweredOnce) {
    // rx reads both at once: each event of the first is followed by its echo's.
    engine::DataReceiver receiver = answerer();
    const std::array<SampleTime, 2> starts{kStart, kStart + kEcho};
    for (const SampleTime start : starts)
        (void)receiver.event(receiver_events::descriptorAt(kRung, start, false), 0);
    const std::size_t members = engine::dataWindow(Band::Wide, kRung);
    std::size_t answers = 0;
    std::size_t whole = 0;  // settled with their descriptor and every member
    for (std::size_t k = 0; k < members; ++k) {
        for (const SampleTime start : starts) {
            const engine::DataOutcome read =
                receiver.event(receiver_events::failedMember(kRung, start, k), 0);
            // Each burst's number, from its first event to its ACK.
            const std::uint32_t number = start == kStart ? 1 : 2;
            CHECK(read.rx_burst == number && read.read && read.read->slot == k);
            CHECK(!read.settled || read.settled->rx_burst == number);
            CHECK(!read.ack || read.ack->rx_burst == number);
            if (read.ack) ++answers;
            const auto& settled = read.settled;
            if (settled && settled->failed == members && settled->descriptor_rung == kRung) ++whole;
        }
    }
    CHECK(answers == 1);
    CHECK(whole == 2);
}

ULTRA_TEST(aShortTailsSecondReadingIsNotAnsweredAtAWindowsEnd) {
    // Two members announced. The echo lost its descriptor but reads a member, which proves its
    // rung, so it is timed on the whole window.
    engine::DataReceiver receiver = answerer();
    rx::RxEvent descriptor = receiver_events::descriptorAt(kRung, kStart, false);
    if (descriptor.descriptor) descriptor.descriptor->frames = 2;
    (void)receiver.event(descriptor, 0);
    (void)receiver.event(receiver_events::failedMember(kRung, kStart, 0), 0);
    rx::RxEvent last = receiver_events::failedMember(kRung, kStart, 1);
    last.last = true;
    CHECK(receiver.event(last, 0).ack.has_value());
    (void)receiver.event(decodedFirst(kStart - kEcho), 0);
    std::optional<engine::DataOutcome> echo;
    for (std::size_t k = 1; k < engine::dataWindow(Band::Wide, kRung); ++k)
        echo = receiver.event(receiver_events::failedMember(kRung, kStart - kEcho, k), 0);
    CHECK(echo && echo->settled && echo->settled->decoded == 1 && !echo->ack);
}

ULTRA_TEST(aBurstBehindAFalseChirpIsStillAnswered) {
    // A robust burst is answered though nothing of it decoded. The false one's end passes before
    // the real one's: the peer was still sending and heard nothing.
    constexpr RungCode kRobust{1};
    engine::DataReceiver receiver(receiver_events::answererAt(kRobust), kMe);
    const rx::RobustShape shape = rx::robustDataShape(*rungOfCode(kRobust));
    rx::RxEvent burst{};
    burst.kind = rx::RxEventKind::FrameFailed;
    burst.modulation = shape.modulation;
    burst.code = shape.code;
    burst.evidence.start = kStart;
    burst.evidence.clock_ratio = 1.0;
    burst.last = true;
    CHECK(receiver.event(burst, 0).ack.has_value());
    burst.evidence.start += samplesFromMs(3'000);
    CHECK(receiver.event(burst, 0).ack.has_value());
}
