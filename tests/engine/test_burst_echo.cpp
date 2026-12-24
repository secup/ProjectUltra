// One transmission read as two bursts (engine.md, the DATA receiver's rule 1): its chirp can be
// found twice, milliseconds apart, and both readings close. The peer hears one answer.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/receiver_events.hpp"
#include "wire/station.hpp"

using namespace ultra;

namespace {

constexpr RungCode kRung{5};
constexpr SampleTime kStart = 1'000'000;
constexpr SampleTime kEcho = 491;

engine::DataReceiver answerer() {
    return {receiver_events::answererAt(kRung), wire::StationHash{0x5678}};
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

ULTRA_TEST(aBurstBehindAFalseChirpIsStillAnswered) {
    // The false one's end passes before the burst's: the peer was still sending and heard nothing.
    engine::DataReceiver receiver = answerer();
    CHECK(answerTo(receiver, kStart).has_value());
    CHECK(answerTo(receiver, kStart + samplesFromMs(3'000)).has_value());
}
