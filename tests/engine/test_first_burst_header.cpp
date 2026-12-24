// How long a call its caller's first burst made reads frame 3 (session.md, Frame 3 after an
// unanswered first burst): until a second burst shows the caller had its answer. And how many times
// its one frame goes (link.md, The tail).

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/burst_pump.hpp"
#include "engine/call_fixture.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_sender.hpp"
#include "engine/first_burst.hpp"
#include "engine/receiver_request.hpp"
#include "rate/first_burst.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/control_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

using namespace ultra;
using namespace call_fixture;

namespace {

constexpr RungCode kFirst{4};

// A burst's header alone, decoded, its members never heard.
rx::RxEvent headOf(const wire::ControlFrame& frame, std::uint32_t key, SampleTime start) {
    std::vector<std::uint8_t> content(wire::kShortContentBytes);
    wire::packControl(frame, content);
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::DescriptorDecoded;
    event.modulation = Modulation::Qpsk;
    event.code = tx::ofdmDescriptorShape(phy::kWideOfdm).code;
    event.info.resize(content.size() + wire::kCrcBytes);
    wire::sealInfoBlock(content, key, event.info);
    event.descriptor = wire::Descriptor{1, 8, kFirst, true, 0, 0};
    event.evidence.start = start;
    event.last = true;
    return event;
}

bool mayBeAsked(const engine::DataReceiver& receiver) {
    const rx::Expectation expected = receiver.expectation();
    return expected.controls == engine::controlCodes(wire::kDecliningCode);
}

}  // namespace

ULTRA_TEST(aFirstBurstsCalleeReadsFrame3UntilASecondBurst) {
    session::DataSetup setup = setupAt(session::CallRole::Answerer, kFirst);
    CHECK(!mayBeAsked(engine::DataReceiver(setup, kB)));
    setup.by_burst = true;
    engine::DataReceiver receiver(setup, kB);
    CHECK(mayBeAsked(receiver));
    const std::uint32_t call_key = wire::callPairKey(kA, kB, kKeys.callee);
    const auto first = receiver.event(
        headOf({kSeq, kA, kB, wire::CallBurst{1, kFirst, 100, 40}}, call_key, 100'000), 0);
    CHECK(!first.expectation_changed && mayBeAsked(receiver));
    rx::RxEvent lost = headOf({0, kA, kB, wire::Descriptor{1, 8, kFirst, true, 0, 0}},
                              wire::pairKey(kA, kB), 500'000);
    lost.kind = rx::RxEventKind::DescriptorLost;
    lost.descriptor.reset();
    CHECK(!receiver.event(lost, 0).expectation_changed && !receiver.callerWentOn());
    CHECK(mayBeAsked(receiver));  // a burst that proved nothing: the caller may still ask
    const auto own = receiver.event(headOf({0, kA, kB, wire::Descriptor{1, 8, kFirst, true, 0, 0}},
                                           wire::pairKey(kA, kB), 1'000'000),
                                    0);
    CHECK(own.expectation_changed && receiver.callerWentOn() && !mayBeAsked(receiver));
}

// Once behind the Short chirp the call named, twice behind a Full one: a resend's, or the first's
// where this station cannot render the Short one in time. The two copies are the stream's longest
// burst, so a burst that opens a call waits for no later answer.
ULTRA_TEST(oneFrameGoesAloneOnlyBehindAShortChirp) {
    using enum sync::ChirpLength;
    session::DataSetup setup = setupAt(session::CallRole::Caller, kFirst);
    setup.first_chirp = Short;
    engine::DataSender sender(setup, kA, streamOf(20));
    const auto first = sender.nextJob(0);
    CHECK(first && first->chirp == Short && first->frames.size() == 1);
    (void)sender.sent(1'200'000, 0, 0.0);
    CHECK(!sender.answered(rx::AckEvent{}, 0));
    const auto again = sender.nextJob(0);
    CHECK(again && again->chirp == Full && again->frames.size() == 2);

    setup.by_burst = true;
    const link::FileStream stream = streamOf(20);
    setup.payload_bytes = static_cast<std::uint16_t>(stream.bytes.size());
    engine::DataSender opener(setup, kA, stream);
    CHECK(opener.nextJob(0).has_value());
    CHECK(!opener.sent(1'200'000, 0, 0.0).late.has_value());

    setup.by_burst = false;
    engine::DataSender slow(setup, kA, streamOf(20));
    const auto full = slow.nextJob(0, 0, engine::RenderRoom{.frame_bound = 60'000});
    CHECK(full && full->chirp == Full && full->frames.size() == 2);
}

// The cap covers a lone frame. A longer burst is checked at its own price and the caller's reading:
// taken on a strong one, at a lower rung or not at all on a weaker one, never above the cap.
ULTRA_TEST(aLongFirstBurstIsWeighedByItsCaller) {
    constexpr SampleTime kDeaf = 3'840;
    constexpr RungCode kCap{8};
    const auto lone =
        engine::firstBurstTimes(Band::Wide, kDeaf, kDeaf, engine::loneFrameSlots(Band::Wide));
    const auto full = engine::firstBurstTimes(Band::Wide, kDeaf, kDeaf, 13);
    CHECK(full.failed - lone.failed == 11 * lone.member && full.setup == lone.setup);
    const auto chosen = [&](std::size_t bytes, double reading_db) {
        return engine::chosenFirstBurst(Band::Wide, {kCap, bytes, reading_db, kDeaf}, kDeaf);
    };
    CHECK(chosen(40, -20.0) == engine::firstBurstRung(Band::Wide, kCap, 40));
    constexpr std::size_t kLong = 60'000;
    CHECK(chosen(kLong, 40.0) == kCap);
    CHECK(!chosen(kLong, 0.0));
    const auto middle = chosen(kLong, 16.0);
    CHECK(middle && middle->value < kCap.value);
}

// At 500 Hz a lone frame goes alone, on every OFDM rung. A burst holds two at most, and on a strong
// reading the longer one passes at the cap too.
ULTRA_TEST(aFirstBurstAt500HzHoldsItsCapAtAnyLength) {
    constexpr SampleTime kDeaf = 3'840;
    using enum sync::ChirpLength;
    for (const RungCode rung : kOfdmRungCodes) {
        CHECK(engine::dataWindow(Band::Narrow, rung) == 2);
        for (const auto chirp : {Full, Short}) {
            CHECK(engine::tailFloor(Band::Narrow, rung, 1, chirp) == 1);
            CHECK(engine::tailFloor(Band::Narrow, rung, 2, chirp) == 2);
        }
    }
    CHECK(engine::loneFrameSlots(Band::Narrow) == 1 && engine::loneFrameSlots(Band::Wide) == 2);
    const auto cap = rate::firstBurstCap(
        Band::Narrow, 40.0,
        engine::firstBurstTimes(Band::Narrow, kDeaf, kDeaf, engine::loneFrameSlots(Band::Narrow)));
    CHECK(cap.has_value());
    if (!cap) return;
    for (const std::size_t bytes : {std::size_t{40}, std::size_t{60'000}})
        CHECK(engine::chosenFirstBurst(Band::Narrow, {*cap, bytes, 40.0, kDeaf}, kDeaf) ==
              engine::firstBurstRung(Band::Narrow, *cap, bytes));
}

// A lower rung needs more slots for the same bytes: rung 5 passes at rung 8's five, not at the ten
// it takes itself, and rung 4 passes at its thirteen.
ULTRA_TEST(aLowerRungIsWeighedAtItsOwnLength) {
    constexpr SampleTime kDeaf = 8'160;
    constexpr double kReading = 14.0;
    constexpr RungCode kCap{8};
    const auto cap_at = [](std::size_t slots) {
        return rate::firstBurstCap(Band::Wide, kReading,
                                   engine::firstBurstTimes(Band::Wide, kDeaf, kDeaf, slots));
    };
    CHECK(cap_at(5) == RungCode{5} && cap_at(10) == RungCode{4} && cap_at(13) == RungCode{4});
    CHECK(engine::chosenFirstBurst(Band::Wide, {kCap, 3'000, kReading, kDeaf}, kDeaf) ==
          RungCode{4});
}
