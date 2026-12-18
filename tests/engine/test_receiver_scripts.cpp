// The OFDM rung command through the DataReceiver (docs/design/engine.md, The OFDM rung command):
// a descriptor alone, a station that commands nothing, and a scripted down step that link takes
// provisionally.

#include <cstddef>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_reducers.hpp"
#include "engine/ofdm_information.hpp"
#include "engine/ofdm_wishes.hpp"
#include "rate/ofdm_controller.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "wire/control_frame.hpp"

using namespace ultra;
using engine::flat;
using engine::ScriptedOutcome;

namespace {

constexpr RungCode kFour{4};
constexpr RungCode kFive{5};
constexpr RungCode kSix{6};

}  // namespace

namespace {

constexpr RungCode kSeven{7};
// The call's keys: the callee's callsign key, arbitrary here (the test seals both ends itself).
constexpr session::CallKeys kKeys{0x5EA1ED01U, 0x5EA1ED01U};

session::DataSetup answererAt(RungCode rung) {
    return {.role = session::CallRole::Answerer,
            .peer = wire::StationHash{0x1234},
            .seq = 77,
            .generation = 1,
            .band = Band::Wide,
            .first_rung = rung,
            .deaf_after = 4800,
            .peer_deaf_after = 9600,
            .peer_free_at = 600000,
            .peer_frame_start = 100000,
            .keys = kKeys};
}

// A burst's descriptor at `rung`, decoded; `alone`: the burst ends with it (no member event).
rx::RxEvent descriptorAt(RungCode rung, SampleTime start, bool alone) {
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::DescriptorDecoded;
    event.evidence.start = start;
    event.evidence.clock_ratio = 1.0;
    event.last = alone;
    const auto frames = static_cast<std::uint8_t>(engine::dataWindow(Band::Wide, rung));
    const auto codewords =
        static_cast<std::uint8_t>(rx::ofdmDataCode(*rungOfCode(rung)).air_bits / 648);
    event.descriptor = wire::Descriptor{frames, codewords, rung, true, 0, 0};
    return event;
}

rx::RxEvent failedMember(RungCode rung, SampleTime start, std::size_t slot) {
    rx::RxEvent event{};
    const Rung& shape = *rungOfCode(rung);
    event.kind = rx::RxEventKind::FrameFailed;
    event.evidence.start = start;
    event.evidence.clock_ratio = 1.0;
    event.member = slot;
    event.last = slot + 1 == engine::dataWindow(Band::Wide, rung);
    event.modulation = shape.modulation;
    event.code = rx::ofdmDataCode(shape);
    return event;
}

}  // namespace

// A decoded descriptor with no member after it (defensive: rx closes a burst on its members)
// still settles its rung: the receiver expects the next burst there, answers nothing, and a
// scripted wish back to the rung left is a command (Codex, on the scripted-wish harness).
ULTRA_TEST(aDescriptorAloneMovesTheExpectedRungAndAnswersNothing) {
    engine::DataReceiver receiver(
        answererAt(kSix), wire::StationHash{0x5678}, nullptr,
        {.commands = true, .policy = std::nullopt, .scripted = {{1, kSeven}, {2, kSix}}});
    constexpr SampleTime kFirst = 1000000;
    engine::DataOutcome outcome = receiver.event(descriptorAt(kSix, kFirst, false), 0);
    for (std::size_t i = 0; i < engine::dataWindow(Band::Wide, kSix); ++i)
        outcome = receiver.event(failedMember(kSix, kFirst, i), 0);
    CHECK(outcome.ack.has_value());
    CHECK(outcome.scripted.size() == 1 && outcome.scripted[0].outcome == ScriptedOutcome::Taken);

    outcome = receiver.event(descriptorAt(kSeven, kFirst + 1700000, true), 0);
    CHECK(outcome.settled.has_value());
    CHECK(!outcome.ack.has_value());
    const std::optional<rx::OfdmBurstExpectation> expected = receiver.expectation().ofdm_burst;
    CHECK(expected.has_value() && expected->settled_rung == kSeven);
    CHECK(outcome.scripted.size() == 2);
    if (outcome.scripted.size() == 2) {
        CHECK(outcome.scripted[0].rung == kSeven &&
              outcome.scripted[0].outcome == ScriptedOutcome::Carried);
        CHECK(outcome.scripted[1].rung == kSix &&
              outcome.scripted[1].outcome == ScriptedOutcome::Taken);
    }
}

// Codex on 233d8b32: a station that commands nothing (receiver_commands off) with a policy and a
// reducer still carries its script, and only its script: the OFDM controller stays off, so the
// next, unscripted, burst's ACK names no rung. With commands on, the same burst's ACK carries the
// controller's wish (down, on a weak channel).
namespace {

struct Commanded {
    std::vector<engine::ScriptedEvent> scripted;  // the first burst's
    RungCode first = kNoRung;                     // each burst's ACK rung
    RungCode second = kNoRung;
};

// Two bursts at 6 then 7, every member failed and read at 0 dB, where the controller wants a step
// down; the script asks 7 at the first.
Commanded commandedOverTwoBursts(bool commands) {
    const rate::OfdmReducer* reducer = engine::DataReducers::shared().reducerFor(phy::kWideOfdm);
    CHECK(reducer != nullptr);
    engine::DataReceiver receiver(
        answererAt(kSix), wire::StationHash{0x5678}, reducer,
        {.commands = commands,
         .policy = rate::OfdmRatePolicy{.horizon_s = 60.0,
                                        .cost = {.up_s = 1.0, .down_s = 1.0, .retry_up_s = 1.0},
                                        .bound = {0.0, 0.0, 0.0, 0.0}},
         .scripted = {{1, kSeven}}});
    Commanded commanded;
    SampleTime start = 1000000;
    for (const RungCode rung : {kSix, kSeven}) {
        engine::DataOutcome outcome = receiver.event(descriptorAt(rung, start, false), 0);
        for (std::size_t i = 0; i < engine::dataWindow(Band::Wide, rung); ++i) {
            rx::RxEvent member = failedMember(rung, start, i);
            member.evidence.data_evidence.information = flat(0.0);
            member.evidence.carrier_snr_db = 0.0;
            outcome = receiver.event(member, 0);
        }
        CHECK(outcome.ack.has_value());
        const RungCode acked = outcome.ack ? outcome.ack->word.rung : kNoRung;
        if (rung == kSix) {
            commanded.scripted = outcome.scripted;
            commanded.first = acked;
        } else {
            commanded.second = acked;
        }
        start += 1700000;
    }
    return commanded;
}

}  // namespace

ULTRA_TEST(withoutCommandsOnlyTheScriptIsCarried) {
    const Commanded held = commandedOverTwoBursts(false);
    CHECK(held.scripted.size() == 1 && held.scripted[0].outcome == ScriptedOutcome::Taken);
    CHECK(held.first == kSeven && held.second == kNoRung);
    const Commanded commanding = commandedOverTwoBursts(true);
    CHECK(commanding.first == kSeven && commanding.second != kNoRung &&
          commanding.second.value < kSeven.value);
}

// Codex on 98c22f0b: a scripted down step (5 to 4) taken, then a burst under the flipped chirp
// order with nothing decoded. link takes the step provisionally and clears the ACK word, but a
// flip back restores the command, so the script has not ended yet. A flip back with nothing
// proven then a descriptor at 4 carries it, once; a second flipped burst confirms the step and
// retires it, once.
namespace {

// A burst of `rung`'s robust shape under the flipped chirp order (DownUp), every member failed.
std::vector<rx::RxEvent> flippedRobustFailed(SampleTime start) {
    constexpr RungCode kRobust{3};
    const Rung& shape = *rungOfCode(kRobust);
    const std::size_t members = engine::dataWindow(Band::Wide, kRobust);
    std::vector<rx::RxEvent> events;
    for (std::size_t k = 0; k < members; ++k) {
        rx::RxEvent member{};
        member.kind = rx::RxEventKind::FrameFailed;
        member.evidence.start = start;
        member.evidence.clock_ratio = 1.0;
        member.evidence.chirp_order = sync::ChirpOrder::DownUp;
        member.member = k;
        member.last = k + 1 == members;
        member.modulation = shape.modulation;
        member.code = rx::robustDataShape(shape).code;
        events.push_back(member);
    }
    return events;
}

// An OFDM burst at `rung` under the call's order: its descriptor decoded or lost, members failed.
std::vector<rx::RxEvent> ofdmFailed(RungCode rung, SampleTime start, bool descriptor) {
    std::vector<rx::RxEvent> events{descriptorAt(rung, start, false)};
    if (!descriptor) {
        events.front().kind = rx::RxEventKind::DescriptorLost;
        events.front().descriptor.reset();
    }
    for (std::size_t i = 0; i < engine::dataWindow(Band::Wide, rung); ++i)
        events.push_back(failedMember(rung, start, i));
    return events;
}

std::vector<engine::ScriptedEvent> scriptedOf(engine::DataReceiver& receiver,
                                              const std::vector<rx::RxEvent>& events) {
    std::vector<engine::ScriptedEvent> scripted;
    for (const rx::RxEvent& event : events) {
        const engine::DataOutcome outcome = receiver.event(event, 0);
        scripted.insert(scripted.end(), outcome.scripted.begin(), outcome.scripted.end());
    }
    return scripted;
}

// A receiver at 5 whose script took 4 on the first burst, then the flipped burst.
struct ProvisionalStep {
    engine::DataReceiver receiver{
        answererAt(kFive), wire::StationHash{0x5678}, nullptr,
        engine::RateSetup{.commands = false, .policy = std::nullopt, .scripted = {{1, kFour}}}};
    SampleTime at = 1000000;

    ProvisionalStep() {
        const auto taken = scriptedOf(receiver, ofdmFailed(kFive, at, true));
        CHECK(taken.size() == 1 && taken[0].outcome == ScriptedOutcome::Taken);
        at += 1700000;
        CHECK(scriptedOf(receiver, flippedRobustFailed(at)).empty());  // not ended: reversible
        at += 1700000;
    }
};

}  // namespace

ULTRA_TEST(aProvisionalStepThatFlipsBackLeavesTheScriptToBeCarried) {
    ProvisionalStep step;
    CHECK(scriptedOf(step.receiver, ofdmFailed(kFive, step.at, false)).empty());
    const auto carried = scriptedOf(step.receiver, ofdmFailed(kFour, step.at + 1700000, true));
    CHECK(carried.size() == 1 && carried[0].outcome == ScriptedOutcome::Carried &&
          carried[0].rung == kFour);
}

ULTRA_TEST(aProvisionalStepThatStandsRetiresTheScript) {
    ProvisionalStep step;
    const auto retired = scriptedOf(step.receiver, flippedRobustFailed(step.at));
    CHECK(retired.size() == 1 && retired[0].outcome == ScriptedOutcome::Retired &&
          retired[0].rung == kFour);
}
