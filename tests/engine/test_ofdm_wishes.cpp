// The OFDM rung command at the receiver (docs/design/engine.md, The OFDM rung command): a decoded
// descriptor retires the command it did not carry, the controller wishes, a scripted wish replaces
// that wish at its settled burst, and every scripted wish is reported.

#include <cstddef>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_reducers.hpp"
#include "engine/ofdm_wishes.hpp"
#include "link/rung_command.hpp"
#include "phy/information_curve.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_controller.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "wire/control_frame.hpp"

using namespace ultra;
using engine::OfdmWishes;
using engine::ScriptedOutcome;
using engine::ScriptedWish;

namespace {

constexpr RungCode kFour{4};
constexpr RungCode kFive{5};
constexpr RungCode kSix{6};

link::RungCommander commanderAt(RungCode rung) {
    return link::RungCommander(rung, [](RungCode r) { return SampleTime{1000} * r.value; });
}

// A member on a flat channel at x dB per-carrier Es/N0: every rung's information per coded bit.
phy::MemberInformation flat(double x_db) {
    phy::MemberInformation member;
    for (std::size_t i = 0; i < kOfdmRungCodes.size(); ++i) {
        const Rung* rung = rungOfCode(kOfdmRungCodes[i]);
        member.per_bit[i] = phy::InformationCurve(rung->modulation).at(powerRatioFromDb(x_db));
    }
    return member;
}

// A burst whose descriptor decoded at `rung` (or was lost), every member read at `rung` with
// `information` and accepted or not.
struct Burst {
    std::vector<rate::OfdmSlot> slots;
    rate::OfdmBurstView view;
};

Burst burstAt(RungCode rung, bool descriptor, bool accepted,
              phy::MemberInformation information = {}) {
    Burst burst;
    burst.slots.assign(13, rate::OfdmSlot{.information = information, .accepted = accepted});
    burst.view = {.descriptor = descriptor ? std::optional<RungCode>(rung) : std::nullopt,
                  .read_rung = rung,
                  .slots = burst.slots,
                  .announced = descriptor ? std::size_t{13} : std::size_t{0}};
    return burst;
}

// The rung the burst settled: its descriptor's, else an accepted member's read rung.
std::optional<RungCode> settledOf(const Burst& burst) {
    if (burst.view.descriptor) return burst.view.descriptor;
    for (const rate::OfdmSlot& slot : burst.slots)
        if (slot.accepted) return burst.view.read_rung;
    return std::nullopt;
}

// Takes the burst into the commander as DataReceiver::close does, then the wishes.
std::vector<engine::ScriptedEvent> take(OfdmWishes& wishes, link::RungCommander& commander,
                                        const Burst& burst) {
    (void)commander.burst(0, false, settledOf(burst));
    return wishes.burst(commander, burst.view, settledOf(burst));
}

std::optional<rate::OfdmController> controllerAt(RungCode first) {
    const rate::OfdmReducer* reducer =
        engine::DataReducers::shared().reducerFor(engine::kDataOfdmGeometry);
    CHECK(reducer != nullptr);
    if (reducer == nullptr) return std::nullopt;
    const rate::LadderRate full_rate =
        rate::ladderOf([](RungCode rung) { return engine::fullRate(rung, 0, 0); });
    return rate::OfdmController::make(
        *reducer, {.geometry = engine::kDataOfdmGeometry,
                   .first = first,
                   .full_rate = full_rate,
                   .policy = {.horizon_s = 60.0,
                              .cost = {.up_s = 1.0, .down_s = 1.0, .retry_up_s = 1.0},
                              .bound = {0.0, 0.0, 0.0, 0.0}}});
}

}  // namespace

ULTRA_TEST(scriptedWishesAreOfdmRungsInIncreasingOrder) {
    CHECK(engine::validScriptedWishes({}));
    const std::vector<ScriptedWish> good{{1, kSix}, {4, kFive}};
    CHECK(engine::validScriptedWishes(good));
    const std::vector<ScriptedWish> robust{{1, RungCode{2}}};
    CHECK(!engine::validScriptedWishes(robust));
    const std::vector<ScriptedWish> zeroth{{0, kSix}};
    CHECK(!engine::validScriptedWishes(zeroth));
    const std::vector<ScriptedWish> duplicate{{3, kSix}, {3, kFive}};
    CHECK(!engine::validScriptedWishes(duplicate));
    const std::vector<ScriptedWish> backwards{{4, kSix}, {2, kFive}};
    CHECK(!engine::validScriptedWishes(backwards));
}

ULTRA_TEST(withoutAPolicyTheCallHoldsAndAScriptedWishIsTakenThenCarried) {
    // Switch off: no command until the second settled burst's script, which the next burst at 6
    // carries.
    link::RungCommander commander = commanderAt(kFive);
    OfdmWishes wishes(std::nullopt, {{2, kSix}});
    CHECK(take(wishes, commander, burstAt(kFive, true, true)).empty());
    CHECK(commander.ackRung() == kNoRung);
    // A burst that settles nothing (descriptor lost, nothing accepted) is not counted.
    CHECK(take(wishes, commander, burstAt(kFive, false, false)).empty());
    const auto taken = take(wishes, commander, burstAt(kFive, true, true));
    CHECK(taken.size() == 1 && taken[0].outcome == ScriptedOutcome::Taken);
    CHECK(taken[0].settled_burst == 2 && taken[0].rung == kSix);
    CHECK(commander.ackRung() == kSix && wishes.settledBursts() == 2);
    const auto carried = take(wishes, commander, burstAt(kSix, true, true));
    CHECK(carried.size() == 1 && carried[0].outcome == ScriptedOutcome::Carried);
    CHECK(commander.current() == kSix && commander.ackRung() == kNoRung);
}

ULTRA_TEST(aScriptedWishTheSenderMissedIsRetiredByTheNextDescriptor) {
    // The ACK carrying 6 is lost: the next burst's descriptor at 5 settles it, and the command
    // is retired, reported, and not said again (no controller to wish it).
    link::RungCommander commander = commanderAt(kFive);
    OfdmWishes wishes(std::nullopt, {{1, kSix}});
    CHECK(take(wishes, commander, burstAt(kFive, true, true)).front().outcome ==
          ScriptedOutcome::Taken);
    const auto retired = take(wishes, commander, burstAt(kFive, true, true));
    CHECK(retired.size() == 1 && retired[0].outcome == ScriptedOutcome::Retired);
    CHECK(commander.ackRung() == kNoRung);
}

ULTRA_TEST(aLostDescriptorKeepsAScriptedCommandOutstanding) {
    // Nothing settles the burst: link keeps repeating the command, and nothing is reported yet.
    link::RungCommander commander = commanderAt(kFive);
    OfdmWishes wishes(std::nullopt, {{1, kSix}});
    (void)take(wishes, commander, burstAt(kFive, true, true));
    CHECK(take(wishes, commander, burstAt(kFive, false, false)).empty());
    CHECK(commander.ackRung() == kSix);
}

ULTRA_TEST(aScriptedWishForTheRungHeldIsIgnoredAndSaidSo) {
    link::RungCommander commander = commanderAt(kFive);
    OfdmWishes wishes(std::nullopt, {{1, kFive}});
    const auto ignored = take(wishes, commander, burstAt(kFive, true, true));
    CHECK(ignored.size() == 1 && ignored[0].outcome == ScriptedOutcome::Ignored);
    CHECK(commander.ackRung() == kNoRung);
}

ULTRA_TEST(aCommandStillOutIgnoresAScriptedWish) {
    // link ignores a wish while a command is out: the second scripted wish meets the first.
    link::RungCommander commander = commanderAt(kFive);
    OfdmWishes wishes(std::nullopt, {{1, kSix}, {2, kFour}});
    (void)take(wishes, commander, burstAt(kFive, true, true));
    // Settled by an accepted member alone: no descriptor retires 6, so 4 meets it outstanding.
    const auto ignored = take(wishes, commander, burstAt(kFive, false, true));
    CHECK(ignored.size() == 1 && ignored[0].outcome == ScriptedOutcome::Ignored);
    CHECK(ignored[0].rung == kFour && commander.ackRung() == kSix);
}

ULTRA_TEST(withAPolicyTheControllerWishesAndAScriptReplacesItsWish) {
    // A clean burst at 30 dB with every member accepted: the controller climbs one rung.
    const phy::MemberInformation clean = flat(30.0);
    {
        link::RungCommander commander = commanderAt(kFive);
        OfdmWishes wishes(controllerAt(kFive), {});
        CHECK(take(wishes, commander, burstAt(kFive, true, true, clean)).empty());
        CHECK(commander.ackRung() == kSix);
    }
    {
        // The same burst with a script at it: the scripted 4 goes out instead of the climb.
        link::RungCommander commander = commanderAt(kFive);
        OfdmWishes wishes(controllerAt(kFive), {{1, kFour}});
        const auto taken = take(wishes, commander, burstAt(kFive, true, true, clean));
        CHECK(taken.size() == 1 && taken[0].outcome == ScriptedOutcome::Taken);
        CHECK(commander.ackRung() == kFour);
    }
}

ULTRA_TEST(aDescriptorRetiresTheControllersMissedClimbBeforeItWishesAgain) {
    // Rule (b): the climb to 6 is missed; the next descriptor at 5 retires it, and the controller's
    // wish from that burst alone decides what the ACK says: a burst with no valid reading holds.
    link::RungCommander commander = commanderAt(kFive);
    OfdmWishes wishes(controllerAt(kFive), {});
    (void)take(wishes, commander, burstAt(kFive, true, true, flat(30.0)));
    CHECK(commander.ackRung() == kSix);
    (void)take(wishes, commander, burstAt(kFive, true, false));
    CHECK(commander.ackRung() == kNoRung);
}

ULTRA_TEST(slotsPastTheAnnouncedCountAreNotTheChannels) {
    // A descriptor naming 2 frames over 4 reported slots (rx refuses one today; the guard keeps
    // rate's slots within the announced count should it not).
    std::vector<rx::RxEvent> events(5);
    events[0].kind = rx::RxEventKind::DescriptorDecoded;
    for (std::size_t m = 0; m < 4; ++m) {
        events[m + 1].kind = m == 0 ? rx::RxEventKind::FrameDecoded : rx::RxEventKind::FrameFailed;
        events[m + 1].member = m;
    }
    const std::vector<bool> refused(5, false);
    const std::vector<rate::OfdmSlot> sent = engine::ofdmSlots(events, refused, std::size_t{2});
    CHECK(sent.size() == 2 && sent[0].accepted && !sent[1].accepted);
    // Without a count (descriptor lost) every reported member is weighed.
    CHECK(engine::ofdmSlots(events, refused, std::nullopt).size() == 4);
    // A member wire refused is not accepted.
    const std::vector<bool> wire_refused{false, true, false, false, false};
    CHECK(!engine::ofdmSlots(events, wire_refused, std::size_t{2})[0].accepted);
}

ULTRA_TEST(aDescriptorAloneRetiresAndCountsButIsNotWeighed) {
    // The climb to 6 is out; a burst that closed on its descriptor at 5 alone retires it, reports
    // the scripted wish retired, and counts as settled, so the next script fires on schedule.
    link::RungCommander commander = commanderAt(kFive);
    OfdmWishes wishes(controllerAt(kFive), {{1, kSix}, {3, kFour}});
    (void)take(wishes, commander, burstAt(kFive, true, true, flat(30.0)));
    CHECK(commander.ackRung() == kSix);
    const auto retired = wishes.descriptorOnly(commander, kFive);
    CHECK(retired.size() == 1 && retired[0].outcome == ScriptedOutcome::Retired);
    CHECK(commander.ackRung() == kNoRung && wishes.settledBursts() == 2);
    const auto taken = take(wishes, commander, burstAt(kFive, true, true, flat(30.0)));
    CHECK(taken.size() == 1 && taken[0].rung == kFour &&
          taken[0].outcome == ScriptedOutcome::Taken);
}

namespace {

constexpr RungCode kSeven{7};
// The call's keys: the callee's callsign key, arbitrary here (the test seals both ends itself).
constexpr session::CallKeys kKeys{0x5EA1ED01U, 0x5EA1ED01U};

session::DataSetup answererAt(RungCode rung) {
    return {.role = session::CallRole::Answerer,
            .peer = wire::StationHash{0x1234},
            .seq = 77,
            .generation = 1,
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
    const auto frames = static_cast<std::uint8_t>(engine::dataWindow(rung));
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
    event.last = slot + 1 == engine::dataWindow(rung);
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
    for (std::size_t i = 0; i < engine::dataWindow(kSix); ++i)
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
    const rate::OfdmReducer* reducer =
        engine::DataReducers::shared().reducerFor(engine::kDataOfdmGeometry);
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
        for (std::size_t i = 0; i < engine::dataWindow(rung); ++i) {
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
