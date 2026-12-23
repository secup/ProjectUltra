// The OFDM rung command through the DataReceiver (docs/design/engine.md, The OFDM rung command):
// a descriptor alone, a station that commands nothing, and a scripted down step that link takes
// provisionally.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_fixture.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_reducers.hpp"
#include "engine/data_sender.hpp"
#include "engine/ofdm_information.hpp"
#include "engine/ofdm_wishes.hpp"
#include "engine/station_pair.hpp"
#include "link/callsign_item.hpp"
#include "link/file_stream.hpp"
#include "link/item_metadata.hpp"
#include "link/queued_content.hpp"
#include "link/turns.hpp"
#include "rate/ofdm_controller.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/reply_timing.hpp"
#include "wire/station.hpp"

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

// A decoded descriptor with no member after it (defensive: rx closes a burst on its members) still
// settles its rung: the receiver expects the next burst there, answers nothing, and a scripted wish
// back to the rung left is a command.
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

// A station that commands nothing (receiver_commands off) with a policy and a reducer still carries
// its script, and only its script: the OFDM controller stays off, so the next, unscripted, burst's
// ACK names no rung. With commands on, the same burst's ACK carries the controller's wish (down, on
// a weak channel).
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

// A scripted down step (5 to 4) taken, then a burst under the flipped chirp order with nothing
// decoded. link takes the step provisionally and clears the ACK word, but a flip back restores the
// command, so the script has not ended yet. A flip back with nothing proven then a descriptor at 4
// carries it, once; a second flipped burst confirms the step and retires it, once.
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

namespace {

void checkBatchAnswer(engine::DataSender& sender, const engine::DataOutcome& result,
                      const rx::AckWindow& window, RungCode rung) {
    CHECK(result.settled && result.settled->read_rung == rung && result.settled->decoded > 0);
    if (rung != kFour) CHECK(result.settled && result.settled->failed > 0);
    if (!result.ack) return;
    const auto& ack = *result.ack;
    CHECK(ack.word.type == wire::AckType::Ack && ack.word.move_epoch == (rung == kFour ? 0 : 1));
    CHECK(ack.word.group == 1 && ack.word.frame_mask == (rung == kFour ? 0 : 2));
    CHECK(ack.shape && ack.shape->code == window.code);
    CHECK(tx::ackSyncOfAudioStart(ack.not_before) == window.from + wire::kReplyGuard);
    const auto block = wire::sealAck(ack.word, ack.key);
    CHECK(window.accepts(block, window.code));
    if (rung == kFour) return;  // both OFDM replies are lost
    rx::AckEvent event{};
    event.decoded = true;
    event.info.assign(block.begin(), block.end());
    event.start = tx::ackSyncOfAudioStart(ack.not_before);
    CHECK(sender.answered(event, 0));
    CHECK(sender.newlyReceived().empty() && !sender.done() && !sender.failed());
}

// The one R4 member carries both items. On the local step down, lose every copy of
// the R3 origin (seq 1). The second piece proves the rung and the epoch.
void hearBatch(engine::DataSender& sender, engine::DataReceiver& receiver,
               const session::DataSetup& answer, RungCode rung) {
    const auto job = sender.nextJob(0);
    CHECK(job && job->rung == rung && job->anchored);
    if (!job || job->rung != rung) return;
    const auto& burst = sender.lastBurst();
    const auto start = job->not_before + burst.chirp_lead;
    const auto slots = job->frames.size();
    const auto pair = wire::callPairKey(answer.peer, call_fixture::kB, answer.keys.callee);
    const auto key = wire::dataKey(pair, answer.seq);
    std::vector<rx::RxEvent> members;
    if (rung == kFour) {
        CHECK(burst.epoch == 0 && job->order == sync::ChirpOrder::UpDown);
        auto head = descriptorAt(kFour, start, false);
        CHECK(head.descriptor.has_value());
        if (!head.descriptor) return;
        head.descriptor->frames = static_cast<std::uint8_t>(slots);
        const wire::ControlFrame frame{0, answer.peer, call_fixture::kB, *head.descriptor};
        CHECK(job->descriptor_air == tx::ofdmDescriptorAir(frame));
        CHECK(!receiver.event(head, 0).ack);
        for (std::size_t i = 0; i < slots; ++i)
            members.push_back(failedMember(kFour, start, i));
    } else {
        CHECK(burst.epoch == 1 && job->order == sync::ChirpOrder::DownUp);
        members = flippedRobustFailed(start);
    }
    CHECK(slots == members.size() && slots == burst.slots.size());
    if (slots != members.size() || slots != burst.slots.size()) return;
    const auto end = start + engine::chirpToEndSamples(job->band, rung, slots);
    const auto window = sender.sent(end, 0, 0.0);
    for (std::size_t i = 0; i < slots; ++i) {
        auto& member = members[i];
        member.last = i + 1 == slots;
        const auto seq = burst.slots[i].seq;
        CHECK(rung == kFour ? seq == 0 : (seq == 1 || seq == 2));
        if (seq != 1) {
            const auto block = call_fixture::decodeBlock(job->frames[i], member.code, key);
            CHECK(block.has_value());
            if (!block) return;
            member.kind = rx::RxEventKind::FrameDecoded;
            member.info = *block;
        }
        const auto result = receiver.event(member, 0);
        CHECK(result.ack.has_value() == member.last);
        if (seq != 1)
            CHECK(result.evidence && result.read && result.read->seq == seq &&
                  result.read->epoch == burst.epoch);
        if (rung != kFour) CHECK(result.covered.empty());
        if (member.last) checkBatchAnswer(sender, result, window, rung);
    }
}

}  // namespace

// Both items stand complete from epoch 0, their answers lost. The re-cut is answered in its own
// epoch, whose origin is still owed: the sender repeats that one frame, and nothing comes twice.
ULTRA_TEST(aCompletedBatchIsAnsweredInTheEpochItsResendNames) {
    const auto name = engine::station_pair::callsignOf("W1AW");
    const auto prefix = link::encodeCallsignItem(name);
    const auto message = call_fixture::fileOf(20);
    const std::vector<std::uint8_t> file{42};
    const auto text = link::encodeItem({}, message);
    const auto named = link::encodeItem({link::ContentType::File, "a"}, file);
    link::ContentQueue queue;
    CHECK(text && named);
    if (!text || !named) return;
    CHECK(queue.push(*text) && queue.push(*named));
    const auto batch = queue.take();
    auto setup = answererAt(kFour);
    setup.peer = wire::hashCallsign(name);
    setup.callsign_item = true;
    setup.payload_bytes = wire::announcedPayloadBytes(batch.stream.bytes.size() + prefix.size());
    // 18 bytes of callsign, 8 + 20 of message, 11 of metadata and 8 + 1 of file.
    CHECK(setup.payload_bytes == 66);
    if (setup.payload_bytes != 66) return;
    engine::DataReceiver receiver(setup, call_fixture::kB);
    auto caller = setup;
    caller.role = session::CallRole::Caller;
    caller.peer = call_fixture::kB;
    std::swap(caller.deaf_after, caller.peer_deaf_after);
    engine::DataSender sender(caller, setup.peer, batch.stream, link::kChirplessFloorDb, prefix);
    sender.trackItems(batch.ends);
    hearBatch(sender, receiver, setup, kFour);
    CHECK(receiver.caller() == name);
    const auto items = receiver.finishBurst();
    CHECK(items.size() == 2);
    if (items.size() != 2) return;
    CHECK(items[0].metadata.type == link::ContentType::Message && items[0].metadata.name.empty());
    CHECK(items[0].bytes == message && items[0].end == 46);
    CHECK(items[1].metadata.type == link::ContentType::File && items[1].metadata.name == "a");
    CHECK(items[1].bytes == file && items[1].end == setup.payload_bytes);
    CHECK(!sender.answered(rx::AckEvent{}, 0));
    hearBatch(sender, receiver, setup, kFour);
    CHECK(receiver.finishBurst().empty());
    CHECK(!sender.answered(rx::AckEvent{}, 0));
    hearBatch(sender, receiver, setup, RungCode{3});
    CHECK(receiver.finishBurst().empty());
    CHECK(receiver.status() == link::FileAssembler::Status::Complete);
    CHECK(sender.nextJob(0).has_value());
    CHECK(std::ranges::all_of(sender.lastBurst().slots, [](const auto& s) { return s.seq == 1; }));
}
