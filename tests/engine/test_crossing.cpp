// The crossing down on the air (rate.md, The crossing and the connect pick; link.md): an OFDM
// sender whose answers are lost steps down across to rung 3, a robust burst under the flipped
// chirp order, and the receiver, which keeps the waveforms apart by that order, hears it, follows
// it onto the robust side and answers it in rung 3's ACK shape. Two flips bring the order back:
// with rung 3 never heard, rung 2 comes under rung 4's order, and the receiver lists it there too
// (rx reads such a burst as its robust shape once the OFDM read finds no descriptor).

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/call_fixture.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_sender.hpp"
#include "engine/ofdm_wishes.hpp"
#include "engine/scripted_outcome.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/ack_word.hpp"
#include "wire/info_block.hpp"

using namespace ultra;
using namespace call_fixture;

namespace {

constexpr RungCode kRung2{2};
constexpr RungCode kRung3{3};
constexpr RungCode kRung4{4};

// A robust burst of `job` as rx reports it: every member but `lost` decoded at its rung's shape
// under the job's chirp order, the last closing the burst.
std::vector<rx::RxEvent> heardRobustBurst(const tx::TxJob& job, SampleTime start,
                                          std::optional<std::size_t> lost = std::nullopt) {
    std::vector<rx::RxEvent> events;
    const Rung& rung = *rungOfCode(job.rung);
    const fec::CodeSpec code = rx::robustDataShape(rung).code;
    const std::uint32_t key = wire::dataKey(wire::callPairKey(kA, kB, kKeys.callee), kSeq);
    for (std::size_t k = 0; k < job.frames.size(); ++k) {
        rx::RxEvent member{};
        member.kind = rx::RxEventKind::FrameDecoded;
        member.modulation = rung.modulation;
        member.code = code;
        member.evidence.start = start;
        member.evidence.chirp_order = job.order;
        member.member = k;
        member.last = k + 1 == job.frames.size();
        if (lost == k) {
            member.kind = rx::RxEventKind::FrameFailed;
            events.push_back(std::move(member));
            continue;
        }
        if (const std::optional<std::vector<std::uint8_t>> block =
                decodeBlock(job.frames[k], code, key))
            member.info = *block;
        CHECK(!member.info.empty());
        events.push_back(std::move(member));
    }
    return events;
}

// An ACK as rx reports it, decoded, sealed under the call's ACK key.
rx::AckEvent heardAck(const engine::AckJob& ack, SampleTime sync_start) {
    const auto block = wire::sealAck(ack.word, ack.key);
    rx::AckEvent event{};
    event.decoded = true;
    event.info.assign(block.begin(), block.end());
    event.start = sync_start;
    return event;
}

// The sender's next burst, sent at `at` and its answer lost.
tx::TxJob sendUnanswered(engine::DataSender& sender, SampleTime at) {
    const std::optional<tx::TxJob> job = sender.nextJob(0);
    CHECK(job.has_value());
    (void)sender.sent(at, 0, 0.0);
    CHECK(!sender.answered(rx::AckEvent{}, 0));
    return job.value_or(tx::TxJob{});
}

}  // namespace

ULTRA_TEST(anOfdmSendersStepDownAcrossIsHeard) {
    engine::DataSender sender(setupAt(session::DataRole::Sender, kRung4), kA, streamOf(4000));
    engine::DataReceiver receiver(setupAt(session::DataRole::Receiver, kRung4), kB);
    // Two bursts at rung 4 whose answers are lost.
    for (int n = 0; n < link::kUnheardTurnsToStepDown; ++n) {
        const std::optional<tx::TxJob> job = sender.nextJob(0);
        CHECK(job && job->rung == kRung4 && job->order == sync::ChirpOrder::UpDown);
        (void)sender.sent(SampleTime{1000000} * (n + 1), 0, 0.0);
        CHECK(!sender.answered(rx::AckEvent{}, 0));
    }
    const std::optional<tx::TxJob> job = sender.nextJob(0);
    CHECK(job && job->rung == kRung3 && job->shape == tx::TxShape::RobustBurst &&
          job->order == sync::ChirpOrder::DownUp);
    if (!job) return;
    // The receiver on rung 4 expects the OFDM burst at the sender's order and rung 3 at the
    // other: the two waveforms never share an order.
    const rx::Expectation expected = receiver.expectation();
    CHECK(expected.ofdm_burst && expected.ofdm_burst->order == sync::ChirpOrder::UpDown);
    CHECK(expected.down_up_burst && expected.down_up_burst->member.code ==
                                        engine::burstExpectation(Band::Wide, kRung3).member.code);
    std::optional<engine::AckJob> ack;
    std::size_t covered = 0;
    for (const rx::RxEvent& event : heardRobustBurst(*job, 5000000)) {
        const engine::DataOutcome outcome = receiver.event(event, 0);
        covered += outcome.covered.size();
        if (outcome.ack) ack = outcome.ack;
    }
    CHECK(covered > 0);
    CHECK(ack && ack->shape && ack->shape->code == tx::ackShapeFor(Band::Wide, kRung3).code);
    // Followed onto the robust side: rung 3 under its order.
    const rx::Expectation after = receiver.expectation();
    CHECK(after.down_up_burst && after.down_up_burst->member.code ==
                                     engine::burstExpectation(Band::Wide, kRung3).member.code);
}

// Both rung-3 turns lost whole, chirps too, then rung 2 under UpDown while the receiver last
// identified rung 4 there. It is listed with the OFDM burst, read, delivered and answered once in
// rung 2's ACK shape, and the sender obeys that answer: no fall of its own. Again with its first
// member lost in a fade: a later member proves rung 2. The events are rx's once it reads both
// hypotheses under an anchor whose descriptor is lost; until then rx reports that burst as a lost
// OFDM one, and the step to rung 1 recovers the call.
namespace {

void stepDownPastUnheardRung3(std::optional<std::size_t> lost) {
    engine::DataSender sender(setupAt(session::DataRole::Sender, kRung4), kA, streamOf(4000));
    engine::DataReceiver receiver(setupAt(session::DataRole::Receiver, kRung4), kB);
    SampleTime at = 0;
    for (const RungCode rung : {kRung4, kRung4, kRung3, kRung3}) {
        at += 1000000;
        const tx::TxJob unanswered = sendUnanswered(sender, at);
        CHECK(unanswered.rung == rung);
    }
    const std::optional<tx::TxJob> job = sender.nextJob(0);
    CHECK(job && job->rung == kRung2 && job->order == sync::ChirpOrder::UpDown);
    if (!job) return;
    const rx::Expectation expected = receiver.expectation();
    CHECK(expected.ofdm_burst && expected.ofdm_burst->settled_rung == kRung4 &&
          expected.ofdm_burst->order == sync::ChirpOrder::UpDown);
    CHECK(expected.burst &&
          expected.burst->member.code == engine::burstExpectation(Band::Wide, kRung2).member.code);
    bool listed = false;
    for (const rx::BurstExpectation& other : expected.other_bursts)
        listed =
            listed || other.member.code == engine::burstExpectation(Band::Wide, kRung2).member.code;
    CHECK(listed);
    at += 1000000;
    (void)sender.sent(at, 0, 0.0);
    std::size_t acks = 0;
    std::size_t covered = 0;
    std::optional<engine::AckJob> ack;
    for (const rx::RxEvent& event : heardRobustBurst(*job, at, lost)) {
        const engine::DataOutcome outcome = receiver.event(event, 0);
        covered += outcome.covered.size();
        if (outcome.ack) {
            ++acks;
            ack = outcome.ack;
        }
    }
    // Its first member lost, the others name their epoch's start: held past the hole, not delivered
    // until its resend (link.md, The receiver adopts a re-cut).
    CHECK(acks == 1 && (lost ? covered == 0 : covered > 0));
    CHECK(ack && ack->shape && ack->shape->code == tx::ackShapeFor(Band::Wide, kRung2).code);
    if (!ack) return;
    CHECK(sender.answered(heardAck(*ack, at + 10000), 0));
    const std::optional<tx::TxJob> next = sender.nextJob(0);
    CHECK(next && next->rung == ack->word.rung);
}

}  // namespace

ULTRA_TEST(aStepDownPastAnUnheardRung3IsHeardAtRung2) {
    stepDownPastUnheardRung3(std::nullopt);
    stepDownPastUnheardRung3(0);
}

// A station that commands nothing (a study's hold arm) still steps down on its lost answers, and
// its peer follows; the robust side's controller must not then command the climb back on a strong
// rung-3 burst. With commands, the same bursts request rung 4.
namespace {

// A strong rung-3 burst would command rung 4 unless the receiver is waiting to retry.
std::optional<engine::AckJob> strongRung3(engine::DataReceiver& receiver, const tx::TxJob& job,
                                          SampleTime at) {
    std::optional<engine::AckJob> ack;
    for (rx::RxEvent& event : heardRobustBurst(job, at)) {
        event.evidence.bit_information = 0.95;
        event.evidence.carrier_snr_db = 16.34;
        const engine::DataOutcome outcome = receiver.event(event, 0);
        if (outcome.ack) ack = outcome.ack;
    }
    return ack;
}

// The rungs the receiver's ACKs command over strong rung-3 bursts after two lost answers: two held
// (the sender hears the first answer), the first only with commands.
std::vector<RungCode> commandedAfterStepDown(bool commands) {
    engine::DataSender sender(setupAt(session::DataRole::Sender, kRung4), kA, streamOf(4000));
    engine::DataReceiver receiver(setupAt(session::DataRole::Receiver, kRung4), kB, nullptr,
                                  {.commands = commands, .policy = std::nullopt, .scripted = {}});
    SampleTime at = 0;
    for (int n = 0; n < link::kUnheardTurnsToStepDown; ++n) {
        at += 1000000;
        (void)sendUnanswered(sender, at);
    }
    std::vector<RungCode> commanded;
    for (int burst = 0; burst < (commands ? 1 : 2); ++burst) {
        const std::optional<tx::TxJob> job = sender.nextJob(0);
        CHECK(job && job->rung == kRung3);
        if (!job) break;
        at += 1000000;
        (void)sender.sent(at, 0, 0.0);
        const auto ack = strongRung3(receiver, *job, at);
        CHECK(ack.has_value());
        if (!ack) break;
        commanded.push_back(ack->word.rung);
        CHECK(sender.answered(heardAck(*ack, at + 10000), 0));
    }
    return commanded;
}

}  // namespace

ULTRA_TEST(aStationThatCommandsNothingNeverCommandsTheClimbBack) {
    const std::vector<RungCode> held{kNoRung, kNoRung};
    const std::vector<RungCode> climbing{kRung4};
    CHECK(commandedAfterStepDown(false) == held);
    CHECK(commandedAfterStepDown(true) == climbing);
}

// A scripted wish taken on the OFDM side whose ACK is lost, the sender then stepping down on its
// own: the robust burst that proves rung 3 ends the script (Retired, link dropped it), commands
// nothing, and the next burst ends nothing again.
namespace {

// An OFDM burst at `rung` whose descriptor decoded and whose every member failed.
std::vector<rx::RxEvent> heardOfdmBurstFailed(RungCode rung, SampleTime start) {
    const Rung& shape = *rungOfCode(rung);
    const std::size_t frames = engine::dataWindow(Band::Wide, rung);
    rx::RxEvent descriptor{};
    descriptor.kind = rx::RxEventKind::DescriptorDecoded;
    descriptor.evidence.start = start;
    descriptor.evidence.clock_ratio = 1.0;
    descriptor.descriptor =
        wire::Descriptor{static_cast<std::uint8_t>(frames),
                         static_cast<std::uint8_t>(rx::ofdmDataCode(shape).air_bits / 648),
                         rung,
                         true,
                         0,
                         0};
    std::vector<rx::RxEvent> events{descriptor};
    for (std::size_t k = 0; k < frames; ++k) {
        rx::RxEvent member{};
        member.kind = rx::RxEventKind::FrameFailed;
        member.evidence.start = start;
        member.evidence.clock_ratio = 1.0;
        member.member = k;
        member.last = k + 1 == frames;
        member.modulation = shape.modulation;
        member.code = rx::ofdmDataCode(shape);
        events.push_back(member);
    }
    return events;
}

// The scripted events and the ACK of one burst's events.
struct Closed {
    std::vector<engine::ScriptedEvent> scripted;
    std::optional<engine::AckJob> ack;
};

Closed closeBurst(engine::DataReceiver& receiver, const std::vector<rx::RxEvent>& events) {
    Closed closed;
    for (const rx::RxEvent& event : events) {
        engine::DataOutcome outcome = receiver.event(event, 0);
        closed.scripted.insert(closed.scripted.end(), outcome.scripted.begin(),
                               outcome.scripted.end());
        if (outcome.ack) closed.ack = outcome.ack;
    }
    return closed;
}

}  // namespace

// Only the flipped chirp survives at rung 4. The commander's request changes, but no rung
// settled. Probation brings the sender back. The return must spend the first retry wait.
ULTRA_TEST(aCrossingHeardOnlyByItsChirpWaitsBeforeRetrying) {
    engine::DataSender sender(setupAt(session::DataRole::Sender, kRung3), kA, streamOf(4000));
    engine::DataReceiver receiver(setupAt(session::DataRole::Receiver, kRung3), kB, nullptr,
                                  {.commands = true, .policy = std::nullopt, .scripted = {}});
    SampleTime at = 0;
    const auto answer = [&]() -> std::optional<RungCode> {
        const auto job = sender.nextJob(0);
        if (!job || job->rung != kRung3 || job->order != sync::ChirpOrder::UpDown)
            return std::nullopt;
        at += 1000000;
        (void)sender.sent(at, 0, 0.0);
        const auto ack = strongRung3(receiver, *job, at);
        if (!ack || !sender.answered(heardAck(*ack, at + 10000), 0)) return std::nullopt;
        return ack->word.rung;
    };
    const auto command = answer();
    CHECK(command == kRung4);
    if (command != kRung4) return;
    for (int n = 0; n < link::kUnheardTurnsToStepDown; ++n) {
        at += 1000000;
        const auto crossed = sendUnanswered(sender, at);
        CHECK(crossed.rung == kRung4 && crossed.order == sync::ChirpOrder::DownUp);
        auto lost = heardOfdmBurstFailed(kRung4, at);
        lost.front().kind = rx::RxEventKind::DescriptorLost;
        lost.front().descriptor.reset();
        for (auto& event : lost)
            event.evidence.chirp_order = crossed.order;
        CHECK(!closeBurst(receiver, lost).ack);
    }
    const auto on_return = answer();
    CHECK(on_return == kNoRung);
    if (on_return == kNoRung) CHECK(answer() == kRung4);
}

ULTRA_TEST(aScriptLinkDroppedOnTheSendersOwnStepDownIsRetired) {
    engine::DataSender sender(setupAt(session::DataRole::Sender, kRung4), kA, streamOf(4000));
    engine::DataReceiver receiver(
        setupAt(session::DataRole::Receiver, kRung4), kB, nullptr,
        {.commands = false, .policy = std::nullopt, .scripted = {{2, kRung5}}});
    SampleTime at = 0;
    std::vector<engine::ScriptedEvent> scripted;
    for (int n = 0; n < link::kUnheardTurnsToStepDown; ++n) {
        at += 1000000;
        (void)sendUnanswered(sender, at);
        const Closed closed = closeBurst(receiver, heardOfdmBurstFailed(kRung4, at));
        scripted.insert(scripted.end(), closed.scripted.begin(), closed.scripted.end());
    }
    CHECK(scripted.size() == 1 && scripted[0].outcome == engine::ScriptedOutcome::Taken &&
          scripted[0].rung == kRung5);
    for (int burst = 0; burst < 2; ++burst) {
        const std::optional<tx::TxJob> job = sender.nextJob(0);
        CHECK(job && job->rung == kRung3);
        if (!job) return;
        at += 1000000;
        (void)sender.sent(at, 0, 0.0);
        const Closed closed = closeBurst(receiver, heardRobustBurst(*job, at));
        CHECK(closed.ack && closed.ack->word.rung == kNoRung);
        if (!closed.ack) return;
        if (burst == 0) {
            CHECK(closed.scripted.size() == 1 &&
                  closed.scripted[0].outcome == engine::ScriptedOutcome::Retired &&
                  closed.scripted[0].rung == kRung5 && closed.scripted[0].settled_burst == 2);
        } else {
            CHECK(closed.scripted.empty());
        }
        CHECK(sender.answered(heardAck(*closed.ack, at + 10000), 0));
    }
}
