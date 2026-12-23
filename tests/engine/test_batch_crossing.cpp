// A batch of two items whose answers are lost at rung 4, sent again across the crossing
// (docs/design/link.md, Rung changes and crossings).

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
#include "engine/data_sender.hpp"
#include "engine/receiver_events.hpp"
#include "engine/station_pair.hpp"
#include "link/callsign_item.hpp"
#include "link/file_stream.hpp"
#include "link/item_metadata.hpp"
#include "link/queued_content.hpp"
#include "link/turns.hpp"
#include "rx/ack_receiver.hpp"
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
using namespace ultra::receiver_events;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kFour{4};

// The batch's bursts, in order: rung 4's one member twice, its answers lost, then the re-cut at
// rung 3, first without its origin (seq 1), then that frame again.
enum class Hearing : std::uint8_t { Across, NoOrigin, Origin };

constexpr RungCode rungOf(Hearing hearing) {
    return hearing == Hearing::Across ? kFour : RungCode{3};
}

// What each burst's answer claims, and what it settles at the sender.
void checkBatchAnswer(engine::DataSender& sender, const engine::DataOutcome& result,
                      const rx::AckWindow& window, Hearing hearing) {
    const RungCode rung = rungOf(hearing);
    CHECK(result.settled && result.settled->read_rung == rung && result.settled->decoded > 0);
    if (hearing == Hearing::NoOrigin) CHECK(result.settled && result.settled->failed > 0);
    if (!result.ack) return;
    const auto& ack = *result.ack;
    CHECK(ack.word.type == wire::AckType::Ack && ack.word.move_epoch == (rung == kFour ? 0 : 1));
    CHECK(ack.word.group == (hearing == Hearing::Origin ? 3 : 1));
    CHECK(ack.word.frame_mask == (hearing == Hearing::NoOrigin ? 2 : 0));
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
    const bool done = hearing == Hearing::Origin;
    CHECK(sender.done() == done && !sender.failed());
    CHECK(std::ranges::equal(sender.newlyReceived(),
                             done ? std::vector{46U, 66U} : std::vector<std::uint32_t>{}));
    if (done) CHECK(!sender.readyAt() && !sender.nextJob(0));
}

// The events of one burst's members, all failed.
std::vector<rx::RxEvent> membersOf(const tx::TxJob& job, SampleTime start, Hearing hearing) {
    if (hearing != Hearing::Across) return flippedRobustFailed(start);
    std::vector<rx::RxEvent> members;
    members.reserve(job.frames.size());
    for (std::size_t i = 0; i < job.frames.size(); ++i)
        members.push_back(failedMember(kFour, start, i));
    return members;
}

// Rung 4's descriptor, as the sender rendered it.
rx::RxEvent headOf(const tx::TxJob& job, wire::StationHash caller, SampleTime start) {
    auto head = descriptorAt(kFour, start, false);
    CHECK(head.descriptor.has_value());
    if (!head.descriptor) return head;
    head.descriptor->frames = static_cast<std::uint8_t>(job.frames.size());
    const wire::ControlFrame frame{0, caller, call_fixture::kB, *head.descriptor};
    CHECK(job.descriptor_air == tx::ofdmDescriptorAir(frame));
    return head;
}

// The one R4 member carries both items. On the local step down every copy of the R3 origin is lost
// once: the second piece proves the rung and names the epoch.
void hearBatch(engine::DataSender& sender, engine::DataReceiver& receiver,
               const session::DataSetup& answer, Hearing hearing) {
    const RungCode rung = rungOf(hearing);
    const auto job = sender.nextJob(0);
    CHECK(job && job->rung == rung && job->anchored);
    if (!job || job->rung != rung) return;
    const auto& burst = sender.lastBurst();
    const bool across = hearing == Hearing::Across;
    CHECK(burst.epoch == (across ? 0 : 1));
    CHECK(job->order == (across ? sync::ChirpOrder::UpDown : sync::ChirpOrder::DownUp));
    const auto start = job->not_before + burst.chirp_lead;
    if (across) CHECK(!receiver.event(headOf(*job, answer.peer, start), 0).ack);
    auto members = membersOf(*job, start, hearing);
    const auto slots = job->frames.size();
    CHECK(slots == members.size() && slots == burst.slots.size());
    if (slots != members.size() || slots != burst.slots.size()) return;
    const auto key = wire::dataKey(
        wire::callPairKey(answer.peer, call_fixture::kB, answer.keys.callee), answer.seq);
    const auto window =
        sender.sent(start + engine::chirpToEndSamples(job->band, rung, slots), 0, 0.0);
    for (std::size_t i = 0; i < slots; ++i) {
        const std::uint32_t seq = burst.slots[i].seq;
        const std::uint32_t only = across ? 0 : 1;
        CHECK(hearing == Hearing::NoOrigin ? seq == 1 || seq == 2 : seq == only);
        auto& member = members[i];
        member.last = i + 1 == slots;
        const bool heard = hearing != Hearing::NoOrigin || seq != 1;
        if (heard) {
            const auto block = call_fixture::decodeBlock(job->frames[i], member.code, key);
            CHECK(block.has_value());
            if (!block) return;
            member.kind = rx::RxEventKind::FrameDecoded;
            member.info = *block;
        }
        const auto result = receiver.event(member, 0);
        CHECK(result.ack.has_value() == member.last);
        CHECK(result.evidence == heard);
        if (hearing == Hearing::NoOrigin) CHECK(result.covered.empty());
        if (member.last) checkBatchAnswer(sender, result, window, hearing);
    }
}

}  // namespace

// Both items stand complete from epoch 0, their answers lost. The re-cut is answered in its own
// epoch, whose origin is still owed: the sender repeats that one frame, the call ends, and nothing
// comes twice at either station.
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
    engine::DataReceiver receiver(setup, call_fixture::kB, nullptr,
                                  {.commands = false, .policy = std::nullopt, .scripted = {}});
    auto caller = setup;
    caller.role = session::CallRole::Caller;
    caller.peer = call_fixture::kB;
    std::swap(caller.deaf_after, caller.peer_deaf_after);
    engine::DataSender sender(caller, setup.peer, batch.stream, link::kChirplessFloorDb, prefix);
    sender.trackItems(batch.ends);
    hearBatch(sender, receiver, setup, Hearing::Across);
    CHECK(receiver.caller() == name);
    const auto items = receiver.finishBurst();
    CHECK(items.size() == 2);
    if (items.size() != 2) return;
    CHECK(items[0].metadata.type == link::ContentType::Message && items[0].metadata.name.empty());
    CHECK(items[0].bytes == message && items[0].end == 46);
    CHECK(items[1].metadata.type == link::ContentType::File && items[1].metadata.name == "a");
    CHECK(items[1].bytes == file && items[1].end == setup.payload_bytes);
    CHECK(!sender.answered(rx::AckEvent{}, 0));
    hearBatch(sender, receiver, setup, Hearing::Across);
    CHECK(receiver.finishBurst().empty());
    CHECK(!sender.answered(rx::AckEvent{}, 0));
    for (const Hearing hearing : {Hearing::NoOrigin, Hearing::Origin}) {
        hearBatch(sender, receiver, setup, hearing);
        CHECK(receiver.finishBurst().empty());
        CHECK(receiver.status() == link::FileAssembler::Status::Complete);
    }
}
