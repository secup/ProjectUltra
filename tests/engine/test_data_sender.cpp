// The caller's side of a transfer (engine::DataSender): bursts as the receiver decodes them, the
// ACK window in rx's stream, and which outcomes answer a burst.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <type_traits>
#include <vector>

#include "base/bits.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_sender.hpp"
#include "fec/codec.hpp"
#include "fec/llr.hpp"
#include "link/arq.hpp"
#include "rx/data_shape.hpp"
#include "tx/ack_tx.hpp"
#include "wire/ack_word.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"

using namespace ultra;

namespace {

constexpr wire::StationHash kA{0x1234};
constexpr wire::StationHash kB{0x5678};
constexpr std::uint16_t kSeq = 77;
// The call's keys: the callee's callsign key, arbitrary here (the test seals both ends itself).
constexpr session::CallKeys kKeys{0x5EA1ED01U, 0x5EA1ED01U};
constexpr SampleTime kFreeAt = 600000;

session::DataSetup callerSetup() {
    return session::DataSetup{.role = session::CallRole::Caller,
                              .peer = kB,
                              .seq = kSeq,
                              .generation = 1,
                              .first_rung = session::kFirstDataRung,
                              .deaf_after = 4800,
                              .peer_deaf_after = 9600,
                              .peer_free_at = kFreeAt,
                              .peer_frame_start = 100000,
                              .keys = kKeys};
}

std::vector<std::uint8_t> fileOf(std::size_t bytes) {
    std::vector<std::uint8_t> file(bytes);
    for (std::size_t i = 0; i < bytes; ++i)
        file[i] = static_cast<std::uint8_t>(i * 7 + 3);
    return file;
}

// The frame as a receiver holding `key` decodes it: its content, or nothing.
std::optional<std::vector<std::uint8_t>> decodeFrame(const tx::TxFrame& frame, std::uint32_t key) {
    const fec::CodeSpec code = rx::robustDataShape(*rungOfCode(RungCode{1})).code;
    if (frame.air_bits != code.air_bits) return std::nullopt;
    std::vector<fec::Llr> llrs(frame.air_bits);
    for (std::size_t i = 0; i < frame.air_bits; ++i)
        llrs[i] = bitOf(frame.air, i) != 0 ? -8.0F : 8.0F;
    std::vector<std::uint8_t> block(code.info_bits / 8);
    const fec::DecodeOutcome outcome =
        fec::Codec(code).decode(llrs, fec::InfoCheck{&wire::infoBlockAccepts, &key}, block);
    if (outcome.stop != fec::DecodeStop::Accepted) return std::nullopt;
    std::vector<std::uint8_t> content(wire::contentBytes(block.size()));
    wire::openInfoBlock(block, content);
    return content;
}

// B's ACK of what it holds, as rx would report it decoded, its sync at `sync_start`.
rx::AckEvent ackEventOf(const wire::AckWord& word, SampleTime sync_start) {
    const std::array<std::uint8_t, wire::kAckBlockBytes> block =
        wire::sealAck(word, wire::ackKey(wire::callPairKey(kB, kA, kKeys.callee), kSeq));
    rx::AckEvent event{};
    event.decoded = true;
    event.info.assign(block.begin(), block.end());
    event.start = sync_start;
    return event;
}

// SenderTurns holds a reference into the sender: it is built in place, never moved.
static_assert(!std::is_move_constructible_v<engine::DataSender> &&
              !std::is_move_assignable_v<engine::DataSender>);

}  // namespace

ULTRA_TEST(aBurstIsTheCallsDataSealedAtItsRung) {
    const std::vector<std::uint8_t> file = fileOf(120);
    engine::DataSender sender(callerSetup(), kA, file);
    const std::optional<tx::TxJob> job = sender.nextJob(0);
    CHECK(job.has_value());
    if (!job) return;
    // Rung 1, W 1: one frame at offset 0, the stream's first 50 bytes (the 8-byte header, then
    // the file).
    CHECK(job->shape == tx::TxShape::RobustBurst && job->order == sync::ChirpOrder::UpDown);
    CHECK(job->not_before == kFreeAt && job->frames.size() == 1);
    CHECK(!decodeFrame(job->frames[0], wire::callPairKey(kA, kB, kKeys.callee)));  // control key
    const std::optional<std::vector<std::uint8_t>> content =
        decodeFrame(job->frames[0], wire::dataKey(wire::callPairKey(kA, kB, kKeys.callee), kSeq));
    CHECK(content.has_value());
    if (!content) return;
    const std::optional<wire::DataFrame> frame = wire::parseData(*content);
    CHECK(frame.has_value() && frame->header.seq == 0 && frame->header.offset == 0 &&
          frame->payload.size() == 50);
    if (!frame) return;
    CHECK(frame->payload[8] == file[0] && frame->payload[49] == file[41]);
    CHECK(!sender.nextJob(0));  // its answer is awaited
}

ULTRA_TEST(theAckWindowIsWhereRxFindsTheSync) {
    engine::DataSender sender(callerSetup(), kA, fileOf(10));
    (void)sender.nextJob(0);
    constexpr SampleTime kEnd = 1200000;
    constexpr SampleTime kLatency = 300;
    const rx::AckWindow window = sender.sent(kEnd, kLatency, 7.5);
    // link bounds the ACK audio's start; its sync follows peak control's lead-in; rx's stream is
    // the input latency later than the air.
    const SampleTime earliest = kEnd + 4800;
    CHECK(window.from == earliest + static_cast<SampleTime>(tx::kAckLeadSamples) + kLatency);
    CHECK(window.to - window.from == 2 * wire::kReplyGuard + wire::kMaxAnswerLateness);
    CHECK(window.cfo_hz == 7.5);
    const std::array<std::uint8_t, wire::kAckBlockBytes> ours =
        wire::sealAck(wire::AckWord{.type = wire::AckType::Ack,
                                    .group = 1,
                                    .frame_mask = 0,
                                    .rung = kNoRung,
                                    .drive = wire::DriveAdvice::Hold,
                                    .move_epoch = 0},
                      wire::ackKey(wire::callPairKey(kB, kA, kKeys.callee), kSeq));
    CHECK(window.accepts(ours, tx::ackShapeFor(kNoRung).code));
    const std::array<std::uint8_t, wire::kAckBlockBytes> reversed =
        wire::sealAck(wire::AckWord{.type = wire::AckType::Ack,
                                    .group = 1,
                                    .frame_mask = 0,
                                    .rung = kNoRung,
                                    .drive = wire::DriveAdvice::Hold,
                                    .move_epoch = 0},
                      wire::ackKey(wire::callPairKey(kA, kB, kKeys.callee), kSeq));
    CHECK(
        !window.accepts(reversed, tx::ackShapeFor(kNoRung).code));  // an ACK in the other direction
}

ULTRA_TEST(onlyAnAckThatAnswersTheBurstIsEvidence) {
    engine::DataSender sender(callerSetup(), kA, fileOf(120));  // 3 frames
    link::ArqReceiver receiver;
    std::optional<tx::TxJob> job = sender.nextJob(0);
    (void)sender.sent(1200000, 0, 0.0);
    // Undecoded: a miss.
    CHECK(!sender.answered(rx::AckEvent{}, 0));
    job = sender.nextJob(0);
    CHECK(job.has_value());
    (void)sender.sent(2400000, 0, 0.0);
    // A word commanding an OFDM rung: the robust call cannot obey it, so it answers nothing.
    receiver.receive(0, {.offset = 0, .bytes = std::vector<std::uint8_t>(50)});
    CHECK(!sender.answered(ackEventOf(receiver.ack(RungCode{5}, wire::DriveAdvice::Hold), 2410000),
                           0));
    CHECK(sender.base() == 0);
    job = sender.nextJob(0);
    (void)sender.sent(3600000, 0, 0.0);
    CHECK(sender.answered(ackEventOf(receiver.ack(kNoRung, wire::DriveAdvice::Hold), 3610000), 0));
    CHECK(sender.base() == 1);
    // The next burst waits for B to hear again after that ACK.
    job = sender.nextJob(0);
    CHECK(job.has_value());
    if (!job) return;
    CHECK(job->not_before ==
          3610000 + tx::ackShapeFor(kNoRung).sync_to_end + 9600 + wire::kReplyGuard);
}
