// The caller's side of a transfer (engine::DataSender): bursts as the receiver decodes them, the
// ACK window in rx's stream, and which outcomes answer a burst.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <type_traits>
#include <vector>

#include "base/band.hpp"
#include "base/bits.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_sender.hpp"
#include "fec/codec.hpp"
#include "fec/llr.hpp"
#include "link/arq.hpp"
#include "link/callsign_item.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "link/item_header.hpp"
#include "link/stream_piece.hpp"
#include "link/turns.hpp"
#include "rx/data_shape.hpp"
#include "tx/ack_tx.hpp"
#include "wire/ack_word.hpp"
#include "wire/data_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"
#include "wire/station.hpp"

using namespace ultra;

namespace {

constexpr wire::StationHash kA{0x1234};
constexpr wire::StationHash kB{0x5678};
constexpr std::uint16_t kSeq = 77;
// The call's keys: the callee's callsign key, arbitrary here (the test seals both ends itself).
constexpr session::CallKeys kKeys{0x5EA1ED01U, 0x5EA1ED01U};
constexpr SampleTime kFreeAt = 600000;

session::DataSetup callerSetup() {
    return session::DataSetup{.role = session::DataRole::Sender,
                              .peer = kB,
                              .seq = kSeq,
                              .generation = 1,
                              .band = Band::Wide,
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
rx::AckEvent ackEventOf(const wire::AckWord& word, SampleTime sync_start,
                        wire::StationHash caller = kA) {
    const std::array<std::uint8_t, wire::kAckBlockBytes> block =
        wire::sealAck(word, wire::ackKey(wire::callPairKey(kB, caller, kKeys.callee), kSeq));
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
    engine::DataSender sender(callerSetup(), kA, link_fixture::encodedFile(file));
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
    engine::DataSender sender(callerSetup(), kA, link_fixture::encodedFile(fileOf(10)));
    (void)sender.nextJob(0);
    constexpr SampleTime kEnd = 1200000;
    constexpr SampleTime kLatency = 300;
    const rx::AckWindow window = sender.sent(kEnd, kLatency, 7.5);
    // link bounds the ACK audio's start; its sync follows peak control's lead-in; rx's stream is
    // the input latency later than the air.
    const SampleTime earliest = kEnd + 4800;
    CHECK(window.from == earliest + static_cast<SampleTime>(tx::kAckLeadSamples) + kLatency);
    CHECK(window.to - window.from ==
          2 * wire::kReplyGuard + wire::kMaxAnswerLateness + link::kRoundTrip);
    CHECK(window.cfo_hz == 7.5);
    const std::array<std::uint8_t, wire::kAckBlockBytes> ours =
        wire::sealAck(wire::AckWord{.type = wire::AckType::Ack,
                                    .group = 1,
                                    .frame_mask = 0,
                                    .rung = kNoRung,
                                    .drive = wire::DriveAdvice::Hold,
                                    .move_epoch = 0},
                      wire::ackKey(wire::callPairKey(kB, kA, kKeys.callee), kSeq));
    CHECK(window.accepts(ours, tx::ackShapeFor(Band::Wide, kNoRung).code));
    const std::array<std::uint8_t, wire::kAckBlockBytes> reversed =
        wire::sealAck(wire::AckWord{.type = wire::AckType::Ack,
                                    .group = 1,
                                    .frame_mask = 0,
                                    .rung = kNoRung,
                                    .drive = wire::DriveAdvice::Hold,
                                    .move_epoch = 0},
                      wire::ackKey(wire::callPairKey(kA, kB, kKeys.callee), kSeq));
    CHECK(!window.accepts(
        reversed, tx::ackShapeFor(Band::Wide, kNoRung).code));  // an ACK in the other direction
}

ULTRA_TEST(onlyAnAckThatAnswersTheBurstIsEvidence) {
    engine::DataSender sender(callerSetup(), kA,
                              link_fixture::encodedFile(fileOf(120)));  // 3 frames
    link::ArqReceiver receiver;
    std::optional<tx::TxJob> job = sender.nextJob(0);
    (void)sender.sent(1200000, 0, 0.0);
    // Undecoded: a miss.
    CHECK(!sender.answered(rx::AckEvent{}, 0));
    CHECK(sender.base() == 0);
    receiver.receive(0, {.offset = 0, .bytes = std::vector<std::uint8_t>(50)});
    job = sender.nextJob(0);
    (void)sender.sent(3600000, 0, 0.0);
    CHECK(sender.answered(ackEventOf(receiver.ack(kNoRung, wire::DriveAdvice::Hold), 3610000), 0));
    CHECK(sender.base() == 1);
    // The next burst waits for B to hear again after that ACK.
    job = sender.nextJob(0);
    CHECK(job.has_value());
    if (!job) return;
    CHECK(job->not_before ==
          3610000 + tx::ackShapeFor(Band::Wide, kNoRung).sync_to_end + 9600 + wire::kReplyGuard);
}

namespace {

// Concatenate raw items, each ending at the indicated byte count including its header.
link::FileStream batch(std::span<const std::uint32_t> ends) {
    link::FileStream stream;
    for (const auto end : ends) {
        const auto start = stream.bytes.size() + link::kFileHeaderBytes;
        CHECK(end >= start);
        if (end < start) return {};
        const auto item = link_fixture::encodedFile(link_fixture::noiseFile(end - start));
        stream.bytes.insert(stream.bytes.end(), item.bytes.begin(), item.bytes.end());
        CHECK(stream.bytes.size() == end);
    }
    return stream;
}

// Key one burst and prepare a reply that passes its window's call-key check.
rx::AckEvent nextReply(engine::DataSender& sender, const wire::AckWord& word,
                       wire::StationHash caller = kA) {
    const auto job = sender.nextJob(0);
    CHECK(job && sender.newlyReceived().empty());
    if (!job) return {};
    const auto duration =
        engine::dataBurstSamples(job->band, job->rung, job->frames.size(), job->anchored);
    const auto window = sender.sent(job->not_before + duration, 0, 0.0);
    const auto event = ackEventOf(word, window.from + wire::kReplyGuard, caller);
    CHECK(window.accepts(event.info, window.code));
    return event;
}

}  // namespace

// With the prefix, the first item exactly fills a frame. The second is an empty item:
// even its header is in the next frame. An own-rung command still counts its ACK mask.
ULTRA_TEST(aShortSendersReceiptsIncludeThePrefixButNeverCountItAsAnItem) {
    const auto name = wire::makeCallsign("W1AW");
    CHECK(name.has_value());
    if (!name) return;
    const auto caller = wire::hashCallsign(*name);
    const auto prefix = link::encodeCallsignItem(*name);
    auto setup = callerSetup();
    setup.callsign_item = true;
    std::array ends{32U, 40U, 82U};
    const auto stream = batch(ends);
    engine::DataSender sender(setup, caller, stream, link::kChirplessFloorDb, prefix);
    sender.trackItems(ends);
    ends.fill(0);
    CHECK(sender.newlyReceived().empty());
    const auto pieces = link::cutRun(0, stream.bytes, 50, prefix);
    CHECK(pieces.size() == 2);
    if (pieces.size() != 2) return;
    link::ArqReceiver receiver;
    CHECK(receiver.receive(0, pieces[0]));
    const auto first = receiver.ack(setup.first_rung, wire::DriveAdvice::Hold);
    CHECK(sender.answered(nextReply(sender, first, caller), 0));
    CHECK(sender.lastDisposition() == engine::TraceDisposition::OwnRung);
    CHECK(std::ranges::equal(sender.newlyReceived(), std::array{50U}));
    CHECK(receiver.receive(1, pieces[1]));
    const auto last = receiver.ack(kNoRung, wire::DriveAdvice::Hold);
    const auto answer = nextReply(sender, last, caller);
    CHECK(sender.answered(answer, 0) && sender.done());
    CHECK(std::ranges::equal(sender.newlyReceived(), std::array{58U, 100U}));
    CHECK(!sender.answered(answer, 0));  // duplicate with no open window
    CHECK(sender.newlyReceived().empty());
}

// The first answer holds [100,150) beyond a gap and commands OFDM. The new
// descriptor's base retires seq 1 without claiming its bytes. Seq 4 now carries
// two items in one frame. Only seq 3 fills the gap and releases all four ends.
ULTRA_TEST(aSendersReceiptsSurviveTheRecutOfAWindowWithAGap) {
    auto setup = callerSetup();
    setup.first_rung = RungCode{2};
    constexpr std::array kEnds{50U, 100U, 150U, 200U, 250U};
    const auto stream = batch(kEnds);
    engine::DataSender sender(setup, kA, stream);
    sender.trackItems(kEnds);
    link::ArqReceiver receiver;
    const auto pieces = link::cutRun(0, stream.bytes, 50);
    CHECK(pieces.size() == 5);
    if (pieces.size() != 5) return;
    CHECK(receiver.receive(0, pieces[0]));
    CHECK(receiver.receive(2, pieces[2]));
    const auto answer = [&](RungCode rung) {
        const auto word = receiver.ack(rung, wire::DriveAdvice::Hold);
        CHECK(sender.answered(nextReply(sender, word), 0));
    };
    constexpr RungCode kOfdm{5};
    answer(kOfdm);
    CHECK(std::ranges::equal(sender.newlyReceived(), std::array{50U}));
    CHECK(receiver.adopt(1, 3, wire::kWindowBaseBits));
    answer(kNoRung);
    CHECK(sender.base() == 3 && sender.newlyAcked().empty() && sender.newlyReceived().empty());
    const auto& recut = sender.lastBurst();
    CHECK(recut.descriptor && recut.rung == kOfdm && recut.epoch == 1 && recut.slots.size() >= 2);
    if (recut.slots.size() < 2) return;
    CHECK(recut.slots[0].seq == 3 && recut.slots[0].offset == 50 && recut.slots[0].length == 50);
    CHECK(recut.slots[1].seq == 4 && recut.slots[1].offset == 150 && recut.slots[1].length == 100);
    const auto suffix = link::cutRun(150, std::span(stream.bytes).subspan(150), 100);
    CHECK(suffix.size() == 1 && receiver.receiveIn(1, 4, suffix.front()));
    answer(kNoRung);
    CHECK(!sender.newlyAcked().empty() && sender.newlyReceived().empty());
    CHECK(receiver.receiveIn(1, 3, pieces[1]));
    answer(kNoRung);
    CHECK(sender.done());
    CHECK(std::ranges::equal(sender.newlyReceived(), std::span(kEnds).subspan(1)));
}

// A late claim covers [0,152). The new epoch holds [150,180) behind two
// missing seqs. A complete union of ACK bits is not yet a complete item.
ULTRA_TEST(aHeldPieceOverlappingTheOldEpochCannotFinishAnItem) {
    auto setup = callerSetup();
    setup.first_rung = RungCode{4};
    constexpr std::array kEnds{152U, 180U};
    const auto stream = batch(kEnds);
    engine::DataSender sender(setup, kA, stream);
    sender.trackItems(kEnds);
    link::ArqReceiver rx;
    const auto original = link::cutRun(0, stream.bytes, 152);
    const auto pieces = link::cutRun(0, stream.bytes, 50);
    CHECK(original.size() == 2 && pieces.size() == 4);
    if (original.size() != 2 || pieces.size() != 4) return;
    CHECK(rx.receive(0, original[0]));
    const auto reply = [&] { return nextReply(sender, rx.ack(kNoRung, wire::DriveAdvice::Hold)); };
    for (int i = 0; i < link::kUnheardTurnsToStepDown; ++i) {
        (void)reply();
        CHECK(!sender.answered(rx::AckEvent{}, 0));
    }
    CHECK(rx.receiveIn(1, 5, pieces[3]));
    CHECK(sender.answered(reply(), 0));
    CHECK(std::ranges::equal(sender.newlyReceived(), std::array{152U}));
    CHECK(rx.adopt(1, 2, 16));
    CHECK(rx.receive(2, pieces[0]));
    CHECK(sender.answered(reply(), 0));
    CHECK(sender.newlyReceived().empty() && !sender.done() && sender.readyAt());
    CHECK(rx.receive(3, pieces[1]) && rx.receive(4, pieces[2]));
    CHECK(sender.answered(reply(), 0) && sender.done());
    CHECK(std::ranges::equal(sender.newlyReceived(), std::array{180U}));
}

ULTRA_TEST(aMissUnusableAnswerOrCloseCannotIssueAnotherReceipt) {
    constexpr std::array kEnds{50U, 100U};
    const auto stream = batch(kEnds);
    const auto pieces = link::cutRun(0, stream.bytes, 50);
    CHECK(pieces.size() == 2);
    if (pieces.size() != 2) return;
    engine::DataSender sender(callerSetup(), kA, stream);
    sender.trackItems(kEnds);
    link::ArqReceiver receiver;
    CHECK(receiver.receive(0, pieces[0]));
    const auto first = receiver.ack(kNoRung, wire::DriveAdvice::Hold);
    CHECK(sender.answered(nextReply(sender, first), 0));
    CHECK(std::ranges::equal(sender.newlyReceived(), std::array{50U}));
    CHECK(receiver.receive(1, pieces[1]));
    const auto complete = receiver.ack(kNoRung, wire::DriveAdvice::Hold);
    (void)nextReply(sender, complete);
    CHECK(!sender.answered(rx::AckEvent{}, 0));
    CHECK(sender.newlyReceived().empty());
    auto stale = complete;
    stale.move_epoch = 1;
    CHECK(!sender.answered(nextReply(sender, stale), 0));
    CHECK(sender.newlyReceived().empty());
    auto close = complete;
    close.type = wire::AckType::Close;
    const auto end = nextReply(sender, close);
    CHECK(engine::DataSender::closedBy(end));
    CHECK(!sender.answered(end, 0));
    CHECK(sender.newlyReceived().empty() && sender.base() == 1 && !sender.done());
}
