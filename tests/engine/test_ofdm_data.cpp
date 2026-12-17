// An OFDM call's data path in the engine (M5 S1): the burst's length and window from tx's layout
// on sync's places, the sender's OFDM burst job, and which ACKs an OFDM call obeys.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <optional>
#include <variant>
#include <vector>

#include "base/bits.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_sender.hpp"
#include "fec/codec.hpp"
#include "fec/llr.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"
#include "rx/data_shape.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/tx_job.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

using namespace ultra;

namespace {

constexpr wire::StationHash kA{0x1234};
constexpr wire::StationHash kB{0x5678};
constexpr std::uint16_t kSeq = 77;
// The call's keys: the callee's callsign key, arbitrary here (the test seals both ends itself).
constexpr session::CallKeys kKeys{0x5EA1ED01U, 0x5EA1ED01U};
constexpr RungCode kRung5{5};  // QPSK R1/2

session::DataSetup setupAt(session::CallRole role, RungCode rung) {
    return session::DataSetup{.role = role,
                              .peer = role == session::CallRole::Caller ? kB : kA,
                              .seq = kSeq,
                              .generation = 1,
                              .first_rung = rung,
                              .deaf_after = 4800,
                              .peer_deaf_after = 9600,
                              .peer_free_at = 600000,
                              .peer_frame_start = 100000,
                              .keys = kKeys};
}

std::vector<std::uint8_t> fileOf(std::size_t bytes) {
    std::vector<std::uint8_t> file(bytes);
    for (std::size_t i = 0; i < bytes; ++i)
        file[i] = static_cast<std::uint8_t>(i * 7 + 3);
    return file;
}

// The frame's information block as a receiver decodes it at `code` under `key`, or nothing.
std::optional<std::vector<std::uint8_t>> decodeBlock(const tx::TxFrame& frame,
                                                     const fec::CodeSpec& code, std::uint32_t key) {
    if (frame.air_bits != code.air_bits || frame.air.size() < (code.air_bits + 7) / 8)
        return std::nullopt;
    std::vector<fec::Llr> llrs(frame.air_bits);
    for (std::size_t i = 0; i < frame.air_bits; ++i)
        llrs[i] = bitOf(frame.air, i) != 0 ? -8.0F : 8.0F;
    std::vector<std::uint8_t> block(code.info_bits / 8);
    const fec::DecodeOutcome outcome =
        fec::Codec(code).decode(llrs, fec::InfoCheck{&wire::infoBlockAccepts, &key}, block);
    if (outcome.stop != fec::DecodeStop::Accepted) return std::nullopt;
    return block;
}

// The frame's content as a receiver decodes it at `code` under `key`, or nothing.
std::optional<std::vector<std::uint8_t>> decodeFrame(const tx::TxFrame& frame,
                                                     const fec::CodeSpec& code, std::uint32_t key) {
    const std::optional<std::vector<std::uint8_t>> block = decodeBlock(frame, code, key);
    if (!block) return std::nullopt;
    std::vector<std::uint8_t> content(wire::contentBytes(block->size()));
    wire::openInfoBlock(*block, content);
    return content;
}

rx::AckEvent ackEventOf(const wire::AckWord& word, SampleTime sync_start) {
    const auto block =
        wire::sealAck(word, wire::ackKey(wire::callPairKey(kB, kA, kKeys.callee), kSeq));
    rx::AckEvent event{};
    event.decoded = true;
    event.info.assign(block.begin(), block.end());
    event.start = sync_start;
    return event;
}

}  // namespace

// Every OFDM rung's window is link.md's 13 wideband: the anchor, the descriptor, 13 members of 53
// symbols and the band filter's support (57,600 + 10,368 + 13 x 61,056 + 1,772 = 863,468) stay
// within 19 s, 14 would not. The ACK is keyed from the chirp: the filter's precursor (886) comes
// before.
ULTRA_TEST(anOfdmRungsBurstIsTxsLayout) {
    for (const Rung& rung : kRungs) {
        if (rung.waveform != Waveform::Ofdm) continue;
        CHECK(engine::dataWindow(rung.code) == 13);
        CHECK(engine::fullBurstSamples(rung.code) == 863468);
        CHECK(engine::dataBurstSamples(rung.code, 14) > engine::kMaxBurstSamples);
        CHECK(engine::chirpToEndSamples(rung.code) == 863468 - 886);
        CHECK(engine::dataBlockBytes(rung.code) == rx::ofdmDataCode(rung).info_bits / 8);
    }
    CHECK(engine::dataBlockBytes(RungCode{1}) == rx::kDataInfoBits / 8);
}

// The sender cuts the file at the rung's block, and keys one OFDM burst of the window's frames,
// each the call's DATA sealed under its data key at the rung's code.
ULTRA_TEST(anOfdmCallSendsOneOfdmBurst) {
    const fec::CodeSpec code = rx::ofdmDataCode(*rungOfCode(kRung5));  // {2592, 5184}
    const std::size_t payload = wire::dataCapacityBytes(wire::contentBytes(code.info_bits / 8));
    const std::vector<std::uint8_t> file = fileOf(payload * 20);
    engine::DataSender sender(setupAt(session::CallRole::Caller, kRung5), kA, file);
    const std::optional<tx::TxJob> job = sender.nextJob(0);
    CHECK(job.has_value());
    if (!job) return;
    CHECK(job->shape == tx::TxShape::OfdmBurst && job->rung == kRung5);
    CHECK(job->geometry == &engine::kDataOfdmGeometry);
    CHECK(job->frames.size() == 13);
    const std::uint32_t key = wire::dataKey(wire::callPairKey(kA, kB, kKeys.callee), kSeq);
    for (std::size_t k = 0; k < job->frames.size(); ++k) {
        const std::optional<std::vector<std::uint8_t>> content =
            decodeFrame(job->frames[k], code, key);
        CHECK(content.has_value());
        if (!content) continue;
        const std::optional<wire::DataFrame> frame = wire::parseData(*content);
        CHECK(frame.has_value() && frame->header.seq == k && frame->payload.size() == payload);
    }
    // M5 S3: the burst's descriptor, under the pair key, names W, the rung, its codewords (5184 air
    // bits / 648) and a full anchor, from A to B.
    const tx::TxFrame head{.modulation = Modulation::Qpsk,
                           .air = job->descriptor_air,
                           .air_bits = tx::kDescriptorAirBits};
    const fec::CodeSpec descriptor_code = tx::ofdmDescriptorShape(engine::kDataOfdmGeometry).code;
    const std::optional<std::vector<std::uint8_t>> content =
        decodeFrame(head, descriptor_code, wire::pairKey(kA, kB));
    CHECK(content.has_value());
    if (!content) return;
    const std::optional<wire::ControlFrame> parsed = wire::parseControl(*content);
    CHECK(parsed.has_value() && std::holds_alternative<wire::Descriptor>(parsed->body));
    if (!parsed || !std::holds_alternative<wire::Descriptor>(parsed->body)) return;
    const auto& d = std::get<wire::Descriptor>(parsed->body);
    CHECK(parsed->seq == 0 && parsed->from == kA && parsed->to == kB);
    CHECK(d.frames == 13 && d.codewords == 8 && d.rung == kRung5 && d.full_anchor &&
          d.window_base == 0 && d.move_epoch == 0);
}

// An OFDM call obeys a command for another OFDM rung (M5 S3): its unacknowledged bytes are re-cut
// at that rung's block in a new epoch, which the next burst's descriptor announces from its first
// seq. A robust rung is across the crossing (M5 S6): a miss.
ULTRA_TEST(anOfdmCallRecutsAtAnotherOfdmRung) {
    constexpr RungCode kRung6{6};
    engine::DataSender sender(setupAt(session::CallRole::Caller, kRung5), kA, fileOf(100000));
    link::ArqReceiver receiver;
    (void)sender.nextJob(0);
    (void)sender.sent(1200000, 0, 0.0);
    receiver.receive(0, {.offset = 0, .bytes = std::vector<std::uint8_t>(16)});
    CHECK(!sender.answered(ackEventOf(receiver.ack(RungCode{1}, wire::DriveAdvice::Hold), 1210000),
                           0));
    (void)sender.nextJob(0);
    (void)sender.sent(2400000, 0, 0.0);
    CHECK(sender.answered(ackEventOf(receiver.ack(kRung6, wire::DriveAdvice::Hold), 2410000), 0));
    CHECK(sender.base() == 1);
    const std::optional<tx::TxJob> job = sender.nextJob(0);
    CHECK(job.has_value() && job->rung == kRung6 && job->shape == tx::TxShape::OfdmBurst);
    if (!job) return;
    // Rung 6's frames, sealed at its block: the first carries seq 13 in epoch 1.
    const fec::CodeSpec code = rx::ofdmDataCode(*rungOfCode(kRung6));
    const std::optional<std::vector<std::uint8_t>> content = decodeFrame(
        job->frames.front(), code, wire::dataKey(wire::callPairKey(kA, kB, kKeys.callee), kSeq));
    CHECK(content.has_value());
    if (!content) return;
    const std::optional<wire::DataFrame> frame = wire::parseData(*content);
    CHECK(frame.has_value() && frame->header.seq == 13 && frame->header.move_epoch == 1);
    const tx::TxFrame head{.modulation = Modulation::Qpsk,
                           .air = job->descriptor_air,
                           .air_bits = tx::kDescriptorAirBits};
    const std::optional<std::vector<std::uint8_t>> descriptor = decodeFrame(
        head, tx::ofdmDescriptorShape(engine::kDataOfdmGeometry).code, wire::pairKey(kA, kB));
    CHECK(descriptor.has_value());
    if (!descriptor) return;
    const std::optional<wire::ControlFrame> parsed = wire::parseControl(*descriptor);
    CHECK(parsed.has_value() && std::holds_alternative<wire::Descriptor>(parsed->body));
    if (!parsed || !std::holds_alternative<wire::Descriptor>(parsed->body)) return;
    const auto& d = std::get<wire::Descriptor>(parsed->body);
    CHECK(d.rung == kRung6 && d.window_base == 13 && d.move_epoch == 1);
}

// The receiver takes an OFDM member's block as data, and expects no robust burst on an OFDM call.
ULTRA_TEST(anOfdmCallsReceiverKnowsItsBlock) {
    rx::RxEvent event{};
    event.modulation = Modulation::Qpsk;
    event.code = rx::ofdmDataCode(*rungOfCode(kRung5));
    CHECK(engine::DataReceiver::isData(event));
    const engine::DataReceiver receiver(setupAt(session::CallRole::Answerer, kRung5), kB);
    const rx::Expectation expected = receiver.expectation();
    CHECK(!expected.burst && !expected.down_up_burst && expected.other_bursts.empty());
}

namespace {

// One burst of `job` as rx reports it on a clean channel: its descriptor decoded, then every
// member decoded at its rung's shape, the last closing the burst.
std::vector<rx::RxEvent> heardBurst(const tx::TxJob& job, SampleTime start) {
    std::vector<rx::RxEvent> events;
    const tx::TxFrame head{.modulation = Modulation::Qpsk,
                           .air = job.descriptor_air,
                           .air_bits = tx::kDescriptorAirBits};
    const std::optional<std::vector<std::uint8_t>> content = decodeFrame(
        head, tx::ofdmDescriptorShape(engine::kDataOfdmGeometry).code, wire::pairKey(kA, kB));
    CHECK(content.has_value());
    rx::RxEvent descriptor{};
    descriptor.kind = rx::RxEventKind::DescriptorDecoded;
    descriptor.evidence.start = start;
    if (content)
        if (const std::optional<wire::ControlFrame> parsed = wire::parseControl(*content))
            if (const auto* d = std::get_if<wire::Descriptor>(&parsed->body))
                descriptor.descriptor = *d;
    CHECK(descriptor.descriptor.has_value());
    events.push_back(descriptor);
    const Rung& rung = *rungOfCode(job.rung);
    const fec::CodeSpec code = rx::ofdmDataCode(rung);
    const std::uint32_t key = wire::dataKey(wire::callPairKey(kA, kB, kKeys.callee), kSeq);
    for (std::size_t k = 0; k < job.frames.size(); ++k) {
        rx::RxEvent member{};
        member.kind = rx::RxEventKind::FrameDecoded;
        member.modulation = rung.modulation;
        member.code = code;
        member.evidence.start = start;
        member.member = k;
        member.last = k + 1 == job.frames.size();
        if (const std::optional<std::vector<std::uint8_t>> block =
                decodeBlock(job.frames[k], code, key))
            member.info = *block;
        CHECK(!member.info.empty());
        events.push_back(std::move(member));
    }
    return events;
}

struct ExpectedBurst {
    RungCode rung;
    std::uint16_t origin;
    std::uint8_t epoch;
    std::vector<std::uint16_t> due;  // before padding
};

// Check the descriptor and the actual members separately. Even with holes or a short
// final burst the sender fills W slots, repeating the frames due in order.
std::vector<std::uint8_t> sendBurst(engine::DataSender& sender, const ExpectedBurst& expected,
                                    const std::optional<wire::AckWord>& reply) {
    const std::optional<tx::TxJob> job = sender.nextJob(0);
    CHECK(job && job->shape == tx::TxShape::OfdmBurst && job->rung == expected.rung);
    CHECK(!expected.due.empty());
    if (!job || job->rung != expected.rung || expected.due.empty()) return {};
    const std::size_t window = engine::dataWindow(expected.rung);
    CHECK(job->frames.size() == window);
    const std::vector<rx::RxEvent> events = heardBurst(*job, job->not_before);
    const auto& descriptor = events.front().descriptor;
    CHECK(descriptor && descriptor->frames == window && descriptor->rung == expected.rung &&
          descriptor->window_base == expected.origin && descriptor->move_epoch == expected.epoch);
    for (std::size_t i = 1; i < events.size(); ++i) {
        const auto& block = events[i].info;
        if (block.empty()) continue;  // heardBurst already checked the decode
        std::vector<std::uint8_t> content(wire::contentBytes(block.size()));
        wire::openInfoBlock(block, content);
        const std::optional<wire::DataFrame> frame = wire::parseData(content);
        CHECK(frame && frame->header.seq == expected.due[(i - 1) % expected.due.size()] &&
              frame->header.move_epoch == expected.epoch);
    }
    const SampleTime end = job->not_before + engine::fullBurstSamples(job->rung);
    const rx::AckWindow ack = sender.sent(end, 0, 0.0);
    if (reply) {
        CHECK(sender.answered(ackEventOf(*reply, ack.from), 0));
        CHECK(sender.base() == reply->group);  // these transfers stay below the first group wrap
    } else {
        CHECK(!sender.answered(rx::AckEvent{}, 0));
    }
    return job->descriptor_air;
}

std::vector<std::uint16_t> windowFrom(std::uint16_t first) {
    std::vector<std::uint16_t> seqs(13);
    std::iota(seqs.begin(), seqs.end(), first);
    return seqs;
}

wire::AckWord ackAt(std::uint8_t next, std::uint16_t mask = 0, RungCode command = kNoRung,
                    std::uint8_t epoch = 0) {
    return {wire::AckType::Ack, next, mask, command, wire::DriveAdvice::Hold, epoch};
}

}  // namespace

// M5 S4: a sliding base changes the members, but the descriptor carries the epoch's origin.
ULTRA_TEST(anOfdmDescriptorSurvivesPartialAcksAndResends) {
    const std::size_t capacity =
        wire::dataCapacityBytes(wire::contentBytes(engine::dataBlockBytes(kRung5)));
    // The file header pushes the stream into a 29th frame.
    engine::DataSender sender(setupAt(session::CallRole::Caller, kRung5), kA,
                              fileOf(28 * capacity));
    const auto first = sendBurst(sender, {kRung5, 0, 0, windowFrom(0)}, ackAt(13));
    // Seq 13 and 15 arrive in the second burst. The third skips 15 and repeats 14.
    CHECK(sendBurst(sender, {kRung5, 0, 0, windowFrom(13)}, ackAt(14, 2)) == first);
    const ExpectedBurst partial{kRung5, 0, 0, {14, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26}};
    CHECK(sendBurst(sender, partial, ackAt(27)) == first);
    const ExpectedBurst last{kRung5, 0, 0, {27, 28}};
    CHECK(sendBurst(sender, last, std::nullopt) == first);
    CHECK(sendBurst(sender, last, ackAt(29)) == first);
    CHECK(sender.done());
}

// Coming back to the original rung after two re-cuts still needs a fresh descriptor.
ULTRA_TEST(anOfdmDescriptorChangesWhenTheSenderReturnsToItsRung) {
    constexpr RungCode kRung6{6};
    engine::DataSender sender(setupAt(session::CallRole::Caller, kRung5), kA, fileOf(100000));
    const auto first = sendBurst(sender, {kRung5, 0, 0, windowFrom(0)}, ackAt(13, 0, kRung6));
    const auto up = sendBurst(sender, {kRung6, 13, 1, windowFrom(13)}, ackAt(26, 0, kRung5, 1));
    const auto back = sendBurst(sender, {kRung5, 26, 2, windowFrom(26)}, ackAt(39, 0, kNoRung, 2));
    CHECK(up != first);
    CHECK(back != first && back != up);
}

// The up direction (M5 S3): a command to a denser OFDM rung, forced into the receiver's ACKs by
// the test (rate commands OFDM rungs from S5), re-cuts the unacknowledged bytes into fewer,
// larger frames; the receiver adopts the epoch from the next descriptor, and the file arrives
// exactly once.
ULTRA_TEST(aCommandUpRecutsIntoFewerLargerFrames) {
    constexpr RungCode kRung6{6};  // QPSK R2/3: a third more bytes a frame
    const auto capacity = [](RungCode rung) {
        return wire::dataCapacityBytes(wire::contentBytes(engine::dataBlockBytes(rung)));
    };
    CHECK(capacity(kRung6) > capacity(kRung5));
    const std::vector<std::uint8_t> file = fileOf(capacity(kRung5) * 30);
    engine::DataSender sender(setupAt(session::CallRole::Caller, kRung5), kA, file);
    engine::DataReceiver receiver(setupAt(session::CallRole::Answerer, kRung5), kB);
    std::vector<RungCode> rungs;
    std::vector<std::size_t> frames;
    SampleTime at = 1000000;
    for (int turn = 0; turn < 8; ++turn) {
        const std::optional<tx::TxJob> job = sender.nextJob(at);
        if (!job) break;
        rungs.push_back(job->rung);
        frames.push_back(job->frames.size());
        std::optional<engine::AckJob> ack;
        for (const rx::RxEvent& event : heardBurst(*job, at))
            if (const engine::DataOutcome outcome = receiver.event(event, 0); outcome.ack)
                ack = outcome.ack;
        CHECK(ack.has_value());
        if (!ack) return;
        wire::AckWord word = ack->word;
        word.rung = kRung6;  // the forced command
        const SampleTime end = at + engine::fullBurstSamples(job->rung);
        (void)sender.sent(end, 0, 0.0);
        CHECK(sender.answered(ackEventOf(word, end + 10000), 0));
        at = end + 200000;
    }
    // The first burst at rung 5 (13 of the file's 31 frames there), then rung 6: the bytes left
    // re-cut into fewer frames of its block, every one sent once.
    CHECK(rungs.size() >= 2 && rungs.front() == kRung5);
    for (std::size_t i = 1; i < rungs.size(); ++i)
        CHECK(rungs[i] == kRung6);
    const std::size_t left = file.size() + link::kFileHeaderBytes - 13 * capacity(kRung5);
    const std::size_t recut = (left + capacity(kRung6) - 1) / capacity(kRung6);
    CHECK(recut < 18);
    std::size_t sent = 0;
    for (std::size_t i = 1; i < frames.size(); ++i)
        sent += frames[i];
    CHECK(sent == recut);
    CHECK(receiver.status() == link::FileAssembler::Status::Complete);
    CHECK(std::equal(receiver.file().begin(), receiver.file().end(), file.begin(), file.end()));
}
