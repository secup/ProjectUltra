// An OFDM call's data path in the engine (M5 S1): the burst's length and window from tx's layout
// on sync's places, the sender's OFDM burst job, and which ACKs an OFDM call obeys.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_sender.hpp"
#include "fec/codec.hpp"
#include "fec/llr.hpp"
#include "link/arq.hpp"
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
                              .peer_frame_start = 100000};
}

std::vector<std::uint8_t> fileOf(std::size_t bytes) {
    std::vector<std::uint8_t> file(bytes);
    for (std::size_t i = 0; i < bytes; ++i)
        file[i] = static_cast<std::uint8_t>(i * 7 + 3);
    return file;
}

// The frame's content as a receiver decodes it at `code` under `key`, or nothing.
std::optional<std::vector<std::uint8_t>> decodeFrame(const tx::TxFrame& frame,
                                                     const fec::CodeSpec& code, std::uint32_t key) {
    if (frame.air_bits != code.air_bits) return std::nullopt;
    std::vector<fec::Llr> llrs(frame.air_bits);
    for (std::size_t i = 0; i < frame.air_bits; ++i)
        llrs[i] = ((frame.air[i / 8] >> (7 - i % 8)) & 1U) != 0 ? -8.0F : 8.0F;
    std::vector<std::uint8_t> block(code.info_bits / 8);
    const fec::DecodeOutcome outcome =
        fec::Codec(code).decode(llrs, fec::InfoCheck{&wire::infoBlockAccepts, &key}, block);
    if (outcome.stop != fec::DecodeStop::Accepted) return std::nullopt;
    std::vector<std::uint8_t> content(wire::contentBytes(block.size()));
    wire::openInfoBlock(block, content);
    return content;
}

rx::AckEvent ackEventOf(const wire::AckWord& word, SampleTime sync_start) {
    const auto block = wire::sealAck(word, wire::ackKey(wire::pairKey(kB, kA), kSeq));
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
    const std::uint32_t key = wire::dataKey(wire::pairKey(kA, kB), kSeq);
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
    const std::optional<std::vector<std::uint8_t>> content =
        decodeFrame(job->frames.front(), code, wire::dataKey(wire::pairKey(kA, kB), kSeq));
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
