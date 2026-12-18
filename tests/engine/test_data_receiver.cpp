// The answerer's side of a transfer (engine::DataReceiver): rx's events in, the burst's ACK, the
// file and the expectation out.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_fixture.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "link/stream_piece.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rx/data_shape.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/read_budget.hpp"
#include "tx/control_tx.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"

using namespace ultra;

namespace {

constexpr wire::StationHash kA{0x1234};  // the caller, sending the file
constexpr wire::StationHash kB{0x5678};  // the answerer
constexpr std::uint16_t kSeq = 77;
// The call's keys: the callee's callsign key, arbitrary here (the test seals both ends itself).
constexpr session::CallKeys kKeys{0x5EA1ED01U, 0x5EA1ED01U};
constexpr SampleTime kLatency = 300;

session::DataSetup answererSetup() {
    return session::DataSetup{.role = session::CallRole::Answerer,
                              .peer = kA,
                              .seq = kSeq,
                              .generation = 1,
                              .band = Band::Wide,
                              .first_rung = session::kFirstDataRung,
                              .deaf_after = 4800,
                              .peer_deaf_after = 9600,
                              .peer_free_at = 0,
                              .peer_frame_start = 0,
                              .keys = kKeys};
}

std::vector<std::uint8_t> dataBlock(std::uint16_t seq, std::span<const std::uint8_t> payload,
                                    std::uint8_t epoch = 0, std::uint32_t offset = 0) {
    std::vector<std::uint8_t> content(wire::contentBytes(rx::kDataInfoBits / 8));
    wire::packData({.seq = seq, .offset = offset, .epoch_rebase = false, .move_epoch = epoch},
                   payload, content);
    std::vector<std::uint8_t> block(rx::kDataInfoBits / 8);
    wire::sealInfoBlock(content, wire::dataKey(wire::callPairKey(kA, kB, kKeys.callee), kSeq),
                        block);
    return block;
}

// A burst's one event at `rung`'s shape (W 1 at rung 1: member 0 is its last), its chirp at
// stream sample `start`.
rx::RxEvent eventAt(RungCode rung, SampleTime start,
                    std::optional<std::vector<std::uint8_t>> block) {
    const rx::RobustShape shape = rx::robustDataShape(*rungOfCode(rung));
    rx::RxEvent event{};
    event.kind = block ? rx::RxEventKind::FrameDecoded : rx::RxEventKind::FrameFailed;
    event.modulation = shape.modulation;
    event.code = shape.code;
    if (block) event.info = *block;
    event.evidence.start = start;
    event.evidence.chirp_order = sync::ChirpOrder::UpDown;
    event.evidence.bit_information = block ? 0.9 : 0.2;
    event.evidence.carrier_snr_db = block ? 6.0 : -3.0;
    event.evidence.clock_ratio = 1.0;  // equal clocks
    event.last = true;
    return event;
}

rx::RxEvent rung1Event(SampleTime start, std::optional<std::vector<std::uint8_t>> block) {
    return eventAt(RungCode{1}, start, std::move(block));
}

// A full member with a valid header. The rest of the file is still due.
std::vector<std::uint8_t> firstPiece() {
    const auto capacity = wire::dataCapacityBytes(wire::contentBytes(rx::kDataInfoBits / 8));
    const auto pieces = link::cutRun(0, call_fixture::streamOf(capacity).bytes, capacity);
    CHECK(pieces.size() == 2);
    if (pieces.size() != 2) return {};
    return pieces.front().bytes;
}

}  // namespace

ULTRA_TEST(aDecodedBurstIsAnsweredFromItsEnd) {
    engine::DataReceiver receiver(answererSetup(), kB);
    constexpr SampleTime kStart = 1000000;
    const engine::DataOutcome outcome =
        receiver.event(rung1Event(kStart, dataBlock(0, firstPiece())), kLatency);
    CHECK(outcome.evidence && outcome.ack.has_value());
    if (!outcome.ack) return;
    CHECK(receiver.status() == link::FileAssembler::Status::Receiving);
    CHECK(outcome.ack->word.type == wire::AckType::Ack);
    CHECK(outcome.ack->word.group == 1 && outcome.ack->word.frame_mask == 0);
    CHECK(outcome.ack->key == wire::ackKey(wire::callPairKey(kB, kA, kKeys.callee), kSeq));
    // From the burst's end on the air: its chirp's air time plus a full rung-1 burst, then A's
    // deaf-after and the guard.
    CHECK(outcome.ack->not_before == kStart - kLatency +
                                         engine::fullBurstSamples(Band::Wide, RungCode{1}) + 9600 +
                                         wire::kReplyGuard);
}

ULTRA_TEST(theAnswerTimeConvertsTheBurstWithItsChirpsClockRatio) {
    // Codex on f81feaf5 (engine.md, One length function): the full burst in this station's
    // samples is its nominal length times the ratio rx captured at the chirp, rounded once: at
    // +-200 ppm about 110 samples on this rung-1 burst, 160 on a full rung-3 one.
    for (const double ratio : {1.0, 1.0002, 0.9998}) {
        engine::DataReceiver receiver(answererSetup(), kB);
        constexpr SampleTime kStart = 1000000;
        rx::RxEvent event = rung1Event(kStart, std::nullopt);
        event.evidence.clock_ratio = ratio;
        const engine::DataOutcome outcome = receiver.event(event, kLatency);
        CHECK(outcome.ack.has_value());
        if (!outcome.ack) continue;
        const auto heard = static_cast<SampleTime>(std::llround(
            static_cast<double>(engine::fullBurstSamples(Band::Wide, RungCode{1})) * ratio));
        CHECK(outcome.ack->not_before == kStart - kLatency + heard + 9600 + wire::kReplyGuard);
    }
}

ULTRA_TEST(aBurstNothingDecodedIsStillAnswered) {
    engine::DataReceiver receiver(answererSetup(), kB);
    const engine::DataOutcome outcome = receiver.event(rung1Event(1000000, std::nullopt), kLatency);
    CHECK(!outcome.evidence && outcome.ack.has_value());
    if (outcome.ack) CHECK(outcome.ack->word.group == 0 && outcome.ack->word.frame_mask == 0);
}

// A frame of an epoch not adopted yet is the peer's (its data key) but is staged, not delivered:
// it moves nothing the ACK reports (link.md, Rung changes and crossings).
ULTRA_TEST(aFrameOfAnUnadoptedEpochIsStagedNotDelivered) {
    engine::DataReceiver receiver(answererSetup(), kB);
    const engine::DataOutcome outcome =
        receiver.event(rung1Event(1000000, dataBlock(0, firstPiece(), 1)), kLatency);
    CHECK(outcome.evidence && outcome.ack.has_value());
    CHECK(outcome.covered.empty());
    if (!outcome.ack) return;
    CHECK(outcome.ack->word.type == wire::AckType::Ack);
    CHECK(outcome.ack->word.group == 0 && outcome.ack->word.frame_mask == 0);
}

// Every expectation a call gives rx carries the station's read budget, on a robust call and an OFDM
// one alike; given none, every read runs.
ULTRA_TEST(everyExpectationCarriesTheStationsReadBudget) {
    // A distinct read and pass in every row, so a row carried to the wrong place cannot pass.
    rx::ReadBudget budget{.decode_bound = 18'144, .ofdm = {.read = 18'000, .reread = 19'000}};
    for (std::size_t row = 0; row < budget.robust.size(); ++row)
        budget.robust.at(row) = {.read = 3'000 + static_cast<SampleTime>(row),
                                 .pass = 300 + static_cast<SampleTime>(row)};
    session::DataSetup ofdm = answererSetup();
    ofdm.first_rung = kOfdmRungCodes.front();
    for (const session::DataSetup& setup : {answererSetup(), ofdm}) {
        const engine::DataReceiver budgeted(setup, kB, nullptr, {}, budget);
        const std::optional<rx::ReadBudget> carried = budgeted.expectation().read_budget;
        CHECK(carried.has_value());
        if (carried) {
            CHECK(carried->decode_bound == budget.decode_bound);
            CHECK(carried->ofdm.read == budget.ofdm.read);
            CHECK(carried->ofdm.reread == budget.ofdm.reread);
            for (std::size_t row = 0; row < budget.robust.size(); ++row)
                CHECK(carried->robust.at(row).read == budget.robust.at(row).read &&
                      carried->robust.at(row).pass == budget.robust.at(row).pass);
        }
        const engine::DataReceiver free(setup, kB);
        CHECK(!free.expectation().read_budget);
    }
}

ULTRA_TEST(theExpectationAcceptsEachFrameUnderItsKey) {
    const engine::DataReceiver receiver(answererSetup(), kB);
    const rx::Expectation expected = receiver.expectation();
    const std::vector<std::uint8_t> payload(10, 1);
    const auto data = rx::robustDataShape(*rungOfCode(session::kFirstDataRung)).code;
    CHECK(expected.accepts(dataBlock(3, payload), data));
    // A data block under the control key, or a control block under the data key, fails.
    std::vector<std::uint8_t> content(wire::contentBytes(rx::kDataInfoBits / 8));
    wire::packData({.seq = 3, .offset = 0, .epoch_rebase = false, .move_epoch = 0}, payload,
                   content);
    std::vector<std::uint8_t> block(rx::kDataInfoBits / 8);
    wire::sealInfoBlock(content, wire::callPairKey(kA, kB, kKeys.callee), block);
    CHECK(!expected.accepts(block, data));
    const wire::ControlFrame disconnect{
        .seq = kSeq, .from = kA, .to = kB, .body = wire::Disconnect{}};
    std::vector<std::uint8_t> control(wire::controlContentBytes(disconnect.body));
    wire::packControl(disconnect, control);
    std::vector<std::uint8_t> control_block(control.size() + wire::kCrcBytes);
    wire::sealInfoBlock(control, wire::callPairKey(kA, kB, kKeys.callee), control_block);
    const auto code = tx::controlCode(tx::kControlModulation, control.size());
    CHECK(expected.accepts(control_block, code));
    CHECK(!expected.accepts(control_block, {.info_bits = code.info_bits, .air_bits = 224}));
    CHECK(!expected.accepts(control_block, {.info_bits = code.info_bits, .air_bits = 336}));
    // Rung 1 on mark 0, nothing yet on mark 1, and every robust shape for a step-down.
    CHECK(expected.burst.has_value() && expected.burst->members == 1);
    CHECK(!expected.down_up_burst.has_value());
    CHECK(expected.other_bursts.size() == 3);
}

ULTRA_TEST(theFileIsAssembledFromTheDeliveredFrames) {
    engine::DataReceiver receiver(answererSetup(), kB);
    std::vector<std::uint8_t> file(150);
    for (std::size_t i = 0; i < file.size(); ++i)
        file[i] = static_cast<std::uint8_t>(i);
    const std::vector<link::StreamPiece> pieces =
        link::cutRun(0, link_fixture::encodedFile(file).bytes,
                     wire::dataCapacityBytes(wire::contentBytes(rx::kDataInfoBits / 8)));
    SampleTime start = 1000000;
    for (std::size_t seq = pieces.size(); seq-- > 0;) {  // out of order: held, then delivered
        const auto block =
            dataBlock(static_cast<std::uint16_t>(seq), pieces[seq].bytes, 0, pieces[seq].offset);
        const auto outcome = receiver.event(rung1Event(start, block), 0);
        CHECK(outcome.ack && outcome.ack->word.type == wire::AckType::Ack);
        start += 2000000;
    }
    CHECK(receiver.status() == link::FileAssembler::Status::Complete);
    CHECK(std::vector<std::uint8_t>(receiver.file().begin(), receiver.file().end()) == file);
}

ULTRA_TEST(aControlFrameIsNotData) {
    for (const std::size_t bytes : {wire::kShortContentBytes, wire::kLongContentBytes}) {
        rx::RxEvent control{};
        control.modulation = tx::kControlModulation;
        control.code = tx::controlCode(control.modulation, bytes);
        CHECK(!engine::DataReceiver::isData(control));
    }
    CHECK(engine::DataReceiver::isData(rung1Event(0, std::nullopt)));
}

ULTRA_TEST(aFailedFrameNoMarkNamedTeachesNothing) {
    // Codex on v2-engine-data: at rung 1 with nothing on the other mark, a DownUp chirp whose
    // frame nothing decoded names no burst; rx reported it at its best guess, rung 3's shape. Fed
    // to rate it read as a down step 3 -> 2, an up step 1 -> 2 to the commander, which the next
    // real ACK then carried. It is no burst: no ACK, and nothing reaches rate or the commander.
    engine::DataReceiver stray(answererSetup(), kB);
    engine::DataReceiver clean(answererSetup(), kB);
    rx::RxEvent lone = eventAt(RungCode{3}, 1000000, std::nullopt);
    lone.evidence.chirp_order = sync::ChirpOrder::DownUp;
    lone.evidence.bit_information = 0.10;
    lone.evidence.carrier_snr_db = 0.0;
    const engine::DataOutcome ignored = stray.event(lone, kLatency);
    CHECK(!ignored.ack.has_value() && !ignored.evidence && !ignored.expectation_changed);
    const engine::DataOutcome after = stray.event(rung1Event(3000000, std::nullopt), kLatency);
    const engine::DataOutcome alone = clean.event(rung1Event(3000000, std::nullopt), kLatency);
    CHECK(after.ack.has_value() && alone.ack.has_value());
    if (!after.ack || !alone.ack) return;
    CHECK(after.ack->word == alone.ack->word);
    CHECK(after.ack->word.rung == kNoRung);  // no climb without a carried burst
}

// Two unheard steps restore the original mark. The sender can be on rung 1,
// while the receiver still assigns the chirp to rung 3. An empty word keyed
// from the latter end would land during the sender's next burst.
ULTRA_TEST(aRepeatedMarkCannotTimeAnUnprovenLongerBurst) {
    auto setup = answererSetup();
    setup.first_rung = RungCode{3};
    engine::DataReceiver receiver(setup, kB);
    constexpr SampleTime kStart = 4661040;
    const auto slots = engine::dataWindow(Band::Wide, setup.first_rung);
    for (std::size_t i = 0; i < slots; ++i) {
        auto event = eventAt(setup.first_rung, kStart, std::nullopt);
        event.last = i + 1 == slots;
        const auto outcome = receiver.event(event, kLatency);
        CHECK(!outcome.ack);
        if (event.last) {
            CHECK(outcome.settled && outcome.settled->decoded == 0);
            CHECK(outcome.settled && outcome.settled->failed == slots);
        }
    }
    const std::array<std::uint8_t, 2> payload{1, 2};
    const auto retry = rung1Event(kStart + 725760, dataBlock(0, payload));
    const auto recovered = receiver.event(retry, kLatency);
    CHECK(recovered.evidence && recovered.ack && recovered.ack->word.group == 1);
    CHECK(recovered.ack &&
          recovered.ack->not_before == retry.evidence.start - kLatency +
                                           engine::fullBurstSamples(Band::Wide, RungCode{1}) +
                                           setup.peer_deaf_after + wire::kReplyGuard);
}
