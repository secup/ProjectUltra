// A burst's ACK keeps the length both stations can know before the command is decoded.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "engine/call_fixture.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_sender.hpp"
#include "link/arq.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "link/turn_timing.hpp"
#include "link/turns.hpp"
#include "phy/ack_tone.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "sync/cfo_tracker.hpp"
#include "tx/ack_tx.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {
namespace {
constexpr wire::StationHash kSender{0x1234};
constexpr wire::StationHash kPeer{0x5678};
constexpr session::CallKeys kKeys{0x5EA1ED01U, 0x5EA1ED01U};
constexpr std::uint16_t kSeq = 77;
constexpr SampleTime kLatency = 300;
constexpr SampleTime kSenderDeaf = 4800;
constexpr SampleTime kPeerDeaf = 9600;
constexpr RungCode kLower{5};
constexpr RungCode kUpper{6};

session::DataSetup setupFor(RungCode rung, session::CallRole role) {
    const bool sender = role == session::CallRole::Caller;
    return {.role = role,
            .peer = sender ? kPeer : kSender,
            .seq = kSeq,
            .generation = 1,
            .band = Band::Wide,
            .first_rung = rung,
            .deaf_after = sender ? kSenderDeaf : kPeerDeaf,
            .peer_deaf_after = sender ? kPeerDeaf : kSenderDeaf,
            .peer_free_at = 0,
            .peer_frame_start = 0,
            .keys = kKeys};
}

enum class Proof : std::uint8_t { Descriptor, FirstMember, None };

// A valid second stream piece, held behind the hole at seq 0.
std::vector<std::uint8_t> memberBlock(RungCode rung) {
    std::vector<std::uint8_t> block(dataBlockBytes(Band::Wide, rung));
    std::vector<std::uint8_t> content(wire::contentBytes(block.size()));
    constexpr std::array<std::uint8_t, 1> kPayload{0x42};
    wire::packData({.seq = 1, .offset = 1, .epoch_rebase = false, .move_epoch = 0}, kPayload,
                   content);
    wire::sealInfoBlock(
        content, wire::dataKey(wire::callPairKey(kSender, kPeer, kKeys.callee), kSeq), block);
    return block;
}

// Close a complete window. Its final member always fails, so the answer must use earlier proof.
DataOutcome reportBurst(DataReceiver& receiver, RungCode sent, SampleTime start, Proof proof,
                        std::optional<sync::CfoTracker> tracker = std::nullopt) {
    const Rung& rung = *rungOfCode(sent);
    const auto code = rx::ofdmDataCode(rung);
    const auto count = dataWindow(Band::Wide, sent);
    rx::RxEvent head{};
    head.kind = rx::RxEventKind::DescriptorLost;
    head.evidence.start = start;
    head.evidence.clock_ratio = 1.0;
    if (proof == Proof::Descriptor) {
        head.kind = rx::RxEventKind::DescriptorDecoded;
        // The descriptor counts 648-bit codewords.
        head.descriptor =
            wire::Descriptor{.frames = static_cast<std::uint8_t>(count),
                             .codewords = static_cast<std::uint8_t>(code.air_bits / 648),
                             .rung = sent,
                             .full_anchor = true,
                             .window_base = 0,
                             .move_epoch = 0};
    }
    CHECK(!receiver.event(head, kLatency).ack);
    for (std::size_t i = 0; i < count; ++i) {
        rx::RxEvent event{};
        event.evidence = head.evidence;
        event.kind = rx::RxEventKind::FrameFailed;
        if (i == 0 && proof == Proof::FirstMember) {
            event.kind = rx::RxEventKind::FrameDecoded;
            event.info = memberBlock(sent);
        }
        event.modulation = rung.modulation;
        event.code = code;
        event.member = i;
        event.last = i + 1 == count;
        if (event.last) event.path_cfo = tracker;
        auto outcome = receiver.event(event, kLatency);
        if (event.last) return outcome;
        CHECK(!outcome.ack);
    }
    return {};
}

RateSetup requestMove(RungCode command) {
    return {.commands = true,
            .policy = std::nullopt,
            .scripted = {{.settled_burst = 1, .rung = command}}};
}

rx::AckEvent hearAck(rx::AckWindow window, const AckJob& ack) {
    const auto audio = tx::renderAck(Band::Wide, ack.word, ack.key, *ack.shape, 0.5);
    CHECK(static_cast<SampleTime>(audio.size()) == ack.shape->rendered_samples);
    const SampleTime origin = window.from - tx::ackSyncOfAudioStart(0);
    window.from -= origin;
    window.to -= origin;
    rx::AckReceiver reader{Band::Wide};
    reader.expect(window);
    std::vector<rx::AckEvent> events;
    reader.push(std::vector<float>(wire::kReplyGuard), events);
    reader.push(audio, events);
    reader.push(std::vector<float>(static_cast<std::size_t>(window.to + reader.decisionLag())),
                events);
    CHECK(events.size() == 1);
    if (events.empty()) return {};
    auto result = std::move(events.front());
    result.start += origin;
    return result;
}

void checkMove(RungCode sent, RungCode command, bool closing) {
    const auto& shape = tx::ackShapeFor(Band::Wide, sent);
    DataReceiver receiver(setupFor(sent, session::CallRole::Answerer), kPeer, nullptr,
                          requestMove(command));
    if (closing) receiver.closeCall();
    const auto ack = reportBurst(receiver, sent, 100000, Proof::Descriptor).ack;
    CHECK(ack && ack->shape != nullptr);
    if (!ack || !ack->shape) return;
    CHECK(ack->shape->code == shape.code);
    CHECK(ack->word.rung == command);
    DataSender sender(setupFor(sent, session::CallRole::Caller), kSender,
                      call_fixture::streamOf(100000));
    const auto job = sender.nextJob(0);
    CHECK(job && job->rung == sent);
    if (!job) return;
    const auto end = 100000 - kLatency + chirpToEndSamples(Band::Wide, sent);
    CHECK(ack->not_before == link::replyNotBefore(end, kSenderDeaf));
    auto window = sender.sent(end, kLatency, 0.0);
    CHECK(window.code == shape.code);
    CHECK(!sender.nextJob(0));
    const auto event = hearAck(window, *ack);
    CHECK(event.decoded);
    CHECK(event.start == tx::ackSyncOfAudioStart(ack->not_before) + kLatency);
    CHECK(DataSender::closedBy(event) == closing);
    if (closing || !event.decoded) return;
    CHECK(sender.answered(event, kLatency));
    const SampleTime ready =
        event.start - kLatency + shape.sync_to_end + kPeerDeaf + wire::kReplyGuard;
    CHECK(sender.peerFreeBound() == ready);
    CHECK(sender.ackShape().code == shape.code);
    const auto next = sender.nextJob(0);
    CHECK(next && next->rung == command && next->not_before == ready);
    if (!next) return;
    CHECK(sender.lastBurst().epoch == 1);
    CHECK(sender.sent(ready + fullBurstSamples(Band::Wide, command), kLatency, 0.0).code ==
          tx::ackShapeFor(Band::Wide, command).code);
}
}  // namespace

// The word precedes the radio's actual key-up. Its permission must still hold at the last
// descriptor start after the latest legal ACK, even when the receiver could have keyed sooner.
ULTRA_TEST(theAckCertifiesTheLastStartAfterItsLatestKeyUp) {
    constexpr SampleTime kStart = 100000;
    const auto setup = setupFor(kLower, session::CallRole::Answerer);
    const SampleTime end = kStart - kLatency + chirpToEndSamples(setup.band, kLower);
    const SampleTime due = link::replyNotBefore(end, setup.peer_deaf_after);
    const SampleTime earliest = due + tx::ackShapeFor(Band::Wide, kLower).rendered_samples;
    const SampleTime latest = earliest + wire::kMaxAnswerLateness;
    const auto last = chirplessWindow(setup.band, latest, setup.deaf_after, kLatency).to;
    // One CRC-certified grid. Its gap to the measurement plus three sigmas, grown by the
    // allowed dial drift through the last start, is exactly the acquisition limit.
    // A binary fraction keeps the weight exact and leaves room for drift even at a 2 Hz cap.
    constexpr double kSigma = 0.125;
    const double drift = sync::kDialDriftHzPerS * secondsFromSamples(last - kStart);
    const double gap = sync::kChirplessPriorBoundHz - drift - 3.0 * kSigma;
    CHECK(gap >= 0.0);
    const std::array<sync::CfoReading, 1> reads{
        sync::CfoReading{.read_hz = 0.0, .measured_hz = gap, .sigma_hz = kSigma}};
    sync::CfoTracker tracker;
    tracker.accepted(reads, kStart);
    const auto edge = tracker.prior(last);
    CHECK(edge && edge->bound_hz == sync::kChirplessPriorBoundHz);
    // Hold the timestamp of that reading fixed and move the burst forward one sample.
    for (const SampleTime shift : {0, 1}) {
        DataReceiver receiver(setup, kPeer);
        const auto ack =
            reportBurst(receiver, kLower, kStart + shift, Proof::FirstMember, tracker).ack;
        CHECK(ack && ack->not_before == due + shift);
        if (!ack) continue;
        CHECK(receiver.anchorOptional(earliest + shift, kLatency));
        CHECK(ack->word.anchor_optional == (shift == 0));
        CHECK(receiver.anchorOptional(latest + shift, kLatency) == (shift == 0));
    }
}

ULTRA_TEST(theAckLengthBelongsToTheBurstBeforeTheRecut) {
    checkMove(kLower, kUpper, false);
    checkMove(kUpper, kLower, false);
    checkMove(kLower, kUpper, true);
    checkMove(kUpper, kLower, true);
}

// Reuse one stream across both changes of length. A silent window expires exactly
// when the latest word and the receiver's decision lag have passed: a short file's tail burst
// (link.md, The tail) may still be answered from where W would have ended, so its late interval's.
ULTRA_TEST(aSilentAckWindowExpiresOnceAtTheLastPossibleWordEndPlusLag) {
    rx::AckReceiver reader{Band::Wide};
    SampleTime at = 0;
    for (const auto rung : {kLower, kUpper, kLower}) {
        DataSender sender(setupFor(rung, session::CallRole::Caller), kSender,
                          link_fixture::encodedFile(std::vector<std::uint8_t>(16)));
        const auto job = sender.nextJob(0);
        CHECK(job && job->rung == rung);
        if (!job) return;
        const auto window = sender.sent(at, kLatency, 0.0);
        const auto code = tx::ackShapeFor(Band::Wide, rung).code;
        CHECK(window.code == code);
        CHECK(window.late.has_value());  // 16 bytes: one frame, a tail burst shorter than W
        reader.expect(window);
        const SampleTime deadline =
            (window.late ? window.late->to : window.to) +
            static_cast<SampleTime>(phy::ackSamples(code.air_bits, Band::Wide)) +
            reader.decisionLag();
        CHECK(deadline > at);
        if (deadline <= at) return;
        std::vector<rx::AckEvent> events;
        reader.push(std::vector<float>(static_cast<std::size_t>(deadline - at - 1)), events);
        CHECK(events.empty());
        reader.push(std::array<float, 1>{}, events);
        CHECK(events.size() == 1 && !events.front().decoded);
        reader.push(std::array<float, 1>{}, events);
        CHECK(events.size() == 1);
        at = deadline + 1;
    }
}

// The first failed command is followed by a burst whose descriptor is lost. An anchor alone
// carries no length. A single accepted member proves it even when the last member fails.
ULTRA_TEST(aLostCommandCannotSelectTheShapeOfTheNextReply) {
    const auto& original = tx::ackShapeFor(Band::Wide, kUpper);
    DataReceiver receiver(setupFor(kUpper, session::CallRole::Answerer), kPeer, nullptr,
                          requestMove(kLower));
    const auto lost = reportBurst(receiver, kUpper, 100000, Proof::Descriptor).ack;
    CHECK(lost && lost->word.rung == kLower);
    const auto unproven = reportBurst(receiver, kUpper, 1100000, Proof::None);
    CHECK(unproven.settled && unproven.settled->decoded == 0);
    // Unanswered: the sender may be on any rung at or below the one named, robust ones among
    // them, whose ends differ (link.md, The reply must fit).
    CHECK(engine::unprovenAckShape(Band::Wide, kUpper) == nullptr);
    CHECK(!unproven.ack);
    const auto proved = reportBurst(receiver, kUpper, 2100000, Proof::FirstMember);
    CHECK(proved.settled && proved.settled->decoded == 1);
    CHECK(proved.ack && proved.ack->shape && proved.ack->shape->code == original.code);
    CHECK(proved.ack && proved.ack->word.rung == kLower);
    // A descriptor back on the original rung retires the command that never arrived.
    const auto ignored = reportBurst(receiver, kUpper, 3100000, Proof::Descriptor).ack;
    CHECK(ignored && ignored->word.rung == kNoRung);
    CHECK(ignored && ignored->shape && ignored->shape->code == original.code);
}

namespace {

// Erase a complete reply, including any command it carried. The latest legal start
// and the transmitted burst's ACK length determine when the peer can hear again: a tail burst's
// latest start is from where W would have ended (link.md, The tail).
void miss(DataSender& sender, RungCode sent) {
    const SampleTime ready = sender.peerFreeBound();
    const auto job = sender.nextJob(0);
    CHECK(job && job->rung == sent && job->not_before == ready);
    if (!job) return;
    const SampleTime burst = dataBurstSamples(Band::Wide, sent, job->frames.size());
    const auto end = ready + burst;
    const auto window = sender.sent(end, kLatency, 0.0);
    const auto& shape = tx::ackShapeFor(Band::Wide, sent);
    CHECK(window.code == shape.code);
    const SampleTime w_end = end + fullBurstSamples(Band::Wide, sent) - burst;
    const SampleTime last = link::replyWindow(w_end, kSenderDeaf).latest;
    const auto bound = link::replyNotBefore(last + shape.rendered_samples, kPeerDeaf);
    CHECK(sender.peerFreeBound() == bound);
    CHECK(!sender.answered(rx::AckEvent{}, kLatency));
    CHECK(sender.peerFreeBound() == bound);
    CHECK(!sender.answered(rx::AckEvent{}, kLatency));
    CHECK(sender.peerFreeBound() == bound);
}

// A usable word in the original epoch can reach the sender after an unconfirmed move.
void answer(DataSender& sender, RungCode sent, const wire::AckWord& word) {
    const auto job = sender.nextJob(0);
    CHECK(job && job->rung == sent);
    if (!job) return;
    const auto end = job->not_before + fullBurstSamples(Band::Wide, sent);
    const auto window = sender.sent(end, kLatency, 0.0);
    const auto& shape = tx::ackShapeFor(Band::Wide, sent);
    CHECK(window.code == shape.code);
    const auto block =
        wire::sealAck(word, wire::ackKey(wire::callPairKey(kPeer, kSender, kKeys.callee), kSeq));
    rx::AckEvent event{};
    event.decoded = true;
    event.info.assign(block.begin(), block.end());
    event.start = window.from + wire::kReplyGuard;
    CHECK(sender.answered(event, kLatency));
    const auto ack_end = event.start - kLatency + shape.sync_to_end;
    CHECK(sender.peerFreeBound() == link::replyNotBefore(ack_end, kPeerDeaf));
}

}  // namespace

ULTRA_TEST(aHeardAckBreaksTheStreakAndTheNextTwoMissesStepDownOnce) {
    // One short file fits in one member on both rungs. A re-cut abandons seq 0 and
    // gives the bytes seq 1 in epoch 1. The receiver confirms both with next = 2.
    DataSender sender(setupFor(kUpper, session::CallRole::Caller), kSender,
                      link_fixture::encodedFile(std::vector<std::uint8_t>(16)));
    miss(sender, kUpper);
    answer(sender, kUpper, link::ArqReceiver{}.ack(kNoRung, wire::DriveAdvice::Hold));
    miss(sender, kUpper);
    CHECK(!sender.takeMove());
    miss(sender, kUpper);
    const auto move = sender.takeMove();
    CHECK(move && move->accepted && move->rung == kLower && move->epoch == 1);
    answer(sender, kLower,
           {.type = wire::AckType::Ack,
            .group = 2,
            .frame_mask = 0,
            .rung = kNoRung,
            .drive = wire::DriveAdvice::Hold,
            .move_epoch = 1});
    CHECK(sender.done() && !sender.failed());
}

ULTRA_TEST(aBlockedRecutKeepsTheUnconfirmedBurstsAckLength) {
    // Commanded 9 -> 8 -> 7 -> 6 by words that confirm no epoch, the sender cannot open another:
    // neither its own step nor a command moves it.
    DataSender sender(setupFor(RungCode{9}, session::CallRole::Caller), kSender,
                      call_fixture::streamOf(100000));
    for (const RungCode rung : {RungCode{9}, RungCode{8}, RungCode{7}}) {
        const RungCode below{static_cast<std::uint8_t>(rung.value - 1)};
        answer(sender, rung, link::ArqReceiver{}.ack(below, wire::DriveAdvice::Hold));
        const auto move = sender.takeMove();
        CHECK(move && move->accepted && move->rung == below);
    }
    for (int n = 0; n < link::kUnheardTurnsToStepDown; ++n)
        miss(sender, kUpper);
    const auto refused = sender.takeMove();
    CHECK(refused && !refused->accepted);
    answer(sender, kUpper, link::ArqReceiver{}.ack(kLower, wire::DriveAdvice::Hold));
    const auto blocked = sender.takeMove();
    CHECK(blocked && !blocked->accepted && blocked->requested == kLower && blocked->rung == kUpper);
    miss(sender, kUpper);
}

// A drop of two rungs whose command is lost: the sender goes down on its own, one rung, then across
// to the robust ones and down to rung 1, the floor of every call, where its sends run out. Each
// turn waits for its own rung's reply.
ULTRA_TEST(aLostMultiRungDropWaitsForEachRungsOwnReply) {
    constexpr RungCode kDropped{4};
    DataReceiver receiver(setupFor(kUpper, session::CallRole::Answerer), kPeer, nullptr,
                          requestMove(kDropped));
    const auto dropped = reportBurst(receiver, kUpper, 100000, Proof::Descriptor).ack;
    CHECK(dropped && dropped->word.rung == kDropped);
    CHECK(dropped && dropped->shape &&
          dropped->shape->code == tx::ackShapeFor(Band::Wide, kUpper).code);
    DataSender sender(setupFor(kUpper, session::CallRole::Caller), kSender,
                      link_fixture::encodedFile(std::vector<std::uint8_t>(16)));
    for (const RungCode rung : {kUpper, kLower, RungCode{3}, RungCode{2}})
        for (int n = 0; n < link::kUnheardTurnsToStepDown; ++n)
            miss(sender, rung);
    for (int n = 0; n < link::kMaxSends; ++n)
        miss(sender, RungCode{1});
    CHECK(!sender.nextJob(0));
    CHECK(sender.failed() && !sender.done() && !sender.withoutProgress());
}

}  // namespace ultra::engine
