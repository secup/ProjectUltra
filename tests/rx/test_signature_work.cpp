#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "fec/rs16.hpp"
#include "rx/decode_work.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {
namespace {

constexpr RobustShape kCall{Modulation::Spread, fec::kCallSignatureCode};
constexpr RobustShape kAnswer{Modulation::Spread, fec::kAnswerSignatureCode};

KnownBlock pinned(const RobustShape& shape) {
    return {.code = shape.code, .values = {0x12, 0x34, 0x56, 0}, .mask = {0xFF, 0xFF, 0xFF, 0}};
}

}  // namespace

// The first shape refuses the other role. A free read follows the refusal,
// then the correct role wins. Both pinned margins must survive that verdict.
ULTRA_TEST(signatureReadingsSurviveTheFreeReadAndTheWinningShape) {
    const std::array shapes{kAnswer, kCall};
    const auto any = [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return true; };
    RobustReceiver receiver(sync::kWideChirp, shapes, any);
    auto answer = pinned(kAnswer);
    answer.scope = KnownBlock::Scope::Required;  // Signatures still get the free read.
    receiver.setExpectation({.accepts = any, .known = {answer, pinned(kCall)}}, 0);
    const auto capacity = receiver.work().signatures.capacity();
    CHECK(capacity >= 2 * shapes.size());
    test::Transmission sent;
    test::appendBlock(sent, kCall.modulation, kCall.code, 1.0, {0x12, 0x34, 0x56, 0x70});
    const auto heard = test::overTheAir(sent.audio, {});
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    const auto& work = receiver.work();
    CHECK(events.size() == 1 && events.front().kind == RxEventKind::FrameDecoded);
    CHECK(work.chirps == 1 && work.candidates == 2 && work.reads == 3 && work.rereads == 0);
    CHECK(work.signatures.size() == 2);
    const auto& refused = work.signatures.at(0);
    const auto& accepted = work.signatures.at(1);
    CHECK(refused.code == kAnswer.code && refused.margin && *refused.margin < 0);
    CHECK(accepted.code == kCall.code && accepted.margin && *accepted.margin >= 0);
    CHECK(accepted.margin == events.at(0).outcome.margin);
    CHECK(work.signatures.capacity() == capacity);
    receiver.finish(events);
    CHECK(receiver.work() == DecodeWork{});
    CHECK(receiver.work().signatures.capacity() == capacity);
}

// No candidate word passes the check. There is a pinned search, but no score.
ULTRA_TEST(unscoredSignatureReadingsArePresentWithoutAMargin) {
    const auto none = [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; };
    RobustReceiver receiver(sync::kWideChirp, std::span(&kCall, 1), none);
    receiver.setExpectation({.accepts = none, .known = {pinned(kCall)}}, 0);
    test::Transmission sent;
    for (int i = 0; i < 3; ++i)
        test::appendBlock(sent, kCall.modulation, kCall.code, 1.0, {0x12, 0x34, 0x56, 0x70});
    const auto heard = test::overTheAir(sent.audio, {});
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    const auto& work = receiver.work();
    CHECK(work.chirps == 3 && work.candidates == 3);
    CHECK(work.signatures.size() >= 3);
    CHECK(work.reads == 2 * work.signatures.size());
    for (const auto& reading : work.signatures)
        CHECK(reading.code == kCall.code && !reading.margin);
    const auto grown = work.signatures.capacity();
    receiver.push({}, events);
    CHECK(receiver.work() == DecodeWork{});
    CHECK(receiver.work().signatures.capacity() == grown);
}

}  // namespace ultra::rx
