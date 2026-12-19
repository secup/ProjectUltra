#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "fec/rs16.hpp"
#include "phy/robust.hpp"
#include "phy/symbol_grid.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/known_block.hpp"
#include "wire/station.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

constexpr fec::CodeSpec kLong = test::kLongControl.code;
constexpr std::array<RobustShape, 1> kShapes{{{.modulation = Modulation::Spread, .code = kLong}}};

// The bytes a caller awaiting its ConnectAck does not know: the five field bytes and the CRC
// (wire::knownConnectAck's mask: 248 of 320 bits known).
constexpr std::array<std::size_t, 9> kUnknownBytes{19, 20, 21, 22, 23, 36, 37, 38, 39};

// What a station knows of `block`: every byte but kUnknownBytes.
KnownBlock knownOf(const std::vector<std::uint8_t>& block) {
    KnownBlock known{.code = kLong, .values = block, .mask = {}};
    known.mask.assign(block.size(), 0xFF);
    for (const std::size_t unknown : kUnknownBytes) {
        known.mask[unknown] = 0x00;
        known.values[unknown] = 0x00;
    }
    return known;
}

// `count` long spread frames that share every byte but kUnknownBytes (one pair's ConnectAcks,
// their fields and CRC differing).
Transmission expectedFrames(std::size_t count) {
    Transmission sent;
    const std::vector<std::uint8_t> shared = test::randomInfo(kLong.info_bits / 8, 300);
    for (std::size_t i = 0; i < count; ++i) {
        std::vector<std::uint8_t> info = shared;
        const std::vector<std::uint8_t> fields = test::randomInfo(info.size(), 301 + i);
        for (const std::size_t unknown : kUnknownBytes)
            info[unknown] = fields[unknown];
        test::appendBlock(sent, Modulation::Spread, kLong, 1.0, std::move(info));
    }
    return sent;
}

test::Score received(const Transmission& sent, const Heard& heard, const Expectation& expected) {
    RobustReceiver receiver(sync::kWideChirp, kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    return test::score(sent, heard.delay, events);
}

std::vector<const RxEvent*> decodes(const std::vector<RxEvent>& events) {
    std::vector<const RxEvent*> decoded;
    for (const RxEvent& event : events) {
        if (event.kind == RxEventKind::FrameDecoded) decoded.push_back(&event);
    }
    return decoded;
}

// The alternate DQPSK hypothesis has the same information size as CONNECT but a shorter
// span. Even knowing the entire template must not make that earlier reading acceptable.
void checkFullTemplate(double snr_db, std::uint8_t changed) {
    constexpr RobustShape kAlternate{.modulation = Modulation::Dqpsk,
                                     .code = {.info_bits = 320, .air_bits = 1296}};
    constexpr std::array kWithAlternate{test::kShortControl, test::kLongControl, kAlternate};
    Transmission sent;
    test::appendFrame(sent, Modulation::Spread, kLong, 1.0, 500);
    std::vector<std::vector<std::uint8_t>> sealed = sent.infos;
    sealed.push_back(sent.infos[0]);
    sealed.back()[0] ^= changed;
    const KnownBlock full{.code = kLong,
                          .values = sealed.back(),
                          .mask = std::vector<std::uint8_t>(kLong.info_bits / 8, 0xFF)};
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = snr_db});
    RobustReceiver receiver(sync::kWideChirp, kWithAlternate, test::sentBlocks(sealed));
    receiver.setExpectation({.accepts = test::sentBlocks(sealed), .known = {full}}, 0);
    // A second past the shorter hypothesis, still inside the spread frame.
    const std::size_t early =
        sent.frame_starts[0] + heard.delay +
        2 * static_cast<std::size_t>(sync::sweepSpacingSamples(sync::kWideChirp)) +
        phy::robustSymbols(kAlternate.modulation, kAlternate.code.air_bits) *
            phy::kRobustSymbolSamples +
        static_cast<std::size_t>(receiver.decisionLag()) + static_cast<std::size_t>(kSampleRateHz);
    std::vector<RxEvent> events;
    receiver.push(std::span(heard.audio).first(early), events);
    CHECK(decodes(events).empty());
    receiver.push(std::span(heard.audio).subspan(early), events);
    receiver.finish(events);
    const test::Score score = test::score(sent, heard.delay, events);
    CHECK(score.decoded == 1 && score.joined == 0 && score.unmatched == 0);
}

}  // namespace

// A block known in full (a sealed template, its CRC included) leaves the acceptance nothing to
// refuse. A matching frame and one differing by a byte must both decode once as themselves.
ULTRA_TEST(aBlockKnownInFullDecodesNothingEarly) {
    for (const double snr_db : {-12.0, 10.0}) {
        checkFullTemplate(snr_db, 0);
        checkFullTemplate(snr_db, 1);
    }
}

// A frame whose 248 of 320 bits the station knows (a ConnectAck awaited by its caller: all but its
// five field bytes and the CRC) must gain from the known bits near the spread decoder's floor.
ULTRA_TEST(knownBitsDecodeTheExpectedFrameBelowItsFloor) {
    const Transmission sent = expectedFrames(20);
    // The call gate's 7.3 Hz dial error. At -16 dB on AWGN the free long spread
    // frame decoded 113 of 500 times in the control comparison (67f2b434).
    const Heard heard =
        test::overTheAir(sent.audio, Air{.snr_db = -16.0, .dial_offset_hz = 7.3, .seed = 11});
    const Acceptance accepts = test::sentBlocks(sent.infos);
    const test::Score free = received(sent, heard, {.accepts = accepts, .known = {}});
    const test::Score known =
        received(sent, heard, {.accepts = accepts, .known = {knownOf(sent.infos[0])}});
    CHECK(free.decoded <= 6);
    CHECK(known.decoded >= 18);
    CHECK(free.unmatched == 0 && known.unmatched == 0);
}

// A frame of the known block's size that is not the expected one (a crossed Connect where a
// ConnectAck is awaited) still decodes: the pinned decode fails its CRC and the free one is tried.
ULTRA_TEST(aFrameThatIsNotTheExpectedOneStillDecodes) {
    Transmission sent;
    test::appendFrame(sent, Modulation::Spread, kLong, 1.0, 400);
    test::appendFrame(sent, Modulation::Spread, kLong, 1.0, 401);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const std::vector<std::uint8_t> other(sent.infos[0].size(),
                                          0x5A);  // known bits of neither frame
    const test::Score score =
        received(sent, heard, {.accepts = test::sentBlocks(sent.infos), .known = {knownOf(other)}});
    CHECK(score.decoded == 2 && score.joined == 0 && score.unmatched == 0);
}

namespace {

// The Pi 5 spread row (rx.md, Decode costs per modem).
constexpr RobustReadCosts kReplyCosts{.read = 13'838, .pass = 785};

struct ShortReply {
    std::vector<std::uint8_t> info;
    KnownBlock known;
};

struct ReplyCheck {
    std::size_t reads;
    bool decoded;
};

ShortReply replyFor(fec::CodeSpec code, std::uint16_t seq) {
    const auto callee = wire::makeCallsign("W1AW").value_or(wire::Callsign{});
    const wire::ControlFrame frame{
        seq,
        wire::hashCallsign(callee),
        {1},
        wire::ShortConnectAck{RungCode{1}, 1, 0.0F, wire::ChannelVerdict::Unmeasured, 170}};
    std::array<std::uint8_t, wire::kShortContentBytes> content{};
    wire::packControl(frame, content);
    const auto key = wire::controlKey(frame, wire::callsignKey(callee));
    std::vector<std::uint8_t> info(wire::kShortBlockBytes);
    wire::sealInfoBlock(content, key, info);
    // Frame 4's header and two padding bytes (wire.md, Known bits).
    std::array<std::uint8_t, wire::kShortContentBytes> mask{};
    std::fill_n(mask.begin(), wire::kHeadBytes, std::uint8_t{0xFF});
    mask[14] = mask[15] = 0xFF;
    auto pins = wire::knownBlock(content, mask, key);
    return {std::move(info), {code, std::move(pins.values), std::move(pins.mask)}};
}

// Admit exactly the sealed block sent, even when the supplied pins predict another sequence.
// Isolate the selected shape so every read of it, including a join, is counted.
void checkReplies(const Transmission& sent, const Heard& heard, const KnownBlock& known,
                  SampleTime budget, ReplyCheck expected) {
    const auto accepts = test::sentBlocks(sent.infos);
    const auto lag = tx::signatureSamples(Band::Wide, wire::SignatureKind::Call);
    RobustReceiver receiver(sync::kWideChirp, std::span(sent.shapes).first(1), accepts, lag);
    const ReadBudget costs{.decode_bound = budget, .robust = sameForEveryModem(kReplyCosts)};
    receiver.setExpectation({.accepts = accepts, .known = {known}, .read_budget = costs}, 0);
    std::vector<RxEvent> events;
    const auto by =
        sent.audio.size() + heard.delay + static_cast<std::size_t>(receiver.decisionLag());
    receiver.push(std::span(heard.audio).first(by), events);
    const auto& work = receiver.work();
    CHECK(work.chirps == sent.infos.size() && work.candidates == sent.infos.size());
    CHECK(work.reads == expected.reads && work.rereads == 0);
    CHECK(events.size() == sent.infos.size());
    for (const auto& event : events) {
        CHECK(event.kind ==
              (expected.decoded ? RxEventKind::FrameDecoded : RxEventKind::FrameFailed));
        CHECK(expected.decoded ? event.info == sent.infos.front() : event.info.empty());
    }
}

}  // namespace

ULTRA_TEST(aRequiredShortReplyUsesOneDecodeEvenOnRefusal) {
    for (const auto& code : tx::kShortCallCodes) {
        auto sent_reply = replyFor(code.spec, 1);
        Transmission sent;
        test::appendBlock(sent, tx::kControlModulation, code.spec, 1.0, sent_reply.info);
        const Heard heard = test::overTheAir(sent.audio, Air{});
        sent_reply.known.scope = KnownBlock::Scope::Required;
        checkReplies(sent, heard, sent_reply.known, kReplyCosts.read, {1, true});
        auto other = replyFor(code.spec, 2).known;
        checkReplies(sent, heard, other, kReplyCosts.read, {2, true});
        other.scope = KnownBlock::Scope::Required;
        checkReplies(sent, heard, other, kReplyCosts.read, {1, false});
    }
}

ULTRA_TEST(aJoinedRequiredReplyAlsoKeepsItsPins) {
    for (const auto& code : tx::kShortCallCodes) {
        const auto reply = replyFor(code.spec, 1);
        Transmission sent;
        for (int copy = 0; copy < 2; ++copy)
            test::appendBlock(sent, tx::kControlModulation, code.spec, 1.0, reply.info);
        const Heard heard = test::overTheAir(sent.audio, Air{});
        auto other = replyFor(code.spec, 2).known;
        other.scope = KnownBlock::Scope::Required;
        // Two refused readings. Exactly one extra pass buys one constrained join.
        checkReplies(sent, heard, other, kReplyCosts.read, {2, false});
        checkReplies(sent, heard, other, kReplyCosts.read + kReplyCosts.pass, {3, false});
    }
}

// A signature (fec/rs16.hpp) decodes only with its station's hash known. A receiver awaiting a call
// reads it at its code; awaiting none, it never reads that shape (no event at the code), and the
// control frame after it decodes as before.
ULTRA_TEST(aSignatureIsReadOnlyWhileItsHashIsKnown) {
    constexpr RobustShape kCall{.modulation = Modulation::Spread, .code = fec::kCallSignatureCode};
    constexpr std::array kWithCall{kCall, test::kLongControl};
    Transmission sent;
    test::appendBlock(sent, Modulation::Spread, kCall.code, 1.0, {0x12, 0x34, 0x56, 0x70});
    test::appendFrame(sent, Modulation::Spread, kLong, 1.0, 402);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const Acceptance accepts = test::sentBlocks(sent.infos);
    const KnownBlock hash{
        .code = kCall.code, .values = {0x12, 0x34, 0x56, 0x00}, .mask = {0xFF, 0xFF, 0xFF, 0x00}};
    for (const bool awaited : {true, false}) {
        RobustReceiver receiver(sync::kWideChirp, kWithCall, accepts);
        receiver.setExpectation(
            {.accepts = accepts, .known = awaited ? std::vector{hash} : std::vector<KnownBlock>{}},
            0);
        std::vector<RxEvent> events;
        receiver.push(heard.audio, events);
        receiver.finish(events);
        const test::Score score = test::score(sent, heard.delay, events);
        CHECK(score.decoded == (awaited ? std::size_t{2} : std::size_t{1}));
        CHECK(score.unmatched == 0);
        const bool read = std::ranges::any_of(
            events, [](const RxEvent& event) { return event.code == fec::kCallSignatureCode; });
        CHECK(read == awaited);
    }
}

// A station that answers a short call bounds its detector's report lag (the engine's
// session::maxReportLag). A signature's event then comes by the signature's own end plus its read's
// tail and decisionLag(), because the bounded lag is shorter than the frame. With the default lag
// (2.74 s), the chirp's report alone passes the 2.12 s signature's end.
ULTRA_TEST(aBoundedReceiverDecodesASignatureByItsEnd) {
    constexpr RobustShape kCall{.modulation = Modulation::Spread, .code = fec::kCallSignatureCode};
    constexpr std::array kWithCall{kCall, test::kLongControl};
    Transmission sent;
    test::appendBlock(sent, Modulation::Spread, kCall.code, 1.0, {0x12, 0x34, 0x56, 0x70});
    const std::size_t frame = sent.audio.size() - sent.frame_starts[0];
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const std::size_t due = sent.frame_starts[0] + heard.delay + frame + test::firstReadTail(kCall);
    const Acceptance accepts = test::sentBlocks(sent.infos);
    const KnownBlock hash{
        .code = kCall.code, .values = {0x12, 0x34, 0x56, 0x00}, .mask = {0xFF, 0xFF, 0xFF, 0x00}};
    const std::optional<SampleTime> bound =
        sync::ChirpDetector::reportLagWithin(sync::kWideChirp, static_cast<SampleTime>(frame));
    CHECK(bound.has_value());
    for (const bool bounded : {true, false}) {
        RobustReceiver receiver(sync::kWideChirp, kWithCall, accepts,
                                bounded ? bound : std::nullopt);
        CHECK(!bounded || receiver.chirpReportLag() == bound);
        receiver.setExpectation({.accepts = accepts, .known = {hash}}, 0);
        std::vector<RxEvent> events;
        const std::size_t pushed = due + static_cast<std::size_t>(receiver.decisionLag());
        receiver.push(std::span(heard.audio).first(pushed), events);
        CHECK(test::score(sent, heard.delay, events).decoded == (bounded ? 1U : 0U));
    }
}

}  // namespace ultra::rx
