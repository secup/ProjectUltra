#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "phy/robust.hpp"
#include "phy/symbol_grid.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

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
    KnownBlock known{.info_bits = kLong.info_bits, .values = block, .mask = {}};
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
    const KnownBlock full{.info_bits = kLong.info_bits,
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

}  // namespace ultra::rx
