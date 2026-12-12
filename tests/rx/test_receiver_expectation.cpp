#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

constexpr fec::CodeSpec kLong{.info_bits = 320, .air_bits = 1296};
constexpr std::array<RobustShape, 1> kShapes{{{.modulation = Modulation::Fsk16, .code = kLong}}};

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

// `count` long 16-FSK frames that share every byte but kUnknownBytes (one pair's ConnectAcks,
// their fields and CRC differing).
Transmission expectedFrames(std::size_t count) {
    Transmission sent;
    const std::vector<std::uint8_t> shared = test::randomInfo(kLong.info_bits / 8, 300);
    for (std::size_t i = 0; i < count; ++i) {
        std::vector<std::uint8_t> info = shared;
        const std::vector<std::uint8_t> fields = test::randomInfo(info.size(), 301 + i);
        for (const std::size_t unknown : kUnknownBytes)
            info[unknown] = fields[unknown];
        test::appendBlock(sent, Modulation::Fsk16, kLong, 1.0, std::move(info));
    }
    return sent;
}

std::size_t decodedCount(const Heard& heard, const Expectation& expected) {
    RobustReceiver receiver(sync::kWideChirp, kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    std::size_t decoded = 0;
    for (const RxEvent& event : events)
        decoded += event.kind == RxEventKind::FrameDecoded ? 1 : 0;
    return decoded;
}

}  // namespace

// A frame whose 248 of 320 bits the station knows (a ConnectAck awaited by its caller: all but its
// five field bytes and the CRC) decodes below its floor. Measured, 20 such 16-FSK frames: -13 dB
// 2 free vs 20 known, -14 dB 0 vs 12; about 1.5 dB at half the frames (fec alone gains 2.6 dB: the
// chirp's detection runs out near -15 dB).
ULTRA_TEST(knownBitsDecodeTheExpectedFrameBelowItsFloor) {
    const Transmission sent = expectedFrames(20);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -13.0, .seed = 11});
    const Acceptance accepts = test::sentBlocks(sent.infos);
    CHECK(decodedCount(heard, {.accepts = accepts, .known = {}}) <= 6);
    CHECK(decodedCount(heard, {.accepts = accepts, .known = {knownOf(sent.infos[0])}}) >= 18);
}

// A frame of the known block's size that is not the expected one (a crossed Connect where a
// ConnectAck is awaited) still decodes: the pinned decode fails its CRC and the free one is tried.
ULTRA_TEST(aFrameThatIsNotTheExpectedOneStillDecodes) {
    Transmission sent;
    test::appendFrame(sent, Modulation::Fsk16, kLong, 1.0, 400);
    test::appendFrame(sent, Modulation::Fsk16, kLong, 1.0, 401);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const std::vector<std::uint8_t> other(sent.infos[0].size(),
                                          0x5A);  // known bits of neither frame
    CHECK(decodedCount(heard,
                       {.accepts = test::sentBlocks(sent.infos), .known = {knownOf(other)}}) == 2);
}

}  // namespace ultra::rx
