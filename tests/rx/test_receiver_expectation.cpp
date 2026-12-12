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

test::Score received(const Transmission& sent, const Heard& heard, const Expectation& expected) {
    RobustReceiver receiver(sync::kWideChirp, kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    return test::score(sent, heard.delay, events);
}

// The engine's control shapes: short (160 info bits) and long (320), on 16-FSK and DBPSK.
std::vector<RobustShape> controlShapes() {
    std::vector<RobustShape> shapes;
    for (const Modulation modulation : {Modulation::Fsk16, Modulation::Dbpsk}) {
        for (const auto& [info, air] : {std::pair<std::size_t, std::size_t>{160, 648}, {320, 1296}})
            shapes.push_back(
                {.modulation = modulation,
                 .code = {.info_bits = info, .air_bits = phy::robustAirBits(modulation, air)}});
    }
    return shapes;
}

std::vector<const RxEvent*> decodes(const std::vector<RxEvent>& events) {
    std::vector<const RxEvent*> decoded;
    for (const RxEvent& event : events) {
        if (event.kind == RxEventKind::FrameDecoded) decoded.push_back(&event);
    }
    return decoded;
}

// One long 16-FSK frame heard at snr_db, expected with a template known in full that differs from
// it in its first byte when `changed`: nothing decodes by the long DBPSK frame's decision, then the
// frame decodes once, as itself.
void checkFullTemplate(double snr_db, std::uint8_t changed) {
    const std::vector<RobustShape> shapes = controlShapes();
    const fec::CodeSpec fsk16_long = shapes[1].code;
    const fec::CodeSpec dbpsk_long = shapes[3].code;
    Transmission sent;
    test::appendFrame(sent, Modulation::Fsk16, fsk16_long, 1.0, 500);
    std::vector<std::vector<std::uint8_t>> sealed = sent.infos;
    sealed.push_back(sent.infos[0]);
    sealed.back()[0] ^= changed;
    const KnownBlock full{.info_bits = fsk16_long.info_bits,
                          .values = sealed.back(),
                          .mask = std::vector<std::uint8_t>(fsk16_long.info_bits / 8, 0xFF)};
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = snr_db});
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sealed));
    receiver.setExpectation({.accepts = test::sentBlocks(sealed), .known = {full}}, 0);
    // A second past the long DBPSK frame's decision; the 16-FSK frame runs 3.4 s longer.
    const std::size_t dbpsk_decided =
        sent.frame_starts[0] + heard.delay +
        2 * static_cast<std::size_t>(sync::sweepSpacingSamples(sync::kWideChirp)) +
        phy::robustSymbols(Modulation::Dbpsk, dbpsk_long.air_bits) * phy::kRobustSymbolSamples +
        static_cast<std::size_t>(receiver.decisionLag()) + static_cast<std::size_t>(kSampleRateHz);
    std::vector<RxEvent> events;
    receiver.push(std::span(heard.audio).first(dbpsk_decided), events);
    CHECK(decodes(events).empty());
    receiver.push(std::span(heard.audio).subspan(dbpsk_decided), events);
    receiver.finish(events);
    const test::Score score = test::score(sent, heard.delay, events);
    CHECK(score.decoded == 1 && score.joined == 0 && score.unmatched == 0);
}

}  // namespace

// A block known in full (a sealed template, its CRC included) leaves the acceptance nothing to
// refuse, so it is no constraint. A long 16-FSK frame it matches, or that differs from it in one
// byte (a retry's sequence number; wire's CRC would pass both), is not taken for the long DBPSK
// frame whose shorter span arrives first: it decodes once whole, as itself. Pinned, it was: at
// -12 dB the DBPSK attempt took the template (wrong modulation, and the template's bytes); at
// 10 dB the 16-FSK decode returned the template's bytes for the changed frame.
ULTRA_TEST(aBlockKnownInFullDecodesNothingEarly) {
    for (const double snr_db : {-12.0, 10.0}) {
        checkFullTemplate(snr_db, 0);
        checkFullTemplate(snr_db, 1);
    }
}

// A frame whose 248 of 320 bits the station knows (a ConnectAck awaited by its caller: all but its
// five field bytes and the CRC) decodes below its floor: half of 20 such 16-FSK frames decode at
// -12.7 dB free and -14.1 dB known, 1.4 dB (1.2-1.5 over seeds 1-6; docs/design/rx.md).
ULTRA_TEST(knownBitsDecodeTheExpectedFrameBelowItsFloor) {
    const Transmission sent = expectedFrames(20);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -13.0, .seed = 11});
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
    test::appendFrame(sent, Modulation::Fsk16, kLong, 1.0, 400);
    test::appendFrame(sent, Modulation::Fsk16, kLong, 1.0, 401);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const std::vector<std::uint8_t> other(sent.infos[0].size(),
                                          0x5A);  // known bits of neither frame
    const test::Score score =
        received(sent, heard, {.accepts = test::sentBlocks(sent.infos), .known = {knownOf(other)}});
    CHECK(score.decoded == 2 && score.joined == 0 && score.unmatched == 0);
}

}  // namespace ultra::rx
