// Golden decodes: the robust receiver's events on fixed noisy frames of every robust modem, pinned
// to literal values. A scenario's frames reach a receiver that expects a station's shapes, so each
// frame is read as every one of them (shortest first) until one decodes: the pins hold which
// frames decode, after how many passes, the receptions a decode joined, and every reading's soft
// bits through their mean information and the frame's carrier SNR.
//   Rounding moves a frame near its code's threshold: a Debug and a Release build (one fuses
// multiplies and adds, the other does not) read the same soft bits to 1e-8 and then decode
// 16-FSK frames that need passes in iterations up to two apart, now and then a pass apart. So the
// pins hold each frame's passes, not its iterations, the soft bits' sums match within
// kSoftTolerance, and each scenario's seed is one whose passes both builds agree on.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"
#include "sim/path.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

// The DATA frame's shape on robust rung `rung` (1-3).
RobustShape dataShape(std::uint8_t rung) {
    return robustDataShape(*rungOfCode(RungCode{rung}));
}

// Every shape a station's receiver expects: the control frames on 16-FSK and DBPSK, short and
// long, then the DATA frame on the three robust rungs (engine's stationShapes, which rx does not
// link).
std::vector<RobustShape> stationShapes() {
    std::vector<RobustShape> shapes;
    for (const Modulation m : {Modulation::Fsk16, Modulation::Dbpsk})
        for (const std::size_t bytes : {wire::kShortContentBytes, wire::kLongContentBytes})
            shapes.push_back({.modulation = m, .code = tx::controlCode(m, bytes)});
    for (const std::uint8_t rung : {std::uint8_t{1}, std::uint8_t{2}, std::uint8_t{3}})
        shapes.push_back(dataShape(rung));
    return shapes;
}

// fec's iterations per decode: a refused decode runs them all, so the reported chain's iterations
// tell its passes.
constexpr int kDecodeIterations = 16;

// One event as pinned: whether it decoded, the reported chain's passes, the receptions joined.
struct Pin {
    bool decoded;
    int passes;
    std::size_t copies;
    bool operator==(const Pin&) const = default;
};

// A scenario's events, and sums over every reading of a frame (the event's own and each refused
// shape's): its soft bits' mean information, and its carrier SNR where it heard any carrier.
struct Golden {
    std::vector<Pin> pins;
    double information;
    double carrier_snr_db;
};

// The sums' rounding apart between platforms: the soft bits' float FFTs (about 1e-6 relative per
// bin, 24-bit mantissas over log2(1024) stages) moved by fused multiply-adds, summed over about
// a hundred readings.
constexpr double kSoftTolerance = 1e-4;

void addReading(Golden& golden, double information, double carrier_snr_db) {
    golden.information += information;
    if (std::isfinite(carrier_snr_db)) golden.carrier_snr_db += carrier_snr_db;
}

// The events of `sent` heard over `air` by a receiver expecting a station's shapes and knowing
// `known` of the blocks of its size; every decoded block is one that was sent.
Golden receive(const Transmission& sent, const Air& air, std::vector<KnownBlock> known = {}) {
    const Heard heard = test::overTheAir(sent.audio, air);
    const std::vector<RobustShape> shapes = stationShapes();
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos), .known = std::move(known)},
                            0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    Golden golden{.pins = {}, .information = 0.0, .carrier_snr_db = 0.0};
    for (const RxEvent& event : events) {
        const bool decoded = event.kind == RxEventKind::FrameDecoded;
        bool sent_block = false;
        for (const std::vector<std::uint8_t>& info : sent.infos)
            sent_block = sent_block || info == event.info;
        CHECK(!decoded || sent_block);
        golden.pins.push_back(
            {.decoded = decoded,
             .passes = (event.outcome.iterations + kDecodeIterations - 1) / kDecodeIterations,
             .copies = event.copies});
        addReading(golden, event.evidence.bit_information, event.evidence.carrier_snr_db);
        for (const ShapeReading& reading : event.tried)
            addReading(golden, reading.bit_information, reading.carrier_snr_db);
    }
    return golden;
}

// The scenario's events against their pins; on a mismatch, the events as a literal.
void checkGolden(const Golden& actual, const Golden& expected) {
    const bool same = actual.pins == expected.pins &&
                      std::abs(actual.information - expected.information) <= kSoftTolerance &&
                      std::abs(actual.carrier_snr_db - expected.carrier_snr_db) <= kSoftTolerance;
    CHECK(same);
    if (same) return;
    std::printf("  {.pins = {");
    for (const Pin& pin : actual.pins)
        std::printf("{%s, %d, %zu}, ", pin.decoded ? "true" : "false", pin.passes, pin.copies);
    std::printf("},\n   .information = %.10f,\n   .carrier_snr_db = %.10f}\n", actual.information,
                actual.carrier_snr_db);
}

Transmission frames(const RobustShape& shape, std::uint64_t first_seed, std::size_t count) {
    Transmission sent;
    for (std::size_t f = 0; f < count; ++f)
        test::appendFrame(sent, shape.modulation, shape.code, 1.0, first_seed + f);
    return sent;
}

}  // namespace

// 16-FSK R1/4 DATA frames at -13.25 dB AWGN, under the single decode's floor: three decode after
// two or three passes, one is refused after every pass.
ULTRA_TEST(goldenQuarterRateFskOnAwgn) {
    const Golden actual = receive(frames(dataShape(1), 7100, 4), Air{.snr_db = -13.25, .seed = 6});
    checkGolden(actual, {.pins = {{true, 2, 1}, {true, 3, 1}, {false, 8, 1}, {true, 2, 1}},
                         .information = 1.6380670379,
                         .carrier_snr_db = -20.9976306017});
}

// 16-FSK R1/2 DATA frames at -10.75 dB AWGN.
ULTRA_TEST(goldenHalfRateFskOnAwgn) {
    const Golden actual = receive(frames(dataShape(2), 7200, 4), Air{.snr_db = -10.75, .seed = 2});
    checkGolden(actual, {.pins = {{true, 3, 1}, {true, 2, 1}, {true, 1, 1}, {true, 1, 1}},
                         .information = 2.0578341556,
                         .carrier_snr_db = 25.1759690994});
}

// 16-FSK R1/4 DATA frames on ITU Good at -12.5 dB.
ULTRA_TEST(goldenQuarterRateFskOnGood) {
    const Golden actual = receive(frames(dataShape(1), 7300, 4),
                                  Air{.snr_db = -12.5, .fading = sim::kItuGood, .seed = 4});
    checkGolden(actual, {.pins = {{true, 2, 1}, {true, 1, 1}, {false, 8, 1}, {true, 1, 1}},
                         .information = 1.4671538586,
                         .carrier_snr_db = -43.4228865316});
}

// DQPSK R1/4 DATA frames at -4.25 dB AWGN, the other CFO's reading on each refused one: on one air
// a frame decodes on its second pass, on another one is refused when a pass stops early.
ULTRA_TEST(goldenQuarterRateDqpskOnAwgn) {
    const Transmission sent = frames(dataShape(3), 7400, 4);
    checkGolden(receive(sent, Air{.snr_db = -4.25, .seed = 7}),
                {.pins = {{false, 1, 1}, {false, 1, 1}, {true, 2, 1}, {false, 1, 1}},
                 .information = 5.1017314479,
                 .carrier_snr_db = 14.3389528728});
    checkGolden(receive(sent, Air{.snr_db = -4.25, .seed = 8}),
                {.pins = {{false, 8, 1}, {false, 6, 1}, {false, 8, 1}, {false, 1, 1}},
                 .information = 6.0732413880,
                 .carrier_snr_db = 16.7761753730});
}

// DBPSK long control frames (a Connect's shape) at -6.75 dB AWGN: one decode each, unless the
// frame is refused and reported as a DATA shape.
ULTRA_TEST(goldenDbpskControlOnAwgn) {
    const RobustShape control{.modulation = Modulation::Dbpsk,
                              .code = tx::controlCode(Modulation::Dbpsk, wire::kLongContentBytes)};
    const Golden actual = receive(frames(control, 7500, 4), Air{.snr_db = -6.75, .seed = 5});
    checkGolden(actual, {.pins = {{false, 8, 1}, {true, 1, 1}, {false, 1, 1}, {false, 1, 1}},
                         .information = 4.0552341375,
                         .carrier_snr_db = -4.4307191460});
}

// One 16-FSK R1/4 DATA block sent twice at -15 dB AWGN to a receiver that knows its first eight
// bytes: each DATA shape runs its pinned chain and its free chain, and the second copy, joined
// with the first, decodes on its fourth pass.
ULTRA_TEST(goldenPinnedAndJoinedFsk) {
    const RobustShape shape = dataShape(1);
    Transmission sent;
    const std::vector<std::uint8_t> block = test::randomInfo(shape.code.info_bits / 8, 7600);
    for (int copy = 0; copy < 2; ++copy)
        test::appendBlock(sent, shape.modulation, shape.code, 1.0, block);
    KnownBlock known{.info_bits = shape.code.info_bits,
                     .values = block,
                     .mask = std::vector<std::uint8_t>(block.size(), 0)};
    for (std::size_t b = 0; b < 8; ++b)
        known.mask[b] = 0xFF;
    const Golden actual = receive(sent, Air{.snr_db = -15.0, .seed = 7}, {known});
    checkGolden(actual, {.pins = {{false, 8, 1}, {true, 4, 2}},
                         .information = 0.5156516700,
                         .carrier_snr_db = -42.9716114814});
}

}  // namespace ultra::rx
