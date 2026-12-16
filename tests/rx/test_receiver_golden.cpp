// Golden decodes: the robust receiver's events on fixed noisy frames of every robust modem, pinned
// to literal values. A scenario's frames reach a receiver that expects a station's shapes, so each
// frame is read as every one of them (shortest first) until one decodes: the pins hold which
// frames decode, after how many passes, the receptions a decode joined, and every reading's soft
// bits through their mean information and the frame's carrier SNR.
//   Another platform reads the same soft bits only to its rounding: its float FFTs (about 1e-6
// relative a bin), fused multiply-adds, and its exp, log and cos in their last bits. A frame near
// its code's threshold may then decode on another pass, or not at all (a Debug and a Release build
// on one Mac read the soft bits equal to 1e-8 and decoded 16-FSK frames a pass apart; MSVC failed
// three 16-FSK scenarios on bit-identical audio). So every scenario is heard again with each
// sample moved by a relative kPerturbation, ten times the FFT's rounding, and every hearing must
// give its pins (checked on every platform, so a fragile pin fails everywhere and not only where
// the rounding happens to fall): which frames decode and the copies joined always, a frame's
// passes only where no hearing moves them (`{}` where one does). The test hears each scenario
// kPerturbations times. Its seeds and pass pins were picked on the Mac over 64 hearings: a pin
// none of 64 moves moves in under 3/64 of hearings (95 %), while a pass count near the threshold
// moves in 1 to 70 % of them, and four hearings passed pins that 64 then moved. Each seed is one
// whose decodes none of the 64 moves. Passes, not iterations (a pass's iterations move first);
// the soft bits' sums match within kSoftTolerance.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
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

// One event as pinned: whether it decoded, the reported chain's passes (`{}`: not pinned), the
// receptions joined.
struct Pin {
    bool decoded;
    std::optional<int> passes;
    std::size_t copies;
};

// Whether heard events `heard` give the pins `pinned`.
bool fits(const std::vector<Pin>& heard, const std::vector<Pin>& pinned) {
    if (heard.size() != pinned.size()) return false;
    for (std::size_t e = 0; e < heard.size(); ++e) {
        const Pin& pin = pinned[e];
        if (heard[e].decoded != pin.decoded || heard[e].copies != pin.copies) return false;
        if (pin.passes && heard[e].passes != pin.passes) return false;
    }
    return true;
}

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

// A sample's relative move in a perturbed hearing (the soft bits move by about as much: a bin's
// energy follows its samples'), ten times the float FFT's rounding; and the hearings a run checks,
// a guard against grossly fragile pins (the pins were picked over 64, above).
constexpr double kPerturbation = 1e-5;
constexpr std::uint64_t kPerturbations = 4;

// The heard audio with each sample moved by a relative kPerturbation times a Gaussian draw.
std::vector<float> perturbed(std::span<const float> audio, std::uint64_t seed) {
    sim::Random random(seed);
    std::vector<float> moved(audio.begin(), audio.end());
    for (float& sample : moved)
        sample = static_cast<float>(sample * (1.0 + kPerturbation * random.gaussian()));
    return moved;
}

// The events of `audio` (`sent` over the air) by a receiver expecting a station's shapes and
// knowing `known` of the blocks of its size; every decoded block is one that was sent.
Golden eventsOf(const Transmission& sent, std::span<const float> audio,
                const std::vector<KnownBlock>& known) {
    const std::vector<RobustShape> shapes = stationShapes();
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos), .known = known}, 0);
    std::vector<RxEvent> events;
    receiver.push(audio, events);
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

// A scenario's events as heard, and its events' pins in each perturbed hearing.
struct Hearings {
    Golden heard;
    std::vector<std::vector<Pin>> perturbed;
};

// The events of `sent` heard over `air`, as is and perturbed.
Hearings receive(const Transmission& sent, const Air& air,
                 const std::vector<KnownBlock>& known = {}) {
    const Heard heard = test::overTheAir(sent.audio, air);
    Hearings hearings{.heard = eventsOf(sent, heard.audio, known), .perturbed = {}};
    for (std::uint64_t p = 1; p <= kPerturbations; ++p)
        hearings.perturbed.push_back(eventsOf(sent, perturbed(heard.audio, p), known).pins);
    return hearings;
}

// The events as heard, each one's passes kept only where every perturbed hearing gives them.
std::vector<Pin> stablePins(const Hearings& hearings) {
    std::vector<Pin> pins = hearings.heard.pins;
    for (const std::vector<Pin>& other : hearings.perturbed)
        for (std::size_t e = 0; e < std::min(pins.size(), other.size()); ++e)
            if (other[e].passes != pins[e].passes) pins[e].passes.reset();
    return pins;
}

// The pins every hearing could hold, as a literal; whether a perturbed hearing moved a decode.
void printPins(const Hearings& hearings) {
    const std::vector<Pin> pins = stablePins(hearings);
    std::printf("  {.pins = {");
    for (const Pin& pin : pins) {
        std::printf("{%s, ", pin.decoded ? "true" : "false");
        if (pin.passes)
            std::printf("%d, %zu}, ", *pin.passes, pin.copies);
        else
            std::printf("{}, %zu}, ", pin.copies);
    }
    std::printf("},\n   .information = %.10f,\n   .carrier_snr_db = %.10f}\n",
                hearings.heard.information, hearings.heard.carrier_snr_db);
    bool settled = true;
    for (const std::vector<Pin>& other : hearings.perturbed)
        settled = fits(other, pins) && settled;
    if (!settled) std::printf("  a perturbed hearing moves a decode: pick another seed\n");
}

// The scenario's hearings against their pins, and its soft bits' sums as heard; on a mismatch,
// the pins every hearing could hold.
void checkGolden(const Hearings& actual, const Golden& expected) {
    const Golden& heard = actual.heard;
    bool same = fits(heard.pins, expected.pins) &&
                std::abs(heard.information - expected.information) <= kSoftTolerance &&
                std::abs(heard.carrier_snr_db - expected.carrier_snr_db) <= kSoftTolerance;
    for (const std::vector<Pin>& other : actual.perturbed)
        same = fits(other, expected.pins) && same;
    CHECK(same);
    if (!same) printPins(actual);
}

Transmission frames(const RobustShape& shape, std::uint64_t first_seed, std::size_t count) {
    Transmission sent;
    for (std::size_t f = 0; f < count; ++f)
        test::appendFrame(sent, shape.modulation, shape.code, 1.0, first_seed + f);
    return sent;
}

}  // namespace

// Rung 1's DATA frames (the spread modem) at -16.25 dB AWGN, near its single decode's floor: each
// decodes, one on its second pass and one on a pass that perturbation moves.
ULTRA_TEST(goldenSpreadOnAwgn) {
    const Hearings actual =
        receive(frames(dataShape(1), 7100, 4), Air{.snr_db = -16.25, .seed = 4});
    checkGolden(actual, {.pins = {{true, 2, 1}, {true, {}, 1}, {true, 1, 1}, {true, 1, 1}},
                         .information = 1.0827895826,
                         .carrier_snr_db = 3.0341541520});
}

// Rung 2's DATA frames (the spread modem, R3/7) at -13 dB AWGN, near its single decode's floor:
// two refused after their eight passes, one decoded at once and one on its second pass.
ULTRA_TEST(goldenHalfSlotSpreadOnAwgn) {
    const Hearings actual = receive(frames(dataShape(2), 7200, 4), Air{.snr_db = -13.0, .seed = 1});
    checkGolden(actual, {.pins = {{false, 8, 1}, {false, 8, 1}, {true, 1, 1}, {true, 2, 1}},
                         .information = 3.2110854151,
                         .carrier_snr_db = -92.4586816910});
}

// Rung 1's DATA frames (the spread modem) on ITU Good at -13.5 dB: three decode at once, the last
// is refused after its eight passes.
ULTRA_TEST(goldenSpreadOnGood) {
    const Hearings actual = receive(frames(dataShape(1), 7300, 4),
                                    Air{.snr_db = -13.5, .fading = sim::kItuGood, .seed = 2});
    checkGolden(actual, {.pins = {{true, 1, 1}, {true, 1, 1}, {true, 1, 1}, {false, 8, 1}},
                         .information = 1.7918321552,
                         .carrier_snr_db = -32.8919778782});
}

// DQPSK R1/4 DATA frames at -4.25 dB AWGN, the other CFO's reading on each refused one: on one air
// a frame decodes on its second pass, on another two are refused when their passes stop early. A
// refused frame no burst names is reported as the shape it read with most carrier SNR, each on its
// own modem's scale (rx.md, Open): here DBPSK's short control frame, and on the second air rung 2's
// spread shape (1.69 dB against DQPSK's own 1.64).
ULTRA_TEST(goldenQuarterRateDqpskOnAwgn) {
    const Transmission sent = frames(dataShape(3), 7400, 4);
    checkGolden(receive(sent, Air{.snr_db = -4.25, .seed = 199}),
                {.pins = {{true, 2, 1}, {false, 1, 1}, {true, 1, 1}, {false, 1, 1}},
                 .information = 3.8802403815,
                 .carrier_snr_db = 0.7868714941});
    checkGolden(receive(sent, Air{.snr_db = -4.25, .seed = 193}),
                {.pins = {{false, 8, 1}, {false, 3, 1}, {true, 1, 1}, {false, 7, 1}},
                 .information = 4.8899442470,
                 .carrier_snr_db = 2.4812670959});
}

// DBPSK long control frames (a Connect's shape) at -6.75 dB AWGN: one decode each, unless the
// frame is refused and reported as a DATA shape.
ULTRA_TEST(goldenDbpskControlOnAwgn) {
    const RobustShape control{.modulation = Modulation::Dbpsk,
                              .code = tx::controlCode(Modulation::Dbpsk, wire::kLongContentBytes)};
    const Hearings actual = receive(frames(control, 7500, 4), Air{.snr_db = -6.75, .seed = 5});
    checkGolden(actual, {.pins = {{false, 8, 1}, {true, 1, 1}, {false, 1, 1}, {false, 1, 1}},
                         .information = 4.1912949592,
                         .carrier_snr_db = -25.2942669269});
}

// One rung-1 DATA block (the spread modem) sent twice at -17.5 dB AWGN, under its floor, to a
// receiver that knows its first eight bytes: each DATA shape runs its pinned chain and its free
// chain, the first copy is refused after its eight passes, and the second, joined with it,
// decodes on its first.
ULTRA_TEST(goldenPinnedAndJoinedSpread) {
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
    const Hearings actual = receive(sent, Air{.snr_db = -17.5, .seed = 1}, {known});
    checkGolden(actual, {.pins = {{false, 8, 1}, {true, 1, 2}},
                         .information = 0.8132430414,
                         .carrier_snr_db = -43.5200811735});
}

}  // namespace ultra::rx
