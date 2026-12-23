// The robust-modem table through the receiver: rx reaches every modem through its entry alone
// (docs/design/rx.md, Robust modems), so each table modem's frame decodes, and the receiver's
// contracts hold for it, a modem whose read searches past its frame's end (its tail) included.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "phy/robust.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

// Each table modem's shape for a 160-bit block: the fewest whole symbols of 648 air bits or more
// that fec codes (a whole number of bytes).
std::vector<RobustShape> tableShapes() {
    std::vector<RobustShape> shapes;
    for (const phy::RobustModem& modem : phy::robustModems(Band::Wide)) {
        std::size_t air_bits = modem.air_bits(648);
        while (air_bits % 8 != 0)
            air_bits = modem.air_bits(air_bits + 1);
        shapes.push_back(
            {.modulation = modem.modulation, .code = {.info_bits = 160, .air_bits = air_bits}});
    }
    return shapes;
}

// One frame of each shape, a second of silence before each.
Transmission framesOf(std::span<const RobustShape> shapes, std::uint64_t seed) {
    Transmission sent;
    for (std::size_t i = 0; i < shapes.size(); ++i)
        test::appendFrame(sent, shapes[i].modulation, shapes[i].code, 1.0, seed + i);
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    return sent;
}

std::vector<RxEvent> receive(const Transmission& sent, std::span<const float> audio,
                             std::span<const RobustShape> shapes, std::size_t chunk) {
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    for (std::size_t at = 0; at < audio.size(); at += chunk)
        receiver.push(audio.subspan(at, std::min(chunk, audio.size() - at)), events);
    receiver.finish(events);
    return events;
}

std::size_t decodedCount(const std::vector<RxEvent>& events) {
    return static_cast<std::size_t>(std::ranges::count_if(
        events, [](const RxEvent& event) { return event.kind == RxEventKind::FrameDecoded; }));
}

}  // namespace

// Every table modem's frame decodes at its chirp's start and CFO, and the events are the same
// whatever the pushes' sizes: a read waits for its tail, so it never reads a stream cut short.
ULTRA_TEST(everyTableModemDecodesAtAnyPushSize) {
    const std::vector<RobustShape> shapes = tableShapes();
    const Transmission sent = framesOf(shapes, 10);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const std::vector<RxEvent> whole = receive(sent, heard.audio, shapes, heard.audio.size());
    CHECK(whole.size() == shapes.size());
    for (std::size_t i = 0; i < whole.size() && i < shapes.size(); ++i) {
        CHECK(whole[i].kind == RxEventKind::FrameDecoded);
        CHECK(whole[i].modulation == shapes[i].modulation);
        CHECK(whole[i].info == sent.infos[i]);
        const auto truth = static_cast<double>(sent.frame_starts[i] + heard.delay);
        CHECK_NEAR(static_cast<double>(whole[i].evidence.start), truth, 2.0);
        CHECK_NEAR(whole[i].evidence.cfo_hz, 37.0, 0.1);
    }
    for (const std::size_t chunk : {std::size_t{1}, std::size_t{777}}) {
        const std::vector<RxEvent> pieces = receive(sent, heard.audio, shapes, chunk);
        CHECK(pieces.size() == whole.size());
        for (std::size_t i = 0; i < pieces.size() && i < whole.size(); ++i) {
            CHECK(pieces[i].kind == whole[i].kind);
            CHECK(pieces[i].info == whole[i].info);
            CHECK(pieces[i].evidence.start == whole[i].evidence.start);
            CHECK(pieces[i].evidence.cfo_hz == whole[i].evidence.cfo_hz);
        }
    }
}

// A lone frame of every table modem, expected as a burst of one, has its last event by its end
// plus closureLag: the bound holds the widest read's tail.
ULTRA_TEST(everyTableModemsLoneFrameClosesByItsLag) {
    const std::vector<RobustShape> shapes = tableShapes();
    const SampleTime chirp = 2 * sync::sweepSpacingSamples(sync::kWideChirp);
    for (std::size_t i = 0; i < shapes.size(); ++i) {
        const Transmission sent = framesOf(std::span(shapes).subspan(i, 1), 20);
        const Heard heard = test::overTheAir(sent.audio, Air{.seed = 2 + i});
        RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
        const BurstExpectation burst{.member = shapes[i], .members = 1};
        receiver.setExpectation(
            {.accepts = test::sentBlocks(sent.infos), .known = {}, .burst = burst}, 0);
        const SampleTime end = static_cast<SampleTime>(sent.frame_starts[0] + heard.delay) + chirp +
                               frameSamples(shapes[i]);
        const auto by = static_cast<std::size_t>(end + receiver.closureLag(burst));
        std::vector<RxEvent> events;
        receiver.push(std::span(heard.audio).first(by), events);
        CHECK(events.size() == 1);
        for (const RxEvent& event : events)
            CHECK(event.last && event.kind == RxEventKind::FrameDecoded);
    }
}

// A fresh receiver knows nothing of the cards' clocks, so a read that searches the drift searches
// the plausible pair. Rung 1's block on the spread modem (2240 air bits, 10.24 s) through a card
// 250 ppm fast and one 250 ppm slow, 123 samples over the frame, five of its chips, decodes.
ULTRA_TEST(aFreshReceiverReadsAcrossThePlausibleClockPair) {
    const std::array<RobustShape, 1> shapes{
        {{.modulation = Modulation::Spread, .code = {.info_bits = 480, .air_bits = 2240}}}};
    const Transmission sent = framesOf(shapes, 30);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 0.0, .seed = 3});
    for (const double ppm : {250.0, -250.0}) {
        const std::vector<float> card = test::throughCard(heard.audio, ppm);
        const std::vector<RxEvent> events = receive(sent, card, shapes, 4096);
        CHECK(events.size() == 1 && decodedCount(events) == 1);
    }
}

// The spread modem's refused receptions join as every table modem's do, on their summed soft
// symbols; its groups are single bits, which read the same under any prior, so a joined decode is
// one pass (SymbolReread). A 3 s frame sent three times at -16 dB, under its single-reception
// floor (over seeds 6-9 here, 1 reception in 12 decoded alone): none of these does, and the frame
// decodes from more than one.
ULTRA_TEST(refusedSpreadReceptionsJoin) {
    std::array<RobustShape, 1> shapes{};
    for (const RobustShape& shape : tableShapes())
        if (shape.modulation == Modulation::Spread) shapes[0] = shape;
    Transmission sent;
    for (int copy = 0; copy < 3; ++copy)
        test::appendFrame(sent, shapes[0].modulation, shapes[0].code, 1.0, 77);
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -16.0, .seed = 8});
    std::size_t alone = 0;
    std::size_t joined = 0;
    for (const RxEvent& event : receive(sent, heard.audio, shapes, 4096)) {
        if (event.kind != RxEventKind::FrameDecoded) continue;
        (event.copies > 1 ? joined : alone) += 1;
    }
    CHECK(alone == 0);
    CHECK(joined >= 1);
}

}  // namespace ultra::rx
