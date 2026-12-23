#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

// fec's iterations per decode, and the receiver's passes on a refused DATA frame.
constexpr int kDecodeIterations = 16;
constexpr int kPasses = 8;

// Far under every shape's floor and far over the chirp's: every frame found, none decoded.
constexpr double kHopelessSnrDb = -18.5;

// Each frame of `sent` received alone by a receiver that knows only its shape.
std::vector<RxEvent> receiveAlone(const Transmission& sent, const Air& air) {
    const Heard heard = test::overTheAir(sent.audio, air);
    RobustReceiver receiver(sync::kWideChirp, std::span(sent.shapes).first(1),
                            test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    return events;
}

Transmission oneFrame(const RobustShape& shape, std::uint64_t seed) {
    Transmission sent;
    test::appendFrame(sent, shape.modulation, shape.code, 1.0, seed);
    return sent;
}

}  // namespace

ULTRA_TEST(dataFramesUnderTheSingleDecodesFloorDecodeIteratively) {
    // Rung 2's golden recording (goldenHalfSlotSpreadOnAwgn): the first two frames
    // are refused, the third decodes at once and the fourth needs its second pass.
    Transmission sent;
    for (std::size_t f = 0; f < 4; ++f)
        test::appendFrame(sent, test::kHalfSlot.modulation, test::kHalfSlot.code, 1.0, 7200 + f);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -13.0, .seed = 4299});
    RobustReceiver receiver(sync::kWideChirp, std::span(&test::kHalfSlot, 1),
                            test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    const test::Score score = test::score(sent, heard.delay, events);
    CHECK(score.decoded == 2);
    CHECK(events.size() == 4);
    if (events.size() == 4) {
        CHECK(events[2].info == sent.infos[2] && events[2].outcome.iterations <= kDecodeIterations);
        CHECK(events[3].info == sent.infos[3] && events[3].outcome.iterations > kDecodeIterations);
    }
    CHECK(score.unmatched == 0);
}

// A DATA frame that decodes as read reports that decode: the first pass is never replaced. At 10
// dB the decoder accepts on its first iteration.
ULTRA_TEST(aDataFrameDecodedAsReadKeepsItsFirstPass) {
    const Transmission sent = oneFrame(test::kFullSlot, 60);
    const std::vector<RxEvent> events = receiveAlone(sent, Air{});
    CHECK(events.size() == 1);
    for (const RxEvent& event : events) {
        CHECK(event.kind == RxEventKind::FrameDecoded && event.info == sent.infos[0]);
        CHECK(event.outcome.iterations == 1);
    }
}

// A refused DATA frame is demapped again with the decoder's extrinsic information, at most the
// passes' decodes: more iterations than one decode, never more than the passes'.
ULTRA_TEST(aRefusedDataFrameIsDemappedAgainWithinItsPasses) {
    const Transmission sent = oneFrame(test::kFullSlot, 61);
    const std::vector<RxEvent> events = receiveAlone(sent, Air{.snr_db = kHopelessSnrDb});
    CHECK(events.size() == 1);
    for (const RxEvent& event : events) {
        CHECK(event.kind == RxEventKind::FrameFailed);
        CHECK(event.outcome.iterations > kDecodeIterations);
        CHECK(event.outcome.iterations <= kPasses * kDecodeIterations);
    }
}

// A control frame keeps its single decode: the passes were measured on the DATA frame only.
ULTRA_TEST(aControlFrameIsDecodedOnce) {
    const std::vector<RxEvent> events =
        receiveAlone(oneFrame(test::kLongControl, 63), Air{.snr_db = kHopelessSnrDb});
    CHECK(events.size() == 1);
    for (const RxEvent& event : events) {
        CHECK(event.kind == RxEventKind::FrameFailed);
        CHECK(event.outcome.iterations <= kDecodeIterations);
    }
}

// A push reports all the decoding it ran, though a frame's event reports one chain's iterations:
// a frame of a DATA block the station knows a byte of, refused as the half-slot and full-slot DATA
// shapes in one push, runs on each shape a pinned and a free chain, each a read and a reread a
// later pass. The finish after it runs none.
ULTRA_TEST(aPushReportsTheWorkOfEveryShapeAndChain) {
    const Transmission sent = oneFrame(test::kFullSlot, 67);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = kHopelessSnrDb});
    const std::array shapes{test::kHalfSlot, test::kFullSlot};
    KnownBlock known{.code = test::kFullSlot.code,
                     .values = sent.infos[0],
                     .mask = std::vector<std::uint8_t>(sent.infos[0].size(), 0)};
    known.mask[0] = 0xFF;
    KnownBlock half = known;
    half.code = test::kHalfSlot.code;
    half.scope = KnownBlock::Scope::Required;  // A control constraint cannot shorten a DATA chain.
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos), .known = {known, half}}, 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    CHECK(events.size() == 1);
    for (const RxEvent& event : events)
        CHECK(event.kind == RxEventKind::FrameFailed);
    constexpr std::size_t kChains = 4;  // two shapes, two chains each
    constexpr auto kRereads = static_cast<std::size_t>(kPasses - 1);
    CHECK(receiver.work() ==
          (DecodeWork{
              .reads = kChains, .rereads = kChains * kRereads, .chirps = 1, .candidates = 2}));
    receiver.finish(events);
    CHECK(events.size() == 1);
    CHECK(receiver.work() == DecodeWork{});
}

// A frame decoded as read costs its push one read.
ULTRA_TEST(aFrameDecodedAsReadCostsOneRead) {
    const Transmission sent = oneFrame(test::kFullSlot, 68);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    RobustReceiver receiver(sync::kWideChirp, std::span(&test::kFullSlot, 1),
                            test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    CHECK(events.size() == 1);
    for (const RxEvent& event : events)
        CHECK(event.kind == RxEventKind::FrameDecoded);
    CHECK(receiver.work() == (DecodeWork{.reads = 1, .rereads = 0, .chirps = 1, .candidates = 1}));
}

// No decode allocates: the demapping workspace holds the longest DATA frame's soft bits from the
// receiver's construction. The first refused frame (the shorter shape's), the first frame of the
// longer shape and one after it, each pushed and decided on its own, leave every buffer's capacity
// as constructed. The first frame is decided once its longer shape's span is in, 5.12 s past its
// own end: the second follows 8 s after it.
ULTRA_TEST(aDecodeNeverGrowsTheDemappingWorkspace) {
    Transmission sent;
    test::appendFrame(sent, test::kHalfSlot.modulation, test::kHalfSlot.code, 1.0, 64);
    test::appendFrame(sent, test::kFullSlot.modulation, test::kFullSlot.code, 8.0, 65);
    test::appendFrame(sent, test::kFullSlot.modulation, test::kFullSlot.code, 1.0, 66);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = kHopelessSnrDb});
    const std::array shapes{test::kHalfSlot, test::kFullSlot};
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    const std::array<std::size_t, 5> reserved = receiver.demapCapacities();
    for (const std::size_t capacity : reserved)
        CHECK(capacity >= test::kFullSlot.code.air_bits);
    std::vector<RxEvent> events;
    std::size_t from = 0;
    for (std::size_t next = 1; next <= sent.frame_starts.size(); ++next) {
        const std::size_t to = next < sent.frame_starts.size()
                                   ? heard.delay + sent.frame_starts[next]
                                   : heard.audio.size();
        receiver.push(std::span(heard.audio).subspan(from, to - from), events);
        CHECK(events.size() == next);
        CHECK(receiver.demapCapacities() == reserved);
        from = to;
    }
    receiver.finish(events);
    CHECK(receiver.demapCapacities() == reserved);
    for (const RxEvent& event : events) {
        CHECK(event.kind == RxEventKind::FrameFailed);
        CHECK(event.outcome.iterations > kDecodeIterations);
    }
}

}  // namespace ultra::rx
