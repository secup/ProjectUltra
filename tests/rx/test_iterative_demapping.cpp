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

// The DATA block on 16-FSK at R1/4 (480 bits in 1920: rung 1's frame before the spread modem, the
// iterative receiver's measured case, rx.md, Decode) and R1/2 (in 960, rung 2's before it), and the
// same block on DBPSK, whose groups carry one bit each; a 16-FSK Connect, a control frame.
constexpr RobustShape kFskData{.modulation = Modulation::Fsk16,
                               .code = {.info_bits = kDataInfoBits, .air_bits = 4 * kDataInfoBits}};
constexpr RobustShape kFskHalfData{
    .modulation = Modulation::Fsk16,
    .code = {.info_bits = kDataInfoBits, .air_bits = 2 * kDataInfoBits}};
constexpr RobustShape kDbpskData{
    .modulation = Modulation::Dbpsk,
    .code = {.info_bits = kDataInfoBits, .air_bits = 4 * kDataInfoBits}};
constexpr RobustShape kFskConnect{.modulation = Modulation::Fsk16,
                                  .code = {.info_bits = 320, .air_bits = 1296}};

// fec's iterations per decode, and the receiver's passes on a refused DATA frame.
constexpr int kDecodeIterations = 16;
constexpr int kPasses = 8;

// Far under every shape's floor and far over the chirp's: every frame found, none decoded.
constexpr double kHopelessSnrDb = -15.0;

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

// Ten DATA frames at -13.25 dB AWGN, 0.6 dB under the single decode's 50 % point: the single
// decode takes 0 of 200 there (robust_fer, docs/design/rx.md), the iterative receiver 191 of 200.
// At least 7 of 10 must decode: a single decode passes that with odds about 1e-10 even at its
// rate's 95 % Wilson bound (1.9 %), the iterative receiver fails it with odds about 7e-4
// (binomial).
ULTRA_TEST(dataFramesUnderTheSingleDecodesFloorDecodeIteratively) {
    constexpr std::size_t kFrames = 10;
    Transmission sent;
    for (std::size_t f = 0; f < kFrames; ++f)
        test::appendFrame(sent, kFskData.modulation, kFskData.code, 1.0, 100 + f);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -13.25, .seed = 7});
    RobustReceiver receiver(sync::kWideChirp, std::span(&kFskData, 1),
                            test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    const test::Score score = test::score(sent, heard.delay, events);
    CHECK(score.decoded >= 7);
    CHECK(score.unmatched == 0);
}

// A DATA frame that decodes as read reports that decode: the first pass is never replaced. At 10
// dB the decoder accepts on its first iteration.
ULTRA_TEST(aDataFrameDecodedAsReadKeepsItsFirstPass) {
    const Transmission sent = oneFrame(kFskData, 60);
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
    const Transmission sent = oneFrame(kFskData, 61);
    const std::vector<RxEvent> events = receiveAlone(sent, Air{.snr_db = kHopelessSnrDb});
    CHECK(events.size() == 1);
    for (const RxEvent& event : events) {
        CHECK(event.kind == RxEventKind::FrameFailed);
        CHECK(event.outcome.iterations > kDecodeIterations);
        CHECK(event.outcome.iterations <= kPasses * kDecodeIterations);
    }
}

// A frame whose groups carry one bit each is decoded once: the feedback cannot move its soft bits,
// so another decode would repeat the first.
ULTRA_TEST(aFrameOfOneBitGroupsIsDecodedOnce) {
    const std::vector<RxEvent> events =
        receiveAlone(oneFrame(kDbpskData, 62), Air{.snr_db = kHopelessSnrDb});
    CHECK(events.size() == 1);
    for (const RxEvent& event : events) {
        CHECK(event.kind == RxEventKind::FrameFailed);
        CHECK(event.outcome.iterations <= kDecodeIterations);
    }
}

// A control frame keeps its single decode: the passes were measured on the DATA frame only.
ULTRA_TEST(aControlFrameIsDecodedOnce) {
    const std::vector<RxEvent> events =
        receiveAlone(oneFrame(kFskConnect, 63), Air{.snr_db = kHopelessSnrDb});
    CHECK(events.size() == 1);
    for (const RxEvent& event : events) {
        CHECK(event.kind == RxEventKind::FrameFailed);
        CHECK(event.outcome.iterations <= kDecodeIterations);
    }
}

// A push reports all the decoding it ran, though a frame's event reports one chain's iterations:
// a frame of a DATA block the station knows a byte of, refused as the R1/2 and the R1/4 DATA
// shapes in one push, runs on each shape a pinned and a free chain, each a read and a reread a
// later pass. The finish after it runs none.
ULTRA_TEST(aPushReportsTheWorkOfEveryShapeAndChain) {
    const Transmission sent = oneFrame(kFskData, 67);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = kHopelessSnrDb});
    const std::array shapes{kFskHalfData, kFskData};
    KnownBlock known{.code = kFskData.code,
                     .values = sent.infos[0],
                     .mask = std::vector<std::uint8_t>(sent.infos[0].size(), 0)};
    known.mask[0] = 0xFF;
    KnownBlock half = known;
    half.code = kFskHalfData.code;
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos), .known = {known, half}}, 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    CHECK(events.size() == 1);
    for (const RxEvent& event : events)
        CHECK(event.kind == RxEventKind::FrameFailed);
    constexpr std::size_t kChains = 4;  // two shapes, two chains each
    constexpr auto kRereads = static_cast<std::size_t>(kPasses - 1);
    CHECK(receiver.work() == (DecodeWork{.reads = kChains, .rereads = kChains * kRereads}));
    receiver.finish(events);
    CHECK(events.size() == 1);
    CHECK(receiver.work() == DecodeWork{});
}

// A frame decoded as read costs its push one read.
ULTRA_TEST(aFrameDecodedAsReadCostsOneRead) {
    const Transmission sent = oneFrame(kFskData, 68);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    RobustReceiver receiver(sync::kWideChirp, std::span(&kFskData, 1),
                            test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    CHECK(events.size() == 1);
    for (const RxEvent& event : events)
        CHECK(event.kind == RxEventKind::FrameDecoded);
    CHECK(receiver.work() == (DecodeWork{.reads = 1, .rereads = 0}));
}

// No decode allocates: the demapping workspace holds the longest DATA frame's soft bits from the
// receiver's construction. The first refused frame (the shorter shape's), the first frame of the
// longer shape and one after it, each pushed and decided on its own, leave every buffer's capacity
// as constructed. The first frame is decided once its longer shape's span is in, 5.12 s past its
// own end: the second follows 8 s after it.
ULTRA_TEST(aDecodeNeverGrowsTheDemappingWorkspace) {
    Transmission sent;
    test::appendFrame(sent, kFskHalfData.modulation, kFskHalfData.code, 1.0, 64);
    test::appendFrame(sent, kFskData.modulation, kFskData.code, 8.0, 65);
    test::appendFrame(sent, kFskData.modulation, kFskData.code, 1.0, 66);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = kHopelessSnrDb});
    const std::array shapes{kFskHalfData, kFskData};
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    const std::array<std::size_t, 5> reserved = receiver.demapCapacities();
    for (const std::size_t capacity : reserved)
        CHECK(capacity >= kFskData.code.air_bits);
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
