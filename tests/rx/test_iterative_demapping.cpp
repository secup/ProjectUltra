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

// The robust DATA frame on 16-FSK R1/4 (480 bits in 1920), and the same block on DBPSK, whose
// groups carry one bit each; a 16-FSK Connect, a control frame.
constexpr RobustShape kFskData{.modulation = Modulation::Fsk16,
                               .code = {.info_bits = kDataInfoBits, .air_bits = 4 * kDataInfoBits}};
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
// decode takes 3 of 200 there (robust_fer, docs/design/rx.md), the iterative receiver 189 of 200.
// At least 7 of 10 must decode: a single decode passes that with odds under 1e-12, the iterative
// receiver fails it with odds about 1e-3 (binomial at those rates).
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

}  // namespace ultra::rx
