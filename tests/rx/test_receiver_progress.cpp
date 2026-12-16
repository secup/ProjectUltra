#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "air.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "phy/symbol_grid.hpp"
#include "rx/robust_receiver.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

constexpr std::array<RobustShape, 2> kShapes{
    {{.modulation = Modulation::Fsk16, .code = {.info_bits = 160, .air_bits = 648}},
     {.modulation = Modulation::Dbpsk, .code = {.info_bits = 160, .air_bits = 648}}}};

// Two 16-FSK frames, A then B, a second apart.
Transmission twoFrames() {
    Transmission sent;
    test::appendFrame(sent, Modulation::Fsk16, kShapes[0].code, 1.0, 50);
    test::appendFrame(sent, Modulation::Fsk16, kShapes[0].code, 1.0, 51);
    sent.audio.resize(sent.audio.size() + static_cast<std::size_t>(2.0 * kSampleRateHz), 0.0F);
    return sent;
}

Acceptance only(const std::vector<std::uint8_t>& block) {
    return [&block](std::span<const std::uint8_t> info, const fec::CodeSpec&) {
        return std::equal(info.begin(), info.end(), block.begin(), block.end());
    };
}

// The stream through a receiver accepting A only, with B's acceptance set to start at `from`
// once `set_at` samples have been pushed.
std::vector<RxEvent> receive(const Transmission& sent, const Heard& heard, SampleTime from,
                             std::size_t set_at) {
    RobustReceiver receiver(sync::kWideChirp, kShapes, only(sent.infos[0]));
    std::vector<RxEvent> events;
    const std::span<const float> audio(heard.audio);
    receiver.push(audio.first(set_at), events);
    receiver.setAcceptance(only(sent.infos[1]), from);
    receiver.push(audio.subspan(set_at), events);
    receiver.finish(events);
    return events;
}

// The information blocks decoded, in order.
std::vector<std::vector<std::uint8_t>> decoded(const std::vector<RxEvent>& events) {
    std::vector<std::vector<std::uint8_t>> blocks;
    for (const RxEvent& event : events) {
        if (event.kind == RxEventKind::FrameDecoded) blocks.push_back(event.info);
    }
    return blocks;
}

}  // namespace

// A frame is judged by the acceptance in force at its chirp's start, whether it was set before
// the chirp arrived or after its detection, as long as before its frame could be tried.
ULTRA_TEST(aFrameIsJudgedByTheAcceptanceAtItsChirp) {
    const Transmission sent = twoFrames();
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const SampleTime b_start =
        static_cast<SampleTime>(sent.frame_starts[1]) + static_cast<SampleTime>(heard.delay);
    const std::size_t chirp = sync::dualChirp(sync::kWideChirp, 1.0).size();
    // Set before anything arrives, and once B's chirp has been detected (a dual chirp after its
    // end) but before its first frame has arrived.
    for (const std::size_t set_at :
         {std::size_t{0}, static_cast<std::size_t>(b_start) + 2 * chirp + 4096}) {
        CHECK(decoded(receive(sent, heard, b_start - 100, set_at)) == sent.infos);
        // From just after B's chirp start, B is judged by A's acceptance: refused.
        CHECK(decoded(receive(sent, heard, b_start + 100, set_at)) ==
              std::vector<std::vector<std::uint8_t>>{sent.infos[0]});
    }
}

// Every event is for a chirp at or after what decidedThrough() said before it came, whatever the
// push sizes; it never decreases; and once the stream has gone on a few seconds past the last
// frame, every frame is behind it.
ULTRA_TEST(decidedThroughNeverPromisesAFrameThatComesLater) {
    Transmission sent;
    for (std::size_t i = 0; i < 4; ++i)
        test::appendFrame(sent, kShapes[i % 2].modulation, kShapes[i % 2].code, 0.7, 60 + i);
    sent.audio.resize(sent.audio.size() + static_cast<std::size_t>(5.0 * kSampleRateHz), 0.0F);
    for (const double snr_db : {-6.0, 10.0}) {
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = snr_db, .seed = 3});
        sim::Random random(7);
        RobustReceiver receiver(sync::kWideChirp, kShapes, test::sentBlocks(sent.infos));
        std::vector<RxEvent> events;
        SampleTime promised = receiver.decidedThrough();
        std::size_t at = 0;
        while (at < heard.audio.size()) {
            const auto chunk = std::min(heard.audio.size() - at,
                                        1 + static_cast<std::size_t>(random.uniform() * 6000.0));
            events.clear();
            receiver.push(std::span(heard.audio).subspan(at, chunk), events);
            at += chunk;
            for (const RxEvent& event : events)
                CHECK(event.evidence.start >= promised);
            const SampleTime now = receiver.decidedThrough();
            CHECK(now >= promised);
            promised = now;
        }
        CHECK(promised > static_cast<SampleTime>(sent.frame_starts.back() + heard.delay));
    }
}

// A frame's event has come by the push that takes the stream to its last symbol's end plus
// decisionLag(), for frames ending at different offsets within a decision step.
ULTRA_TEST(decisionLagBoundsWhenAFrameIsDecided) {
    for (const RobustShape& shape : kShapes) {
        for (const double gap_s : {1.0, 1.013}) {
            Transmission sent;
            test::appendFrame(sent, shape.modulation, shape.code, gap_s, 70);
            // The last symbol's end (the rendered frame goes on with the peak control's tail).
            const std::size_t frame_end =
                sent.frame_starts[0] +
                2 * static_cast<std::size_t>(sync::sweepSpacingSamples(sync::kWideChirp)) +
                phy::robustSymbols(shape.modulation, shape.code.air_bits) *
                    phy::kRobustSymbolSamples;
            sent.audio.resize(sent.audio.size() + static_cast<std::size_t>(2.0 * kSampleRateHz),
                              0.0F);
            const Heard heard = test::overTheAir(sent.audio, Air{});
            RobustReceiver receiver(sync::kWideChirp, kShapes, test::sentBlocks(sent.infos));
            const auto by = static_cast<std::size_t>(
                static_cast<SampleTime>(frame_end + heard.delay) + receiver.decisionLag());
            std::vector<RxEvent> events;
            receiver.push(std::span(heard.audio).first(by), events);
            CHECK(decoded(events) == sent.infos);
        }
    }
}

// A refused frame's FrameFailed comes only once its longest shape has been tried: a short DBPSK
// frame (82 symbols) that the engine's four shapes all refuse has no event while the stream lacks
// the long 16-FSK shape's span (324 symbols: (324 - 82) x 1024 = 247,808 samples, 5.2 s, after
// its own end), and has it by that span's end plus decisionLag().
ULTRA_TEST(aRefusedFrameWaitsForItsLongestShape) {
    constexpr std::array<RobustShape, 4> kEngineShapes{
        {{.modulation = Modulation::Fsk16, .code = {.info_bits = 160, .air_bits = 648}},
         {.modulation = Modulation::Fsk16, .code = {.info_bits = 320, .air_bits = 1296}},
         {.modulation = Modulation::Dbpsk, .code = {.info_bits = 160, .air_bits = 648}},
         {.modulation = Modulation::Dbpsk, .code = {.info_bits = 320, .air_bits = 1296}}}};
    Transmission sent;
    test::appendFrame(sent, Modulation::Dbpsk, {.info_bits = 160, .air_bits = 648}, 1.0, 71);
    sent.audio.resize(sent.audio.size() + static_cast<std::size_t>(8.0 * kSampleRateHz), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const std::size_t longest_end =
        sent.frame_starts[0] + heard.delay +
        2 * static_cast<std::size_t>(sync::sweepSpacingSamples(sync::kWideChirp)) +
        phy::robustSymbols(Modulation::Fsk16, 1296) * phy::kRobustSymbolSamples;
    const Acceptance refuses = [](std::span<const std::uint8_t>, const fec::CodeSpec&) {
        return false;
    };
    for (const bool complete : {false, true}) {
        RobustReceiver receiver(sync::kWideChirp, kEngineShapes, refuses);
        const auto by = complete ? static_cast<std::size_t>(static_cast<SampleTime>(longest_end) +
                                                            receiver.decisionLag())
                                 : longest_end - 1;
        std::vector<RxEvent> events;
        receiver.push(std::span(heard.audio).first(by), events);
        CHECK(events.size() == (complete ? 1U : 0U));
        for (const RxEvent& event : events)
            CHECK(event.kind == RxEventKind::FrameFailed);
    }
}

// A reception refused under one acceptance is never joined with a frame judged by the next. One
// 16-FSK frame sent three times at -15 dB decodes at its second copy, joined with the first, and
// again at its third, joined with the first once more: too weak to prove itself the decoded
// codeword, the first stays held (a resend the sender made for a lost ACK is answered). With a
// new acceptance from the second copy's chirp, the first belongs to the old one: the second is
// refused alone and the frame decodes at its third copy only, joined with the second. That holds
// whenever the acceptance is set: before the stream, while the first copy is still pending, or at
// the second copy's chirp.
ULTRA_TEST(aNewAcceptanceKeepsEarlierRefusalsApart) {
    Transmission sent;
    for (int copy = 0; copy < 3; ++copy)
        test::appendFrame(sent, Modulation::Fsk16, kShapes[0].code, 1.0, 77);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -15.0, .seed = 6});
    const std::size_t first = sent.frame_starts[0] + heard.delay;
    const std::size_t second = sent.frame_starts[1] + heard.delay;
    const std::size_t third = sent.frame_starts[2] + heard.delay;
    const std::size_t chirp = sync::dualChirp(sync::kWideChirp, 1.0).size();
    struct Case {
        bool renew;
        std::size_t set_at;
    };
    for (const Case c : {Case{.renew = false, .set_at = 0}, Case{.renew = true, .set_at = 0},
                         Case{.renew = true, .set_at = first + 2 * chirp + 4096},
                         Case{.renew = true, .set_at = second}}) {
        RobustReceiver receiver(sync::kWideChirp, kShapes, only(sent.infos[0]));
        std::vector<RxEvent> events;
        receiver.push(std::span(heard.audio).first(c.set_at), events);
        if (c.renew) receiver.setAcceptance(only(sent.infos[0]), static_cast<SampleTime>(second));
        receiver.push(std::span(heard.audio).subspan(c.set_at), events);
        receiver.finish(events);
        std::vector<const RxEvent*> joined;
        for (const RxEvent& event : events) {
            if (event.kind == RxEventKind::FrameDecoded) joined.push_back(&event);
        }
        const std::vector<std::size_t> expected =
            c.renew ? std::vector<std::size_t>{third} : std::vector<std::size_t>{second, third};
        CHECK(joined.size() == expected.size());
        if (joined.size() != expected.size()) continue;
        for (std::size_t k = 0; k < joined.size(); ++k) {
            CHECK(std::abs(static_cast<double>(joined[k]->evidence.start) -
                           static_cast<double>(expected[k])) < 100.0);
            CHECK(joined[k]->copies == 2);
        }
    }
}

}  // namespace ultra::rx
