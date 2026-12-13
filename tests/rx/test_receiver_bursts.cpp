#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "dsp/resampler.hpp"
#include "phy/robust.hpp"
#include "phy/symbol_grid.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

constexpr fec::CodeSpec kControl{.info_bits = 160, .air_bits = 648};
constexpr fec::CodeSpec kData{.info_bits = 480, .air_bits = 1296};
constexpr RobustShape kMember{.modulation = Modulation::Dqpsk, .code = kData};
constexpr std::array<RobustShape, 3> kShapes{{{.modulation = Modulation::Fsk16, .code = kControl},
                                              {.modulation = Modulation::Dbpsk, .code = kControl},
                                              kMember}};

std::vector<std::vector<std::uint8_t>> blocks(std::size_t count, std::size_t bytes,
                                              std::uint64_t seed) {
    std::vector<std::vector<std::uint8_t>> out;
    out.reserve(count);
    for (std::size_t k = 0; k < count; ++k)
        out.push_back(test::randomInfo(bytes, seed + k));
    return out;
}

// A burst of `count` DQPSK members after a second of silence, and 4 s of silence after it.
Transmission burstOf(std::size_t count, std::uint64_t seed) {
    Transmission sent;
    test::appendBurst(sent, kMember.modulation, kData, 1.0,
                      blocks(count, kData.info_bits / 8, seed));
    sent.audio.resize(sent.audio.size() + 4 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    return sent;
}

std::size_t memberSamples(const RobustShape& shape) {
    return phy::robustSymbols(shape.modulation, shape.code.air_bits) * phy::kRobustSymbolSamples;
}

// The sent samples of member k's frame (its symbols, after the chirp and the members before it).
std::span<float> member(Transmission& sent, std::size_t k, const RobustShape& shape) {
    const auto chirp = static_cast<std::size_t>(2 * sync::sweepSpacingSamples(sync::kWideChirp));
    return std::span(sent.audio)
        .subspan(sent.frame_starts[0] + chirp + k * memberSamples(shape), memberSamples(shape));
}

std::vector<RxEvent> receive(std::span<const float> audio, const Transmission& sent,
                             const Expectation& shape_of, std::size_t chunk = 0) {
    RobustReceiver receiver(sync::kWideChirp, kShapes, test::sentBlocks(sent.infos));
    Expectation expected = shape_of;
    expected.accepts = test::sentBlocks(sent.infos);
    receiver.setExpectation(std::move(expected), 0);
    std::vector<RxEvent> events;
    for (std::size_t at = 0; at < audio.size();) {
        const std::size_t take = chunk == 0 ? audio.size() : std::min(chunk, audio.size() - at);
        receiver.push(audio.subspan(at, take), events);
        at += take;
    }
    return events;
}

Expectation burstExpected(std::size_t members, const RobustShape& shape = kMember,
                          double clock_ratio = 1.0) {
    return {.accepts = {},
            .known = {},
            .burst = BurstExpectation{.member = shape, .members = members},
            .clock_ratio = clock_ratio};
}

bool decodedAs(const RxEvent& event, const Transmission& sent, std::size_t k) {
    return event.kind == RxEventKind::FrameDecoded && event.member == k &&
           event.info == sent.infos[k];
}

}  // namespace

// One chirp, three members: each decodes as itself with its index, in turn, whatever the pushes.
ULTRA_TEST(aBurstDecodesEveryMemberInTurn) {
    const Transmission sent = burstOf(3, 100);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 7});
    for (const std::size_t chunk : {std::size_t{0}, std::size_t{777}}) {
        const std::vector<RxEvent> events = receive(heard.audio, sent, burstExpected(3), chunk);
        CHECK(events.size() == 3);
        for (std::size_t k = 0; k < std::min<std::size_t>(3, events.size()); ++k)
            CHECK(decodedAs(events[k], sent, k));
        const test::Score score = test::score(sent, heard.delay, events);
        CHECK(score.decoded == 3 && score.joined == 0 && score.unmatched == 0);
    }
}

// A member lost (its frame never reached the air: noise alone at its place) does not end the
// burst: the next is read at its place all the same. A lost first member still opens it (v1's
// continuation), since no shape decoded the chirp's frame.
ULTRA_TEST(aLostMemberDoesNotEndTheBurst) {
    for (const std::size_t lost : {std::size_t{1}, std::size_t{0}}) {
        Transmission sent = burstOf(3, 200 + lost);
        std::ranges::fill(member(sent, lost, kMember), 0.0F);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 8});
        const std::vector<RxEvent> events = receive(heard.audio, sent, burstExpected(3));
        CHECK(events.size() == 3);
        if (events.size() != 3) continue;
        for (std::size_t k = 0; k < 3; ++k) {
            if (k == lost) CHECK(events[k].kind == RxEventKind::FrameFailed);
            if (k != lost) CHECK(decodedAs(events[k], sent, k));
        }
        CHECK(events[lost].member == lost);
    }
}

// A lost first member behind a long control shape (Codex's case): two DQPSK members end 164
// symbols after the chirp, a long 16-FSK control frame 324. Member 1 decodes ahead of the long
// hypothesis, so by its last symbol plus the receiver's lags the first's hole and member 1 are
// out, in order, and nothing follows. A real long control frame under the same expectation still
// decodes alone, the members read inside it dropped with their holds.
ULTRA_TEST(aLostFirstMemberDoesNotWaitForALongerShape) {
    constexpr RobustShape kLong{.modulation = Modulation::Fsk16,
                                .code = {.info_bits = 320, .air_bits = 1296}};
    const std::array<RobustShape, 4> shapes{{kShapes[0], kShapes[1], kMember, kLong}};
    const Expectation two = burstExpected(2);
    Transmission sent = burstOf(2, 800);
    std::ranges::fill(member(sent, 0, kMember), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 13});
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    receiver.setExpectation(
        {.accepts = test::sentBlocks(sent.infos), .known = {}, .burst = two.burst}, 0);
    const std::span<const float> audio(heard.audio);
    const std::span<float> last = member(sent, 1, kMember);
    const auto through = static_cast<std::size_t>(last.data() + last.size() - sent.audio.data()) +
                         heard.delay + static_cast<std::size_t>(receiver.decisionLag());
    std::vector<RxEvent> events;
    receiver.push(audio.first(through), events);
    CHECK(events.size() == 2);
    if (events.size() == 2) {
        CHECK(events[0].kind == RxEventKind::FrameFailed && events[0].member == 0);
        CHECK(decodedAs(events[1], sent, 1));
    }
    receiver.push(audio.subspan(through), events);
    receiver.finish(events);
    CHECK(events.size() == 2);

    Transmission control;
    test::appendFrame(control, Modulation::Fsk16, kLong.code, 1.0, 801);
    control.audio.resize(control.audio.size() + 8 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const Heard long_heard = test::overTheAir(control.audio, Air{.snr_db = 10.0, .seed = 14});
    RobustReceiver alone(sync::kWideChirp, shapes, test::sentBlocks(control.infos));
    alone.setExpectation(
        {.accepts = test::sentBlocks(control.infos), .known = {}, .burst = two.burst}, 0);
    std::vector<RxEvent> control_events;
    alone.push(long_heard.audio, control_events);
    alone.finish(control_events);
    CHECK(control_events.size() == 1);
    if (control_events.size() == 1) CHECK(decodedAs(control_events[0], control, 0));
    CHECK(alone.heldReceptions() == 0);
}

// A burst shorter than the window: its members decode, and the empty place after them is
// reported failed with no carrier to speak of, for link to judge.
ULTRA_TEST(aShortBurstReportsItsEmptyPlace) {
    const Transmission sent = burstOf(2, 300);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 9});
    const std::vector<RxEvent> events = receive(heard.audio, sent, burstExpected(3));
    CHECK(events.size() == 3);
    if (events.size() != 3) return;
    CHECK(decodedAs(events[0], sent, 0) && decodedAs(events[1], sent, 1));
    CHECK(events[2].kind == RxEventKind::FrameFailed && events[2].member == 2);
    CHECK(events[2].evidence.carrier_snr_db < events[1].evidence.carrier_snr_db - 10.0);
}

// A control frame under a burst expectation decodes as itself and stands alone: no members.
ULTRA_TEST(aControlFrameUnderABurstExpectationStandsAlone) {
    Transmission sent;
    test::appendFrame(sent, Modulation::Dbpsk, kControl, 1.0, 400);
    sent.audio.resize(sent.audio.size() + 8 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 10});
    const std::vector<RxEvent> events = receive(heard.audio, sent, burstExpected(3));
    CHECK(events.size() == 1);
    if (events.size() == 1) CHECK(decodedAs(events[0], sent, 0));
}

// Members are placed, and their symbols strided, at the session's clock ratio. Heard through a
// card 100 ppm fast and told so, every member decodes; told a ratio 0.4 % off the truth, the
// later members are read off their symbols and fail.
ULTRA_TEST(membersArePlacedAtTheSessionClockRatio) {
    const Transmission sent = burstOf(3, 500);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 11});
    const double ratio = 1.0 + 100e-6;
    dsp::Resampler card({.passband_hz = 3000.0, .error_db = 60.0}, kSampleRateHz, 1.0 / ratio);
    std::vector<float> fast;
    card.process(heard.audio, fast);
    const std::vector<RxEvent> told = receive(fast, sent, burstExpected(3, kMember, ratio));
    CHECK(told.size() == 3);
    for (std::size_t k = 0; k < std::min<std::size_t>(3, told.size()); ++k)
        CHECK(decodedAs(told[k], sent, k));
    const std::vector<RxEvent> wrong = receive(heard.audio, sent, burstExpected(3, kMember, 1.004));
    CHECK(wrong.size() == 3);
    if (wrong.size() == 3) CHECK(wrong[2].kind == RxEventKind::FrameFailed);
}

// 16-FSK members at 10 dB: a strong 16-FSK payload passes the chirp detector now and then, and a
// chirp inside a member still to be read waits for it, then lies inside it. Each burst gives
// exactly its members.
ULTRA_TEST(sixteenFskBurstsGiveExactlyTheirMembers) {
    constexpr RobustShape kFskMember{.modulation = Modulation::Fsk16,
                                     .code = {.info_bits = 320, .air_bits = 648}};
    const std::array<RobustShape, 2> shapes{
        {{.modulation = Modulation::Dbpsk, .code = kControl}, kFskMember}};
    for (std::uint64_t seed = 1; seed <= 2; ++seed) {
        Transmission sent;
        test::appendBurst(sent, Modulation::Fsk16, kFskMember.code, 1.0,
                          blocks(3, kFskMember.code.info_bits / 8, 600 + 10 * seed));
        sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = seed});
        RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
        receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                                 .known = {},
                                 .burst = BurstExpectation{.member = kFskMember, .members = 3}},
                                0);
        std::vector<RxEvent> events;
        receiver.push(heard.audio, events);
        CHECK(events.size() == 3);
        for (std::size_t k = 0; k < std::min<std::size_t>(3, events.size()); ++k)
            CHECK(decodedAs(events[k], sent, k));
    }
}

// A chirp inside a member is that member's payload, never a frame: here a real chirp 10 dB under
// a 16-FSK member, inside member 1. Its candidate decides only once its longest shape (the
// member's) has arrived, after member 1 has decoded and marked its span, so it gives no event.
ULTRA_TEST(aChirpInsideADecodedMemberGivesNoEvent) {
    constexpr RobustShape kFskMember{.modulation = Modulation::Fsk16,
                                     .code = {.info_bits = 320, .air_bits = 648}};
    const std::array<RobustShape, 2> shapes{
        {{.modulation = Modulation::Dqpsk, .code = {.info_bits = 160, .air_bits = 656}},
         kFskMember}};
    Transmission sent;
    test::appendBurst(sent, Modulation::Fsk16, kFskMember.code, 1.0,
                      blocks(3, kFskMember.code.info_bits / 8, 700));
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const std::vector<float> chirp = sync::dualChirp(sync::kWideChirp, test::kPeak * 0.316);
    const std::span<float> inside = member(sent, 1, kFskMember).subspan(2000, chirp.size());
    for (std::size_t n = 0; n < chirp.size(); ++n)
        inside[n] += chirp[n];
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 12});
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                             .known = {},
                             .burst = BurstExpectation{.member = kFskMember, .members = 3}},
                            0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    CHECK(events.size() == 3);
    for (std::size_t k = 0; k < std::min<std::size_t>(3, events.size()); ++k)
        CHECK(decodedAs(events[k], sent, k));
}

}  // namespace ultra::rx
