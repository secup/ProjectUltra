#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

constexpr std::size_t kWindow = 4;

RobustShape dqpskData() {
    return robustDataShape(*rungOfCode(RungCode{3}));
}

// The same four data frames as a burst under `order`'s chirp, twice, a second apart; the first at
// `first_gain` of the transmitter's level.
Transmission sentTwice(double first_gain, std::uint64_t seed,
                       sync::ChirpOrder order = sync::ChirpOrder::UpDown) {
    const RobustShape shape = dqpskData();
    std::vector<std::vector<std::uint8_t>> infos;
    infos.reserve(kWindow);
    for (std::size_t k = 0; k < kWindow; ++k)
        infos.push_back(test::randomInfo(shape.code.info_bits / 8, seed + k));
    Transmission sent;
    test::appendMarkedBurst(sent, shape, 1.0, infos, order);
    for (float& sample : sent.audio)
        sample *= static_cast<float>(first_gain);
    test::appendMarkedBurst(sent, shape, 1.0, infos, order);
    sent.audio.resize(sent.audio.size() + 4 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    return sent;
}

struct Received {
    std::vector<RxEvent> events;
    std::size_t held = 0;  // receptions the receiver still holds at the end
};

// The burst named under `order`'s chirp; under the other order a lone frame when `other_lone`.
struct Named {
    sync::ChirpOrder order = sync::ChirpOrder::UpDown;
    bool other_lone = false;
};

// `session_from`: a new session starts there (RobustReceiver::newSession), the acceptance
// unchanged.
Received receive(const Heard& heard, const Transmission& sent,
                 std::optional<SampleTime> session_from = std::nullopt, Named named = {}) {
    const RobustShape shape = dqpskData();
    const std::vector<RobustShape> shapes{shape};
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    const BurstExpectation burst{.member = shape, .members = kWindow};
    const std::optional<BurstExpectation> other =
        named.other_lone ? std::optional(BurstExpectation{.member = shape, .members = 1})
                         : std::nullopt;
    const bool up_down = named.order == sync::ChirpOrder::UpDown;
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                             .known = {},
                             .burst = up_down ? burst : other,
                             .down_up_burst = up_down ? other : burst},
                            0);
    if (session_from) receiver.newSession(*session_from);
    Received received;
    receiver.push(heard.audio, received.events);
    receiver.finish(received.events);
    received.held = receiver.heldReceptions();
    return received;
}

bool decodedAs(const RxEvent& event, const Transmission& sent, std::size_t copies) {
    return event.kind == RxEventKind::FrameDecoded && event.copies == copies &&
           event.info == sent.infos[event.member];
}

// Each member the first burst lost joins its copy in the second and decodes as itself, with two
// copies; only the copies of members decoded alone stay held.
void checkEveryLostMemberJoins(const Received& received, const Transmission& sent) {
    CHECK(received.events.size() == 2 * kWindow);
    if (received.events.size() != 2 * kWindow) return;
    std::size_t alone = 0;
    for (std::size_t k = 0; k < kWindow; ++k) {
        if (decodedAs(received.events[k], sent, 1)) {
            ++alone;
            continue;
        }
        CHECK(decodedAs(received.events[kWindow + k], sent, 2));
    }
    CHECK(alone < kWindow);
    // Only the copies of frames decoded alone stay held, with nothing to join.
    CHECK(received.held == alone);
}

}  // namespace

// A burst of four DQPSK R1/4 data frames at -5 dB sent again bit for bit: every member the first
// burst lost joins its first copy in the second and decodes. Measured over 640 members: 639
// joined, none decoded alone (rare at -5 dB, it happens on this seed: that frame's copy has
// nothing to join, and on the air would not be resent); the two-copy floor is -6.1 dB, the
// single copy's -4.0 (docs/design/rx.md). Under the Connect's three copies per shape each hold
// pushed out the copy the next member needed, and the members failed. The same under a DownUp
// chirp, alone or beside a lone frame's UpDown (Codex on #133: such a burst was sized by the
// UpDown expectation, three copies for its shape), and under an UpDown chirp beside a lone
// DownUp.
ULTRA_TEST(aBurstSentAgainJoinsEveryMember) {
    const std::vector<Named> nameds{{.order = sync::ChirpOrder::UpDown, .other_lone = false},
                                    {.order = sync::ChirpOrder::DownUp, .other_lone = false},
                                    {.order = sync::ChirpOrder::DownUp, .other_lone = true},
                                    {.order = sync::ChirpOrder::UpDown, .other_lone = true}};
    for (const Named& named : nameds) {
        const Transmission sent = sentTwice(1.0, 100, named.order);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -5.0, .seed = 1});
        checkEveryLostMemberJoins(receive(heard, sent, std::nullopt, named), sent);
    }
}

// The first burst 14 dB under the second (-6 dB against 8 dB): its members are refused and held;
// the second's decode alone and release them, so nothing stays to push a live frame's copies out.
ULTRA_TEST(framesDecodedAloneReleaseTheirHeldCopies) {
    const Transmission sent = sentTwice(0.2, 300);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 8.0, .seed = 3});
    const Received received = receive(heard, sent);
    CHECK(received.events.size() == 2 * kWindow);
    if (received.events.size() != 2 * kWindow) return;
    for (std::size_t k = 0; k < kWindow; ++k) {
        CHECK(received.events[k].kind == RxEventKind::FrameFailed);
        CHECK(decodedAs(received.events[kWindow + k], sent, 1));
    }
    CHECK(received.held == 0);
}

// The same two bursts with a new session between them, the acceptance unchanged (a call renewed by
// the same peer, Codex on #133): the second burst's members join nothing of the first's, so at
// -5 dB none decodes with a second copy, where without the new session every lost member did.
ULTRA_TEST(aNewSessionsFramesJoinNoEarlierReception) {
    const Transmission sent = sentTwice(1.0, 100);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -5.0, .seed = 1});
    const auto between = static_cast<SampleTime>(sent.frame_starts[kWindow] + heard.delay) -
                         static_cast<SampleTime>(kSampleRateHz / 2.0);
    const Received received = receive(heard, sent, between);
    CHECK(received.events.size() == 2 * kWindow);
    for (const RxEvent& event : received.events)
        CHECK(event.copies == 1);
}

// A 16-FSK R1/4 burst every shape refuses (-17 dB) under a receiver that also reads 16-FSK R1/2:
// each member, the chirp's own frame too, is reported as the named burst's R1/4 shape. Reported as
// the shape it most resembled, the chirp's own frame named either rung of the one modulation, and
// rate dropped those named R1/2 (Codex on the rate branch).
ULTRA_TEST(aRefusedMemberIsReportedAsTheNamedBurstsShape) {
    const RobustShape quarter = robustDataShape(*rungOfCode(RungCode{1}));
    const RobustShape half = robustDataShape(*rungOfCode(RungCode{2}));
    const std::vector<RobustShape> shapes{quarter, half};
    std::size_t reported = 0;
    for (std::uint64_t seed = 1; seed <= 6; ++seed) {
        Transmission sent;
        for (std::size_t burst = 0; burst < 2; ++burst) {
            std::vector<std::vector<std::uint8_t>> infos;
            for (std::size_t k = 0; k < 2; ++k)
                infos.push_back(
                    test::randomInfo(quarter.code.info_bits / 8, 10 * seed + 2 * burst + k));
            test::appendMarkedBurst(sent, quarter, 1.0, infos, sync::ChirpOrder::UpDown);
        }
        sent.audio.resize(sent.audio.size() + 12 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -17.0, .seed = seed});
        RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
        receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                                 .known = {},
                                 .burst = BurstExpectation{.member = quarter, .members = 2}},
                                0);
        std::vector<RxEvent> events;
        receiver.push(heard.audio, events);
        receiver.finish(events);
        for (const RxEvent& event : events) {
            if (event.kind != RxEventKind::FrameFailed) continue;
            ++reported;
            CHECK(sameShape({.modulation = event.modulation, .code = event.code}, quarter));
        }
    }
    CHECK(reported >= 12);
}

}  // namespace ultra::rx
