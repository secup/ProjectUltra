#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <vector>

#include "air.hpp"
#include "base/arq_limits.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "phy/robust.hpp"
#include "rx/copy_combiner.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"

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
// copies. Held at the end: every copy the second burst refused (of a member decoded alone in the
// first, with nothing to join), and at most each joined member's first copy besides. A decode
// releases a held copy only when its codeword proves it, and a refused DQPSK R1/4 reception
// proves itself by no stated margin: refusal caps its M near 780 (the members refused here read
// 630-780), where the proof clears its need by at most (1 - f) sqrt(M) - kMatchZ, 3.3 of its
// spreads on calibrated soft bits (1.4-3.0 measured: DQPSK's are overconfident, phy.md). The
// proof is the combiner's test (aDecodedCodewordReleasesItsHeldCopies).
void checkEveryLostMemberJoins(const Received& received, const Transmission& sent) {
    CHECK(received.events.size() == 2 * kWindow);
    if (received.events.size() != 2 * kWindow) return;
    std::size_t alone = 0;
    std::size_t refused_copies = 0;
    for (std::size_t k = 0; k < kWindow; ++k) {
        const RxEvent& copy = received.events[kWindow + k];
        if (decodedAs(received.events[k], sent, 1)) {
            ++alone;
            refused_copies += copy.kind == RxEventKind::FrameFailed ? 1 : 0;
            continue;
        }
        CHECK(decodedAs(copy, sent, 2));
    }
    CHECK(alone < kWindow);
    CHECK(received.held >= refused_copies && received.held <= refused_copies + kWindow - alone);
}

// The least M a held copy of the DQPSK DATA frame needs to be proven (proofFloor).
double dqpskProofFloor() {
    const RobustShape shape = dqpskData();
    const fec::Codec codec(shape.code);
    return proofFloor(relatedAgreement(codec.systematicAirBits(), shape.code.air_bits));
}

// The most M a refused reception's soft bits can give against any codeword: each bit's
// information 1 - h((1 + |t|) / 2) is at least t^2 / (2 ln 2), so M = sum t^2 is at most
// 2 ln 2 N I, I the mean information of the soft bits held (the refused event's).
double mostM(const RxEvent& refused) {
    return 2.0 * std::numbers::ln2 * static_cast<double>(refused.code.air_bits) *
           refused.evidence.bit_information;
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

// The first burst 21 dB under the second (-13 dB against 8 dB): its members are refused and held,
// and the second's decode alone, each asking its held copy for a proof. Every member of the first
// reads too little information for one (mostM under the proof floor: at -13 dB about 0.05 bits a
// coded bit, 0.13-0.17 at -8 dB and in proportion to the SNR this far down, under the floor's
// 0.081), so every copy stays held: what a release drops is gone.
ULTRA_TEST(decodedFramesKeepTheCopiesTheyCannotProve) {
    const Transmission sent = sentTwice(amplitudeRatioFromDb(-21.0), 300);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 8.0, .seed = 3});
    const Received received = receive(heard, sent);
    CHECK(received.events.size() == 2 * kWindow);
    if (received.events.size() != 2 * kWindow) return;
    const double floor = dqpskProofFloor();
    std::size_t unprovable = 0;
    for (std::size_t k = 0; k < kWindow; ++k) {
        const RxEvent& first = received.events[k];
        CHECK(first.kind == RxEventKind::FrameFailed);
        CHECK(mostM(first) < floor);
        unprovable += mostM(first) < floor ? 1 : 0;
        CHECK(decodedAs(received.events[kWindow + k], sent, 1));
    }
    CHECK(received.held == unprovable);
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

// A rung-2 burst (16-FSK R1/2) every shape refuses (-17 dB) under a receiver that also reads
// 16-FSK's long control frame: each member, the chirp's own frame too, is reported as the named
// burst's shape. Reported as the shape it most resembled, the chirp's own frame named either shape
// of the one modulation, and rate dropped those (Codex on the rate branch, when rungs 1 and 2 were
// both 16-FSK; the pair of one modulation a station holds now is a control shape and rung 2's).
ULTRA_TEST(aRefusedMemberIsReportedAsTheNamedBurstsShape) {
    const RobustShape half = robustDataShape(*rungOfCode(RungCode{2}));
    const RobustShape control{.modulation = Modulation::Fsk16,
                              .code = tx::controlCode(Modulation::Fsk16, wire::kLongContentBytes)};
    const std::vector<RobustShape> shapes{half, control};
    std::size_t reported = 0;
    for (std::uint64_t seed = 1; seed <= 6; ++seed) {
        Transmission sent;
        for (std::size_t burst = 0; burst < 2; ++burst) {
            std::vector<std::vector<std::uint8_t>> infos;
            infos.reserve(2);
            for (std::size_t k = 0; k < 2; ++k)
                infos.push_back(
                    test::randomInfo(half.code.info_bits / 8, 10 * seed + 2 * burst + k));
            test::appendMarkedBurst(sent, half, 1.0, infos, sync::ChirpOrder::UpDown);
        }
        sent.audio.resize(sent.audio.size() + 12 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -17.0, .seed = seed});
        RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
        receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                                 .known = {},
                                 .burst = BurstExpectation{.member = half, .members = 2}},
                                0);
        std::vector<RxEvent> events;
        receiver.push(heard.audio, events);
        receiver.finish(events);
        for (const RxEvent& event : events) {
            if (event.kind != RxEventKind::FrameFailed) continue;
            ++reported;
            CHECK(sameShape({.modulation = event.modulation, .code = event.code}, half));
        }
    }
    CHECK(reported >= 12);
}

namespace {

constexpr fec::CodeSpec kControl{.info_bits = 160, .air_bits = 648};

// What comes between a data frame A and its retry: `frames` DBPSK control frames, or one-member
// bursts of other data blocks (`data`), all decoded.
struct Between {
    std::size_t frames = 0;
    bool data = false;
};

// A at -5.5 dB (refused alone, held), `between` at +5 dB, then A again at -5.5 dB: the events,
// A's two last and first.
std::vector<RxEvent> aAround(Between between) {
    const RobustShape shape = dqpskData();
    const auto quiet = static_cast<float>(std::pow(10.0, -10.5 / 20.0));
    const std::vector<std::uint8_t> a = test::randomInfo(shape.code.info_bits / 8, 900);
    Transmission sent;
    const auto append_a = [&] {
        const std::size_t from = sent.audio.size();
        test::appendMarkedBurst(sent, shape, 1.0, {a}, sync::ChirpOrder::UpDown);
        for (std::size_t n = from; n < sent.audio.size(); ++n)
            sent.audio[n] *= quiet;
    };
    append_a();
    for (std::size_t k = 0; k < between.frames; ++k) {
        if (between.data)
            test::appendMarkedBurst(sent, shape, 1.0,
                                    {test::randomInfo(shape.code.info_bits / 8, 1000 + k)},
                                    sync::ChirpOrder::UpDown);
        else
            test::appendFrame(sent, Modulation::Dbpsk, kControl, 1.0, 1000 + k);
    }
    append_a();
    sent.audio.resize(sent.audio.size() + 4 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 5.0, .seed = 9});
    const std::vector<RobustShape> shapes{shape,
                                          {.modulation = Modulation::Dbpsk, .code = kControl}};
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                             .known = {},
                             .burst = BurstExpectation{.member = shape, .members = 1}},
                            0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    return events;
}

// A's retry joined A's held copy and decoded: every frame between decoded, A first refused.
bool retryJoined(const std::vector<RxEvent>& events, std::size_t between) {
    CHECK(events.size() == between + 2);
    if (events.size() != between + 2) return false;
    CHECK(events.front().kind == RxEventKind::FrameFailed);
    for (std::size_t k = 1; k <= between; ++k)
        CHECK(events[k].kind == RxEventKind::FrameDecoded && events[k].copies == 1);
    return events.back().kind == RxEventKind::FrameDecoded && events.back().copies == 2;
}

}  // namespace

// Codex on #140: a hold aged on every chirp under a burst expectation, a decoded control
// frame's too, which carried no copy of anything; nine of them pushed a lost member's copy out
// before its retry. Only a burst proven its shape (a frame of it decoded at that shape) ages
// that shape's holds: after nine control frames A's retry still joins its copy, as after nine
// data bursts; after kMaxSends data bursts the copy is gone (a frame is sent at most kMaxSends
// times).
ULTRA_TEST(onlyBurstsProvenTheirShapeAgeAHold) {
    CHECK(retryJoined(aAround({.frames = 9, .data = false}), 9));
    const auto sends = static_cast<std::size_t>(kMaxSends);
    CHECK(retryJoined(aAround({.frames = sends - 1, .data = true}), sends - 1));
    CHECK(!retryJoined(aAround({.frames = sends, .data = true}), sends));
}

namespace {

// Two-member DQPSK bursts: [A, F0], `between` x [W_k, F_k], then [A, G]; each first member at
// -5.5 dB (refused alone, held), each second clean (+5 dB), so every burst is proven by its second
// member. With `long_shape` the receiver also reads a 16-FSK frame of 1296 bits (6.9 s, longer
// than the two members): each first frame then waits for it, and the second member is read ahead
// and decodes first. The DownUp burst of 8 only sizes the epoch (24 holds), so the refused first
// members cannot push A out by capacity before age does. A's decode with two copies, if any.
bool aJoinsAfterLostFirsts(std::size_t between, bool long_shape) {
    const RobustShape shape = dqpskData();
    const auto quiet = static_cast<float>(std::pow(10.0, -10.5 / 20.0));
    const auto info = [&shape](std::uint64_t seed) {
        return test::randomInfo(shape.code.info_bits / 8, seed);
    };
    const std::vector<std::uint8_t> a = info(900);
    Transmission sent;
    const auto chirp = static_cast<std::size_t>(2 * sync::sweepSpacingSamples(sync::kWideChirp));
    const std::size_t member =
        phy::robustSymbols(shape.modulation, shape.code.air_bits) * phy::kRobustSymbolSamples;
    const auto append_burst = [&](const std::vector<std::uint8_t>& first, std::uint64_t seed) {
        test::appendMarkedBurst(sent, shape, 1.0, {first, info(seed)}, sync::ChirpOrder::UpDown);
        const std::size_t member0 = sent.frame_starts.back() + chirp;
        for (std::size_t n = member0; n < member0 + member; ++n)
            sent.audio[n] *= quiet;
    };
    append_burst(a, 1000);
    for (std::size_t k = 0; k < between; ++k)
        append_burst(info(2000 + k), 3000 + k);
    append_burst(a, 4000);
    sent.audio.resize(sent.audio.size() + 8 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 5.0, .seed = 11});
    std::vector<RobustShape> shapes{shape};
    if (long_shape)
        shapes.push_back(
            {.modulation = Modulation::Fsk16, .code = {.info_bits = 320, .air_bits = 1296}});
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                             .known = {},
                             .burst = BurstExpectation{.member = shape, .members = 2},
                             .down_up_burst = BurstExpectation{.member = shape, .members = 8}},
                            0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    return std::ranges::any_of(events, [&a](const RxEvent& event) {
        return event.kind == RxEventKind::FrameDecoded && event.info == a && event.copies == 2;
    });
}

}  // namespace

// Codex on #140: a burst whose first member was refused while its second, read ahead, decoded
// was proven by that member, but opening the burst on the refused first frame cleared the proof,
// so it aged nothing. Proof is sticky now: whether the second member decoded in turn or ahead, A's
// held copy joins its retry after its own burst and eight more, and is gone after nine (the count
// is inclusive of the hold's own burst).
ULTRA_TEST(aBurstProvenByAMemberReadAheadAgesHolds) {
    const auto sends = static_cast<std::size_t>(kMaxSends);
    for (const bool long_shape : {false, true}) {
        CHECK(aJoinsAfterLostFirsts(sends - 2, long_shape));
        CHECK(!aJoinsAfterLostFirsts(sends - 1, long_shape));
    }
}

}  // namespace ultra::rx
