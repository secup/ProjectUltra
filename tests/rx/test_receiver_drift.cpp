#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"
#include "sim/path.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

constexpr RobustShape kMember{.modulation = Modulation::Dqpsk,
                              .code = {.info_bits = 480, .air_bits = 1296}};

// `bursts` bursts of three DQPSK members, a second apart.
test::Transmission burstsOf(std::size_t bursts) {
    test::Transmission sent;
    for (std::size_t b = 0; b < bursts; ++b) {
        std::vector<std::vector<std::uint8_t>> infos;
        infos.reserve(3);
        for (std::size_t k = 0; k < 3; ++k)
            infos.push_back(test::randomInfo(kMember.code.info_bits / 8, 900 + 10 * b + k));
        test::appendBurst(sent, kMember.modulation, kMember.code, 1.0, infos);
    }
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    return sent;
}

struct Session {
    double ratio;
    std::size_t decoded;
};

Session listen(RobustReceiver& receiver, const test::Transmission& sent,
               std::span<const float> audio, const RobustShape& member = kMember) {
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                             .known = {},
                             .burst = BurstExpectation{.member = member, .members = 3}},
                            0);
    std::vector<RxEvent> events;
    receiver.push(audio, events);
    receiver.finish(events);
    std::size_t decoded = 0;
    for (const RxEvent& event : events)
        decoded += event.kind == RxEventKind::FrameDecoded ? 1 : 0;
    return {.ratio = receiver.clockRatio(), .decoded = decoded};
}

// What a receiver says about the bursts from stream sample `from` on: each event's kind, index and
// bytes, and its clock ratio after each burst's last member.
struct Said {
    std::vector<RxEvent> events;
    std::vector<double> ratios;
    std::size_t old_decoded = 0;  // the old peer's members decoded
    bool reset = false;           // the new session was started
};

void note(const RobustReceiver& receiver, std::vector<RxEvent>& events, SampleTime from,
          Said& said) {
    for (RxEvent& event : events) {
        if (event.evidence.start < from) continue;
        if (event.member == 2) said.ratios.push_back(receiver.clockRatio());
        said.events.push_back(std::move(event));
    }
    events.clear();
}

Expectation threeOf(const test::Transmission& sent, std::size_t members) {
    return {.accepts = test::sentBlocks(sent.infos),
            .known = {},
            .burst = BurstExpectation{.member = kMember, .members = members}};
}

bool sameEvents(const std::vector<RxEvent>& a, const std::vector<RxEvent>& b) {
    return std::ranges::equal(a, b, [](const RxEvent& x, const RxEvent& y) {
        return x.kind == y.kind && x.member == y.member && x.info == y.info;
    });
}

// An old peer's burst through a card 200 ppm slow, then the new peer's three bursts through one
// 200 ppm fast, the new audio from stream sample `from` (on a decision step).
struct TwoPeers {
    test::Transmission old_sent;
    test::Transmission fresh_sent;
    std::vector<float> air;
    std::vector<float> fresh_air;
    SampleTime from = 0;
};

TwoPeers twoPeers() {
    TwoPeers peers;
    peers.fresh_sent = burstsOf(3);
    // The old peer's bytes are its own (burstsOf's would repeat the new bursts').
    constexpr std::size_t kBytes = kMember.code.info_bits / 8;
    test::appendBurst(
        peers.old_sent, kMember.modulation, kMember.code, 1.0,
        {test::randomInfo(kBytes, 41), test::randomInfo(kBytes, 42), test::randomInfo(kBytes, 43)});
    peers.old_sent.audio.resize(
        peers.old_sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    peers.air = test::throughCard(
        test::overTheAir(peers.old_sent.audio, {.snr_db = 10.0, .seed = 31}).audio, -200.0);
    peers.air.resize((peers.air.size() / 1024 + 1) * 1024, 0.0F);
    peers.from = static_cast<SampleTime>(peers.air.size());
    peers.fresh_air = test::throughCard(
        test::overTheAir(peers.fresh_sent.audio, {.snr_db = 10.0, .seed = 32}).audio, 200.0);
    peers.air.insert(peers.air.end(), peers.fresh_air.begin(), peers.fresh_air.end());
    return peers;
}

// What tells the receiver that the peer is another: a new session, or a listener's restarted clock.
enum class Told : std::uint8_t { NewSession, RestartedClock };

// The whole air under a window of four, the receiver told (and its expectation set) once the old
// burst's third member is reported.
Said acrossSessions(const TwoPeers& peers, Told told) {
    std::vector<std::vector<std::uint8_t>> all = peers.old_sent.infos;
    all.insert(all.end(), peers.fresh_sent.infos.begin(), peers.fresh_sent.infos.end());
    RobustReceiver receiver(Band::Wide, std::span(&kMember, 1), test::sentBlocks(all));
    Expectation old_window = threeOf(peers.old_sent, 4);
    old_window.accepts = test::sentBlocks(all);
    receiver.setExpectation(std::move(old_window), 0);
    Said said;
    std::vector<RxEvent> events;
    for (std::size_t at = 0; at < peers.air.size(); at += 1024) {
        const std::size_t take = std::min<std::size_t>(1024, peers.air.size() - at);
        receiver.push(std::span(peers.air).subspan(at, take), events);
        for (const RxEvent& event : events) {
            if (event.evidence.start >= peers.from) continue;
            said.old_decoded += event.kind == RxEventKind::FrameDecoded ? 1 : 0;
            if (event.member != 2 || said.reset) continue;
            if (told == Told::NewSession)
                receiver.newSession(peers.from);
            else
                receiver.restartClock(peers.from);
            receiver.setExpectation(threeOf(peers.fresh_sent, 3), peers.from);
            said.reset = true;
        }
        note(receiver, events, peers.from, said);
    }
    receiver.finish(events);
    note(receiver, events, peers.from, said);
    return said;
}

// The new peer's audio alone, to a fresh receiver.
Said freshly(const TwoPeers& peers) {
    RobustReceiver fresh(Band::Wide, std::span(&kMember, 1),
                         test::sentBlocks(peers.fresh_sent.infos));
    fresh.setExpectation(threeOf(peers.fresh_sent, 3), 0);
    Said said;
    std::vector<RxEvent> events;
    for (std::size_t at = 0; at < peers.fresh_air.size(); at += 1024) {
        const std::size_t take = std::min<std::size_t>(1024, peers.fresh_air.size() - at);
        fresh.push(std::span(peers.fresh_air).subspan(at, take), events);
        note(fresh, events, 0, said);
    }
    fresh.finish(events);
    note(fresh, events, 0, said);
    return said;
}

}  // namespace

// Through a card 200 ppm fast, the receiver learns the ratio from its own decoded members: one
// burst is never trusted, three give it within 3 ppm. A new session forgets it.
ULTRA_TEST(aReceiverLearnsItsPeersCardFromBursts) {
    const std::array<RobustShape, 1> shapes{kMember};
    const test::Transmission one = burstsOf(1);
    RobustReceiver first(Band::Wide, shapes, test::sentBlocks(one.infos));
    const Session alone = listen(
        first, one,
        test::throughCard(test::overTheAir(one.audio, {.snr_db = 10.0, .seed = 21}).audio, 200.0));
    CHECK(alone.decoded == 3 && alone.ratio == 1.0);

    const test::Transmission sent = burstsOf(3);
    RobustReceiver receiver(Band::Wide, shapes, test::sentBlocks(sent.infos));
    const Session three = listen(
        receiver, sent,
        test::throughCard(test::overTheAir(sent.audio, {.snr_db = 10.0, .seed = 22}).audio, 200.0));
    CHECK(three.decoded == 9);
    CHECK(std::abs(three.ratio - (1.0 + 200e-6)) < 3e-6);
    receiver.newSession(static_cast<SampleTime>(sent.audio.size()));
    CHECK(receiver.clockRatio() == 1.0);
}

// At 500 Hz too: a decoded member is timed against its own band's audio.
ULTRA_TEST(aReceiverLearnsItsPeersCardAt500Hz) {
    const RobustShape member = robustDataShape(*rungOfCode(RungCode{2}));
    test::Transmission sent;
    for (std::size_t b = 0; b < 3; ++b) {
        std::vector<std::vector<std::uint8_t>> infos(3);
        for (std::size_t k = 0; k < 3; ++k)
            infos[k] = test::randomInfo(member.code.info_bits / 8, 700 + 10 * b + k);
        test::appendMarkedBurst(sent, member, 1.0, std::move(infos),
                                tx::RobustAnchor{.band = Band::Narrow});
    }
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    RobustReceiver receiver(Band::Narrow, std::span(&member, 1), test::sentBlocks(sent.infos));
    const Session three = listen(
        receiver, sent,
        test::throughCard(test::overTheAir(sent.audio, {.snr_db = 10.0, .seed = 23}).audio, 200.0),
        member);
    std::printf("500 Hz: ratio %.1f ppm, %zu decoded\n", (three.ratio - 1.0) * 1e6, three.decoded);
    CHECK(three.decoded == 9);
    CHECK(std::abs(three.ratio - (1.0 + 200e-6)) < 3e-6);
}

// Each event carries the clock ratio its burst's places were laid with: the one in force when its
// chirp was found, never a later estimate, though the burst's own members move the model (link
// converts the burst's nominal length with it). Four bursts through a card 200 ppm fast, pushed 10
// ms at a time: each burst's events carry the ratio read after the burst before it.
ULTRA_TEST(aBurstsEventsCarryTheRatioItsChirpWasFoundUnder) {
    const std::array<RobustShape, 1> shapes{kMember};
    const test::Transmission sent = burstsOf(4);
    const std::vector<float> audio =
        test::throughCard(test::overTheAir(sent.audio, {.snr_db = 10.0, .seed = 23}).audio, 200.0);
    RobustReceiver receiver(Band::Wide, shapes, test::sentBlocks(sent.infos));
    receiver.setExpectation(threeOf(sent, 3), 0);
    std::vector<double> before_burst{1.0};  // then the ratio after each burst's last event
    std::vector<RxEvent> events;
    constexpr std::size_t kPiece = 480;
    const std::span<const float> heard(audio);
    for (std::size_t at = 0; at < heard.size(); at += kPiece) {
        const std::size_t seen = events.size();
        receiver.push(heard.subspan(at, std::min(kPiece, heard.size() - at)), events);
        for (std::size_t k = seen; k < events.size(); ++k)
            if (events[k].last) before_burst.push_back(receiver.clockRatio());
    }
    receiver.finish(events);
    CHECK(events.size() == 12 && before_burst.size() == 5);
    for (std::size_t k = 0; k < events.size() && k / 3 < before_burst.size(); ++k)
        CHECK(events[k].evidence.clock_ratio == before_burst[k / 3]);
    CHECK(before_burst.size() == 5 && before_burst[3] != 1.0 && before_burst[3] != before_burst[4]);
}

// A burst still being read when a new session starts teaches it nothing. An old peer's burst of
// three members through a card 200 ppm slow, under a window of four: the new session starts once
// its third member is reported, its empty fourth place still to be read. Then the new peer's three
// bursts through a card 200 ppm fast: the receiver says of them what a fresh one says of the same
// audio (kinds, indices, bytes, and its ratio after each burst within 1e-7: the detector's state
// before them is all that differs). Fails when the old line feeds the new model (one line at -200
// ppm and three at +200 never pass the t test). A restarted clock alone does the same.
ULTRA_TEST(aBurstPendingAcrossANewSessionTeachesItNothing) {
    const TwoPeers peers = twoPeers();
    const Said alone = freshly(peers);
    CHECK(alone.events.size() == 9 && alone.ratios.size() == 3);
    CHECK(!alone.ratios.empty() && std::abs(alone.ratios.back() - (1.0 + 200e-6)) < 3e-6);
    for (const Told told : {Told::NewSession, Told::RestartedClock}) {
        const Said joined = acrossSessions(peers, told);
        CHECK(joined.reset && joined.old_decoded == 3);
        CHECK(sameEvents(joined.events, alone.events));
        CHECK(joined.ratios.size() == 3);
        for (std::size_t b = 0; b < std::min(alone.ratios.size(), joined.ratios.size()); ++b)
            CHECK(std::abs(joined.ratios[b] - alone.ratios[b]) < 1e-7);
    }
}

// On ITU Good the paths' mean delay wanders within a burst like a slope, but not alike from burst
// to burst: four bursts through a card on the sender's clock leave the ratio at exactly 1.
ULTRA_TEST(aFadingChannelIsNotTakenForDrift) {
    const std::array<RobustShape, 1> shapes{kMember};
    const test::Transmission sent = burstsOf(4);
    RobustReceiver receiver(Band::Wide, shapes, test::sentBlocks(sent.infos));
    const test::Heard heard =
        test::overTheAir(sent.audio, {.snr_db = 15.0, .fading = sim::kItuGood, .seed = 23});
    const Session session = listen(receiver, sent, heard.audio);
    CHECK(session.decoded >= 8);
    CHECK(session.ratio == 1.0);
}

}  // namespace ultra::rx
