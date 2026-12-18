// A receiver's hang-up (docs/design/link.md, Close; Codex on ce5382d8): B, heard only in its ACK
// turn, answers A's burst with Close instead of keying a Disconnect into A's retry. A's transfer
// fails PeerClosed and its Disconnect confirms; nothing overlaps on the air; B takes calls again.

#include <cstdint>
#include <utility>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "session/call_control.hpp"
#include "tx/ack_tx.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr SampleTime kSecond = samplesFromMs(1000);

// Half-duplex: no two transmissions of A and B share a sample.
void checkNoOverlap(const Station& a, const Station& b) {
    for (const auto& x : transmissions(a))
        for (const auto& y : transmissions(b))
            CHECK(x.second < y.first || y.second < x.first);
}

// A key-down of one long control frame (an Ident's), from its first to its last audible sample: the
// frame's ramps may end on a zero sample each side.
bool isOneLongFrame(const std::pair<SampleTime, SampleTime>& span) {
    const SampleTime frame = session::CallControl::longFrameSamples(Band::Wide);
    return span.second - span.first < frame && span.second - span.first >= frame - 4;
}

// After the hang-up B keys only ACK turns (its Close), at least one, and no Disconnect: at most its
// Ident (it keyed ACKs without its callsign) once A's Disconnect is over, its last key-down. The
// Ident is told by its length, one long control frame (its first and last audible samples): its
// ControlSent comes with its report, which a run stopped once the air settled may not have taken.
void checkOnlyCloses(const Station& b, SampleTime hung) {
    const auto spans = transmissions(b);
    int turns = 0;
    for (std::size_t i = 0; i < spans.size(); ++i) {
        if (spans[i].first < hung) continue;
        if (spans[i].second - spans[i].first <= tx::ackShapeFor(kNoRung).rendered_samples) {
            ++turns;
            continue;
        }
        CHECK(i + 1 == spans.size() && isOneLongFrame(spans[i]));
    }
    CHECK(turns >= 1);
    CHECK(!b.controls_sent.empty() && b.controls_sent.back().control == session::ControlJob::Ident);
}

// A calls B with a new file: delivered once, whole.
void checkNextTransfer(Station& a, Station& b, Air& air) {
    const std::vector<std::uint8_t> file = fileOf(100, 7);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 300.0, [&] {
              return a.count(StationEventKind::FileSent) == 1 &&
                     b.count(StationEventKind::Disconnected) == 2;
          }) > 0.0);
    CHECK(b.count(StationEventKind::FileReceived) == 1);
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
}

// Transmissions of `station` ended in (from, to] (a key-down right after another may read as
// one with it).
int keyDownsEnded(const Station& station, SampleTime from, SampleTime to) {
    int n = 0;
    for (const auto& span : transmissions(station))
        n += span.second > from && span.second <= to;
    return n;
}

// B hangs up at `hung`; A's transfer must end on B's Close, then B takes a new call.
void checkClosed(Station& a, Station& b, Air& air, SampleTime hung) {
    CHECK(b.saw(StationEventKind::Disconnected) &&
          b.timeOf(StationEventKind::Disconnected) <= hung + kSecond);
    CHECK(runUntil(a, b, air, 200.0, [&] {
              return a.saw(StationEventKind::TransferFailed) &&
                     a.saw(StationEventKind::Disconnected);
          }) > 0.0);
    CHECK(a.failed_why == std::vector<TransferEnd>{TransferEnd::PeerClosed});
    CHECK(a.timeOf(StationEventKind::TransferFailed) < hung + 60 * kSecond);
    CHECK(!b.saw(StationEventKind::TransferFailed) && !b.saw(StationEventKind::FileReceived));
    checkOnlyCloses(b, hung);
    checkNoOverlap(a, b);
    // A's Disconnect ended B's closing: B answers the next call.
    checkNextTransfer(a, b, air);
}

}  // namespace

ULTRA_TEST(aReceiverHangingUpMidBurstClosesInItsAckTurn) {
    Station a(settingsFor("VE2ABC", 21));
    Station b(settingsFor("W1AW", 22));
    Air air{0, 81, 82};
    CHECK(a.core.sendFile(fileOf(1500, 6)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, [&] { return a.saw(StationEventKind::Connected); }) > 0.0);
    // Codex's trace: a second into A's first burst, B hangs up. B has heard the chirp; nothing of
    // the burst is decided yet.
    SampleTime keyed = 0;
    while (keyed < kSecond && air.at < 120 * kSecond) {
        step(a, b, air, kQuiet);
        keyed = a.airAt(air.at - 1) != 0.0F ? keyed + static_cast<SampleTime>(kPeriod) : keyed;
    }
    CHECK(keyed >= kSecond && a.core.transmitting());
    const SampleTime hung = air.at;
    CHECK(b.core.hangUp());
    step(a, b, air, kQuiet);
    checkClosed(a, b, air, hung);
}

ULTRA_TEST(aReceiverHangingUpBetweenBurstsClosesInTheNextAckTurn) {
    Station a(settingsFor("VE2ABC", 23));
    Station b(settingsFor("W1AW", 24));
    Air air{0, 83, 84};
    CHECK(a.core.sendFile(fileOf(1500, 8)));
    CHECK(a.core.call(callsignOf("W1AW")));
    // A heard B's first ACK: its next burst is about to key.
    while (a.answered == 0 && air.at < 200 * kSecond)
        step(a, b, air, kQuiet);
    CHECK(a.answered == 1 && !b.core.transmitting());
    const SampleTime hung = air.at;
    CHECK(b.core.hangUp());
    step(a, b, air, kQuiet);
    checkClosed(a, b, air, hung);
}

ULTRA_TEST(aReceiverHangingUpDuringARetryAfterAFadeClosesInItsTurn) {
    // Codex on f81feaf5: after B's first answer it hears nothing of A's bursts (a fade), so its
    // last evidence is A's first burst, over 38 s back by the retry it hears again. A hang-up a
    // second into that retry must not read the input cursor as silence and key the held Disconnect
    // into it: the retry, still undecided, gets its Close.
    Station a(settingsFor("VE2ABC", 25));
    Station b(settingsFor("W1AW", 26));
    Air air{0, 85, 86};
    CHECK(a.core.sendFile(fileOf(1500, 9)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, [&] { return a.saw(StationEventKind::Connected); }) > 0.0);
    // The first burst answered: B's last evidence (its start) is before now.
    while (a.answered == 0 && air.at < 120 * kSecond)
        step(a, b, air, kQuiet);
    CHECK(a.answered == 1);
    const SampleTime last_heard = air.at;
    b.deaf_to_peer = true;
    // Until the next retry would start past B's 38 s of silence (two of the longest bursts): B
    // hears again between two bursts.
    while ((air.at < last_heard + 40 * kSecond || a.core.transmitting()) && air.at < 300 * kSecond)
        step(a, b, air, kQuiet);
    CHECK(a.answered == 1 && !a.core.transmitting() && !a.saw(StationEventKind::TransferFailed));
    b.deaf_to_peer = false;
    SampleTime keyed = 0;
    while (keyed < kSecond && air.at < 400 * kSecond) {
        step(a, b, air, kQuiet);
        keyed = a.airAt(air.at - 1) != 0.0F ? keyed + static_cast<SampleTime>(kPeriod) : keyed;
    }
    CHECK(keyed >= kSecond && a.core.transmitting());
    const SampleTime hung = air.at;
    CHECK(b.core.hangUp());
    step(a, b, air, kQuiet);
    checkClosed(a, b, air, hung);
}

ULTRA_TEST(aSenderRedialingAfterALostConfirmationIsAnsweredAtOnce) {
    // Codex on 144d6ee4: B misses A's confirming Disconnect, so it still closes the old call when
    // A calls again at once. A's Connect under a new seq ends the closing: B answers the first.
    Station a(settingsFor("VE2ABC", 27));
    Station b(settingsFor("W1AW", 28));
    Air air{0, 87, 88};
    CHECK(a.core.sendFile(fileOf(1500, 2)));
    CHECK(a.core.call(callsignOf("W1AW")));
    while (a.answered == 0 && air.at < 120 * kSecond)
        step(a, b, air, kQuiet);
    CHECK(b.core.hangUp());
    // B's Close fails A's transfer; B hears none of A's Disconnect.
    while (!a.saw(StationEventKind::TransferFailed) && air.at < 200 * kSecond)
        step(a, b, air, kQuiet);
    // Step until A's Disconnect is off the air (B, deaf, does not hear it).
    b.deaf_to_peer = true;
    const int sent = a.sent;
    while ((a.sent == sent || a.core.transmitting()) && air.at < 260 * kSecond)
        step(a, b, air, kQuiet);
    CHECK(a.sent > sent && a.saw(StationEventKind::Disconnected));
    CHECK(a.failed_why == std::vector<TransferEnd>{TransferEnd::PeerClosed});
    b.deaf_to_peer = false;
    const SampleTime redial = air.at;
    checkNextTransfer(a, b, air);
    // One Connect: the first was answered.
    CHECK(b.count(StationEventKind::Connected) == 2);
    SampleTime connected = -1;
    for (std::size_t i = 0; i < a.events.size(); ++i)
        if (a.events[i] == StationEventKind::Connected && a.times[i] > redial)
            connected = a.times[i];
    CHECK(connected > 0 && keyDownsEnded(a, redial, connected) == 1);
    checkNoOverlap(a, b);
}

// B hangs up after A's first burst is answered and calls A: at once (the Connect queued behind the
// held Disconnect) or, `late`, a second after A's confirming Disconnect left the air (the closing
// already over). Either way the Connect waits until A, slow back to receive (2 s), hears: A
// answers the first Connect.
void checkRedialWhileClosing(bool late, std::uint64_t seed) {
    Station a(slowToHear("VE2ABC", seed));
    Station b(settingsFor("W1AW", seed + 1));
    Air air{0, seed + 2, seed + 3};
    CHECK(a.core.sendFile(fileOf(1500, 3)));
    CHECK(a.core.call(callsignOf("W1AW")));
    while (a.answered == 0 && air.at < 120 * kSecond)
        step(a, b, air, kQuiet);
    const SampleTime hung = air.at;
    CHECK(b.core.hangUp());
    if (late) {
        while (!a.saw(StationEventKind::Disconnected) && air.at < 300 * kSecond)
            step(a, b, air, kQuiet);
        while (a.core.transmitting() && air.at < 300 * kSecond)
            step(a, b, air, kQuiet);
        const SampleTime off_air = air.at;
        while (air.at < off_air + kSecond)
            step(a, b, air, kQuiet);
    }
    CHECK(b.core.call(callsignOf("VE2ABC")));
    CHECK(runUntil(a, b, air, 300.0, [&] {
              return b.count(StationEventKind::Connected) == 2 &&
                     a.count(StationEventKind::Connected) == 2;
          }) > 0.0);
    CHECK(a.failed_why == std::vector<TransferEnd>{TransferEnd::PeerClosed});
    // B keyed its Close(s), then exactly one Connect before the new call came up.
    SampleTime connected = -1;
    for (std::size_t i = 0; i < b.events.size(); ++i)
        if (b.events[i] == StationEventKind::Connected && b.times[i] > hung) connected = b.times[i];
    int connects = 0;
    SampleTime connect_start = -1;
    for (const auto& span : transmissions(b)) {
        if (span.first < hung || span.first >= connected ||
            span.second - span.first <= tx::ackShapeFor(kNoRung).rendered_samples)
            continue;
        ++connects;
        connect_start = span.first;
    }
    CHECK(connected > 0 && connects == 1);
    // The Connect keys once A hears again after its Disconnect (A's last key-down before it): its
    // 2 s recovery past the frame, plus its announced tail and the guard, within 0.1 s. Timed on
    // a long frame's length, it keys over a second late.
    SampleTime disconnect_end = -1;
    for (const auto& span : transmissions(a))
        if (span.second < connect_start) disconnect_end = span.second;
    CHECK(disconnect_end > 0 && connect_start >= disconnect_end + 96000 &&
          connect_start <= disconnect_end + 96000 + 4800);
    checkNoOverlap(a, b);
}

ULTRA_TEST(aReceiverRedialingWhileClosingCallsOnceThePeerHears) {
    // Codex on 144d6ee4: the Connect queued behind the held Disconnect.
    checkRedialWhileClosing(false, 29);
}

ULTRA_TEST(aReceiverRedialingJustAfterItsCloseIsConfirmedCallsOnceThePeerHears) {
    // Codex on 0794985f: the confirmation already processed, nothing queued to floor.
    checkRedialWhileClosing(true, 35);
}

ULTRA_TEST(aClosingReceiverWithARedialQueuedIsNotSettled) {
    // Codex on 0794985f: a Connect behind the held Disconnect can still go on the air.
    Station a(settingsFor("VE2ABC", 39));
    Station b(settingsFor("W1AW", 40));
    Air air{0, 95, 96};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, [&] {
              return a.saw(StationEventKind::Connected) && b.saw(StationEventKind::Connected);
          }) > 0.0);
    CHECK(b.core.hangUp());
    CHECK(b.core.call(callsignOf("K1ABC")));
    for (int i = 0; i < 100; ++i)
        step(a, b, air, kQuiet);
    CHECK(b.saw(StationEventKind::Calling) && !b.core.settled());
    CHECK(b.core.hangUp());
    CHECK(runUntil(a, b, air, 30.0, [&] { return b.core.settled(); }) > 0.0);
}

ULTRA_TEST(aReceiverHangingUpDuringTheRetryOfALostFirstBurstClosesInItsTurn) {
    // Codex on d533d010: B never hears A's first burst, so no DATA event of the call came; the
    // retry starts more than 2 x kMaxBurstSamples after A's Connect. A hang-up during it must
    // answer it with Close, not key the held Disconnect into it.
    Station a(slowToHear("VE2ABC", 31));
    Station b(slowToHear("W1AW", 32));
    Air air{0, 91, 92};
    CHECK(a.core.sendFile(fileOf(1500, 4)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, [&] {
              return a.saw(StationEventKind::Connected) && b.saw(StationEventKind::Connected);
          }) > 0.0);
    // B misses all of A's first burst.
    while (!a.core.transmitting() && air.at < 120 * kSecond)
        step(a, b, air, kQuiet);
    b.deaf_to_peer = true;
    while (a.core.transmitting() && air.at < 120 * kSecond)
        step(a, b, air, kQuiet);
    b.deaf_to_peer = false;
    // The retry: B hangs up 1 s into it.
    while (!a.core.transmitting() && air.at < 200 * kSecond)
        step(a, b, air, kQuiet);
    const SampleTime retry = air.at;
    while (air.at < retry + kSecond)
        step(a, b, air, kQuiet);
    CHECK(a.answered == 0 && a.core.transmitting() && !b.saw(StationEventKind::FileReceived));
    const SampleTime hung = air.at;
    CHECK(b.core.hangUp());
    step(a, b, air, kQuiet);
    checkClosed(a, b, air, hung);
}

ULTRA_TEST(aClosingReceiverIsSettledWithItsHeldDisconnect) {
    // The held Disconnect never keys on silence: a station whose only job is it is settled.
    Station a(settingsFor("VE2ABC", 33));
    Station b(settingsFor("W1AW", 34));
    Air air{0, 93, 94};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, [&] {
              return a.saw(StationEventKind::Connected) && b.saw(StationEventKind::Connected);
          }) > 0.0);
    CHECK(b.core.hangUp());
    CHECK(runUntil(a, b, air, 30.0, [&] { return b.core.settled(); }) > 0.0);
    CHECK(b.saw(StationEventKind::Disconnected) && transmissions(b).size() == 1);
}

ULTRA_TEST(aClosingCallsLifetimeIsFixedAtTheHangUp) {
    // Codex on b691c307: no DATA event extends the closing (a failed decode of a foreign chirp on
    // the expected mark is one). A never hears B after its first ACK, so it retries until its own
    // link-lost timer ends its side; each retry is answered with Close. B misses A's Disconnect,
    // so its queued call to another station keys at the hang-up + 180 s + 3 x
    // kMaxKeyDownSpanSamples, not at A's last burst + that.
    Station a(settingsFor("VE2ABC", 41));
    Station b(settingsFor("W1AW", 42));
    Air air{0, 97, 98};
    CHECK(a.core.sendFile(fileOf(1500, 5)));
    CHECK(a.core.call(callsignOf("W1AW")));
    while (a.answered == 0 && air.at < 120 * kSecond)
        step(a, b, air, kQuiet);
    CHECK(a.answered == 1);
    a.deaf_to_peer = true;
    const SampleTime hung = air.at;
    CHECK(b.core.hangUp());
    CHECK(b.core.call(callsignOf("K1ABC")));
    SampleTime connect = -1;
    int seen = b.sent;
    while (connect < 0 && air.at < hung + 400 * kSecond) {
        step(a, b, air, kQuiet);
        b.deaf_to_peer = a.saw(StationEventKind::TransferFailed);
        if (b.sent == seen) continue;  // the air is scanned once per transmission B reports
        seen = b.sent;
        for (const auto& span : transmissions(b))
            if (span.first > hung &&
                span.second - span.first > tx::ackShapeFor(kNoRung).rendered_samples)
                connect = span.first;
    }
    // Each of the three turns can take the full 1.5 s lead before its 19 s burst.
    // A queued call may wait longer for decided silence, but must never key early.
    constexpr SampleTime kSpan = samplesFromMs(1500) + 19 * kSecond;
    constexpr SampleTime kLifetime = 180 * kSecond + 3 * kSpan;
    static_assert(kMaxKeyDownSpanSamples == kSpan);
    CHECK(connect >= hung + kLifetime);
    CHECK(connect <= hung + kLifetime + 10 * kSecond);
    // B answered A's retries in the meantime, each with Close.
    int closes = 0;
    for (const auto& span : transmissions(b))
        closes += span.first > hung && span.first < connect;
    CHECK(closes >= 1);
    CHECK(a.failed_why == std::vector<TransferEnd>{TransferEnd::LinkLost});
    checkNoOverlap(a, b);
}

}  // namespace ultra::engine
