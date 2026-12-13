// A receiver's hang-up (docs/design/link.md, Close; Codex on ce5382d8): B, heard only in its ACK
// turn, answers A's burst with Close instead of keying a Disconnect into A's retry. A's transfer
// fails PeerClosed and its Disconnect confirms; nothing overlaps on the air; B takes calls again.

#include <cstdint>
#include <vector>

#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "tx/ack_tx.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr SampleTime kSecond = 48000;

// Half-duplex: no two transmissions of A and B share a sample.
void checkNoOverlap(const Station& a, const Station& b) {
    for (const auto& x : transmissions(a))
        for (const auto& y : transmissions(b))
            CHECK(x.second < y.first || y.second < x.first);
}

// After the hang-up B keys only ACK turns (its Close), at least one, and no Disconnect.
void checkOnlyCloses(const Station& b, SampleTime hung) {
    int turns = 0;
    for (const auto& span : transmissions(b)) {
        if (span.first < hung) continue;
        ++turns;
        CHECK(span.second - span.first <= tx::renderedAckSamples());
    }
    CHECK(turns >= 1);
}

// B hangs up at `hung`; A's transfer must end on B's Close, then B takes a new call.
void checkClosed(Station& a, Station& b, Air& air, SampleTime hung) {
    CHECK(b.saw(StationEventKind::Disconnected) &&
          b.timeOf(StationEventKind::Disconnected) <= hung + kSecond);
    CHECK(runUntil(a, b, air, 200.0, kQuiet, [&] {
              return a.saw(StationEventKind::TransferFailed) &&
                     a.saw(StationEventKind::Disconnected);
          }) > 0.0);
    CHECK(a.failed_why == std::vector<TransferEnd>{TransferEnd::PeerClosed});
    CHECK(a.timeOf(StationEventKind::TransferFailed) < hung + 60 * kSecond);
    CHECK(!b.saw(StationEventKind::TransferFailed) && !b.saw(StationEventKind::FileReceived));
    checkOnlyCloses(b, hung);
    checkNoOverlap(a, b);
    // A's Disconnect ended B's closing: B answers the next call.
    CHECK(a.core.sendFile(fileOf(100, 7)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 300.0, kQuiet, [&] {
              return a.count(StationEventKind::FileSent) == 1 &&
                     b.count(StationEventKind::Disconnected) == 2;
          }) > 0.0);
}

}  // namespace

ULTRA_TEST(aReceiverHangingUpMidBurstClosesInItsAckTurn) {
    Station a(settingsFor("VE2ABC", 21));
    Station b(settingsFor("W1AW", 22));
    Air air{0, 81, 82};
    CHECK(a.core.sendFile(fileOf(1500, 6)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, kQuiet, [&] { return a.saw(StationEventKind::Connected); }) >
          0.0);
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
    CHECK(runUntil(a, b, air, 60.0, kQuiet, [&] { return a.saw(StationEventKind::Connected); }) >
          0.0);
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

}  // namespace ultra::engine
