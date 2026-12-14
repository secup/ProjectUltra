// M3's data path end to end (docs/design/engine.md, The data path): two StationCores, Inline, over
// one simulated air, as test_station_core.cpp runs a call. A calls B with a file queued; B receives
// it whole and checked, A has it acknowledged, and the call ends.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "audio/playout.hpp"
#include "base/arq_limits.hpp"
#include "base/splitmix64.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

ULTRA_TEST(aFileCrossesACleanChannel) {
    Station a(settingsFor("VE2ABC", 1));
    Station b(settingsFor("W1AW", 2));
    const std::vector<std::uint8_t> file = fileOf(150, 5);  // 3 frames
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    const double took = run(a, b, 400.0);
    CHECK(a.saw(StationEventKind::Connected) && b.saw(StationEventKind::Connected));
    CHECK(b.saw(StationEventKind::FileReceived));
    CHECK(a.saw(StationEventKind::FileSent) && !a.saw(StationEventKind::TransferFailed));
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
    // One verdict per ACK window, each answering: A keyed its bursts and its Disconnect beside the
    // call's Connect, and B keyed its ConnectAck and one ACK a burst.
    const std::ptrdiff_t acks = a.count(StationEventKind::AckHeard);
    CHECK(acks >= 1 && acks == a.answered && acks == b.sent - 1);
    // A hung up once its file was acknowledged: B's call ends on A's Disconnect, well before its
    // link-lost timer could (180 s), and a received file is never a failure.
    CHECK(b.saw(StationEventKind::Disconnected) && !b.saw(StationEventKind::TransferFailed));
    CHECK(took > 0.0 && took < 120.0);
}

ULTRA_TEST(aFileCrossesANoisyChannel) {
    // Delivery under noise (Codex on 0ae149fa: elapsed time is no proxy for the rung, so none is
    // claimed here): at this level the rate stays on 16-FSK and an occasional frame is lost, the
    // file goes over many turns, arrives whole, and both calls end cleanly. Seeds 1-6 passed at
    // this level when it was chosen; at 1.5x it the handshake itself fails. Sanitizer-sized: one
    // seed, the same states (several turns, each asserted below).
    const std::uint64_t seeds = test::kSanitizerSized ? 1 : 3;
    for (std::uint64_t seed = 1; seed <= seeds; ++seed) {
        Station a(settingsFor("VE2ABC", seed));
        Station b(settingsFor("W1AW", seed + 10));
        const std::vector<std::uint8_t> file = fileOf(400, seed);  // 8 frames
        CHECK(a.core.sendFile(file));
        CHECK(a.core.call(callsignOf("W1AW")));
        CHECK(run(a, b, 900.0, kNoisy, seed) > 0.0);  // both ended and settled
        CHECK(a.answered >= 2);                       // the file went over several turns
        CHECK(a.count(StationEventKind::FileSent) == 1 && !a.saw(StationEventKind::TransferFailed));
        CHECK(a.saw(StationEventKind::Disconnected));
        CHECK(b.count(StationEventKind::FileReceived) == 1);
        CHECK(!b.saw(StationEventKind::TransferFailed) && b.saw(StationEventKind::Disconnected));
        std::vector<std::uint8_t> received;
        CHECK(b.core.takeFile(received) && received == file);
    }
}

ULTRA_TEST(aReceivedFileWaitsForRoomInTheTakeQueue) {
    // Codex on 90b2681a: five transfers to one station whose frontend takes nothing. Every file the
    // sender saw acknowledged is kept: FileReceived only once takeFile() has it to give.
    Station a(settingsFor("VE2ABC", 3));
    Station b(settingsFor("W1AW", 4));
    Air air{0, 31, 32};
    std::vector<std::vector<std::uint8_t>> files;
    for (std::ptrdiff_t k = 1; k <= 5; ++k) {
        files.push_back(fileOf(40, static_cast<std::uint64_t>(k)));
        CHECK(a.core.sendFile(files.back()));
        CHECK(a.core.call(callsignOf("W1AW")));
        CHECK(runUntil(a, b, air, 200.0, [&] {
                  return a.count(StationEventKind::FileSent) == k &&
                         b.count(StationEventKind::Disconnected) == k;
              }) > 0.0);
        CHECK(a.count(StationEventKind::FileSent) == k);
    }
    CHECK(b.count(StationEventKind::FileReceived) == 4);  // the queue holds four
    std::vector<std::uint8_t> received;
    for (std::size_t k = 0; k < 4; ++k)
        CHECK(b.core.takeFile(received) && received == files[k]);
    (void)runUntil(a, b, air, 1.0, [] { return false; });
    CHECK(b.count(StationEventKind::FileReceived) == 5);
    CHECK(b.core.takeFile(received) && received == files[4]);
    CHECK(!b.core.takeFile(received));
}

ULTRA_TEST(aSenderNeverAnsweredFailsWhenItsSendsRunOut) {
    // Codex on 90b2681a, fa270e85: once the call is up, nothing from B reaches A. A's first frame
    // goes in exactly kMaxSends bursts at the bottom rung (no rung below to step down to), then
    // planning finds its sends spent: one failure and one Disconnect, before link loss could fire.
    Station a(settingsFor("VE2ABC", 5));
    Station b(settingsFor("W1AW", 6));
    Air air{0, 41, 42};
    CHECK(a.core.sendFile(fileOf(100, 9)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, [&] { return a.saw(StationEventKind::Connected); }) > 0.0);
    a.deaf_to_peer = true;
    CHECK(runUntil(a, b, air, 400.0, [&] {
              return a.saw(StationEventKind::TransferFailed) &&
                     a.saw(StationEventKind::Disconnected);
          }) > 0.0);
    const SampleTime connected = a.timeOf(StationEventKind::Connected);
    const SampleTime failed = a.timeOf(StationEventKind::TransferFailed);
    // In this one clean handshake every key-down between them is a DATA burst.
    const auto bursts = std::count_if(a.sent_at.begin(), a.sent_at.end(), [&](SampleTime end) {
        return end > connected && end <= failed;
    });
    CHECK(bursts == kMaxSends);
    CHECK(a.count(StationEventKind::AckHeard) == kMaxSends && a.answered == 0);
    CHECK(a.count(StationEventKind::TransferFailed) == 1);
    CHECK(a.failed_why == std::vector<TransferEnd>{TransferEnd::SendsSpent});
    CHECK(a.count(StationEventKind::Disconnected) == 1 && !a.saw(StationEventKind::FileSent));
    // Link loss cannot fire before 180 s of air past B's ConnectAck (A's last evidence).
    CHECK(failed > 0 && failed < kLinkLost);
}

ULTRA_TEST(aCallCutBothWaysMidFileFailsOnLinkLostAtBothEnds) {
    // Each end says why its transfer failed (TransferEnd): both paths go once B has part of the
    // file, so nothing either sends is heard (Mac on 77a724ca: with only A's path cut, B's
    // Disconnect reached A or met A's resend by alignment alone). Each fails on link lost 180 s
    // after its own last evidence, a signal start before the cut; which end's came last depends
    // on where the cut falls (A's next burst may have begun), so neither is asked to fail first.
    Station a(settingsFor("VE2ABC", 13));
    Station b(settingsFor("W1AW", 14));
    Air air{0, 51, 52};
    CHECK(a.core.sendFile(fileOf(1500, 4)));
    CHECK(a.core.call(callsignOf("W1AW")));
    const double cut = runUntil(a, b, air, 120.0, [&] { return a.answered >= 1; });
    CHECK(cut > 0.0);
    a.deaf_to_peer = true;
    b.deaf_to_peer = true;
    CHECK(runUntil(a, b, air, 600.0, [&] {
              return b.saw(StationEventKind::TransferFailed) &&
                     a.saw(StationEventKind::TransferFailed) &&
                     a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    CHECK(b.failed_why == std::vector<TransferEnd>{TransferEnd::LinkLost});
    CHECK(a.failed_why == std::vector<TransferEnd>{TransferEnd::LinkLost});
    // Each end's last evidence lies within one exchange (a longest burst, its ACK and both
    // stations' turnarounds, under 30 s) before the cut, and its timer runs out within a second
    // of decisions after 180 s of air past it.
    const auto cut_at = static_cast<SampleTime>(cut * 48000.0);
    for (const Station* s : {&a, &b}) {
        const SampleTime failed = s->timeOf(StationEventKind::TransferFailed);
        CHECK(failed > cut_at + kLinkLost - SampleTime{30} * 48000);
        CHECK(failed <= cut_at + kLinkLost + 48000);
    }
    CHECK(!b.saw(StationEventKind::FileReceived) && !a.saw(StationEventKind::FileSent));
}

ULTRA_TEST(aSenderHangingUpMidFileEndsTheReceiversTransfer) {
    // A transfer the peer's Disconnect ends says so (PeerClosed): it used to drop with only
    // Disconnected, which a sweep classifying on TransferEnd never saw. The sender times its
    // Disconnect to when the receiver hears, so it arrives; its own end is its operator's.
    Station a(settingsFor("VE2ABC", 13));
    Station b(settingsFor("W1AW", 14));
    Air air{0, 51, 52};
    CHECK(a.core.sendFile(fileOf(1500, 4)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 120.0, [&] { return a.answered >= 1; }) > 0.0);
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, 120.0, [&] {
              return b.saw(StationEventKind::TransferFailed) &&
                     b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    CHECK(b.failed_why == std::vector<TransferEnd>{TransferEnd::PeerClosed});
    CHECK(b.count(StationEventKind::TransferFailed) == 1);
    CHECK(a.failed_why.empty());
    CHECK(!b.saw(StationEventKind::FileReceived) && !a.saw(StationEventKind::FileSent));
}

}  // namespace ultra::engine
