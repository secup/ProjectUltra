// M5 slice 1: control frames under the OFDM anchor (Codex on f40ed977, P1). The OFDM burst's
// anchor is the wide chirp every robust control frame opens with (sync::ofdmChirp(kWideOfdm) is
// kWideChirp), and a first burst and a control frame are both UpDown: a receiver expecting a
// burst must still hear a Connect, a Disconnect or any control frame (the CRC decides, never the
// chirp). Each case would otherwise read the frame as a burst of failed members.

#include <cstdint>
#include <vector>

#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr SampleTime kSecond = 48000;
constexpr double kLevel = 0.014;  // A's bursts about 20 dB over the noise in 3 kHz (station_ofdm)

// B's call ended on A's Disconnect: within a second (its decode) of the Disconnect leaving the
// air, and B keyed nothing after it began (a burst's phantom ACK would).
void checkHeardTheDisconnect(const Station& a, const Station& b) {
    const auto mine = transmissions(a);
    CHECK(!mine.empty() && b.saw(StationEventKind::Disconnected));
    if (mine.empty()) return;
    const auto& disconnect = mine.back();
    CHECK(b.timeOf(StationEventKind::Disconnected) <= disconnect.second + kSecond);
    for (const auto& span : transmissions(b))
        CHECK(span.first < disconnect.first);
}

}  // namespace

// The transfer's end: A's Disconnect follows B's last ACK, with B expecting a burst.
ULTRA_TEST(anOfdmReceiverHearsTheDisconnectAfterTheLastBurst) {
    Station a(ofdmSettingsFor("VE2ABC", 1));
    Station b(ofdmSettingsFor("W1AW", 2));
    CHECK(a.core.sendFile(fileOf(6000, 5)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(run(a, b, 300.0, kLevel) > 0.0);
    CHECK(b.saw(StationEventKind::FileReceived) && a.saw(StationEventKind::FileSent));
    checkHeardTheDisconnect(a, b);
}

// A hangs up after its first burst is answered: its Disconnect arrives while B expects the next
// burst.
ULTRA_TEST(anOfdmReceiverHearsADisconnectMidTransfer) {
    Station a(ofdmSettingsFor("VE2ABC", 3));
    Station b(ofdmSettingsFor("W1AW", 4));
    Air air{0, 91, 92, kLevel};
    CHECK(a.core.sendFile(fileOf(20000, 6)));
    CHECK(a.core.call(callsignOf("W1AW")));
    while (a.answered == 0 && air.at < 120 * kSecond)
        step(a, b, air, kLevel);
    CHECK(a.answered == 1);
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, 120.0, [&] {
              return a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    CHECK(!b.saw(StationEventKind::FileReceived));
    checkHeardTheDisconnect(a, b);
}

// The answerer's first ConnectAck is lost: its data expectation is already set (from the reply's
// commit), so A's Connect retry arrives under it. B answers the retry with a second ConnectAck
// (no ACK: no burst was read), and the call and the file go through.
ULTRA_TEST(anOfdmAnswererHearsTheConnectRetryAfterItsLostConnectAck) {
    Station a(ofdmSettingsFor("VE2ABC", 5));
    Station b(ofdmSettingsFor("W1AW", 6));
    Air air{0, 93, 94, kLevel};
    const std::vector<std::uint8_t> file = fileOf(3000, 7);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    a.deaf_to_peer = true;  // A hears none of B's first ConnectAck
    while ((b.sent == 0 || air.at < b.sent_at.front() + kSecond) && air.at < 60 * kSecond)
        step(a, b, air, kLevel);
    CHECK(b.sent == 1 && !a.saw(StationEventKind::Connected));
    a.deaf_to_peer = false;
    CHECK(runUntil(a, b, air, 300.0, [&] {
              return a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
    // B's first two key-downs are both ConnectAcks: the same length.
    const auto theirs = transmissions(b);
    CHECK(theirs.size() >= 2);
    if (theirs.size() >= 2) {
        const SampleTime first = theirs[0].second - theirs[0].first;
        const SampleTime second = theirs[1].second - theirs[1].first;
        CHECK(second >= first - static_cast<SampleTime>(kPeriod) &&
              second <= first + static_cast<SampleTime>(kPeriod));
    }
    CHECK(b.count(StationEventKind::Connected) == 1);
}

}  // namespace ultra::engine
