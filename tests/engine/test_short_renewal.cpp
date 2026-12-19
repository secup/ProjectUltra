// Identity without a DATA prefix. A short call with no file still keys its public Ident.
// After a lost frame 4 the full Connect proves the renewed call alone.

#include <algorithm>
#include <cstdint>
#include <vector>

#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "session/call_control.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using Kind = StationEventKind;

void loseShortConnectAck(Station& a, Station& b, Air& air) {
    using session::ControlJob;
    // Only ShortConnectAck goes from B to A between ShortConnect and the full Connect.
    while (a.sent < 3 && air.at < kLinkLost) {
        a.deaf_to_peer = a.sent == 2;
        step(a, b, air, kQuiet);
    }
    a.deaf_to_peer = false;
    CHECK(a.controls_sent.size() == 3 && a.controls_sent[1].control == ControlJob::ShortConnect &&
          a.controls_sent[2].control == ControlJob::Connect);
    CHECK(b.sent == 2 && b.controls_sent.size() == 2 &&
          b.controls_sent[1].control == ControlJob::ShortConnectAck);
}

}  // namespace

ULTRA_TEST(aShortCallWithoutDataStillKeysItsPublicIdent) {
    using session::ControlJob;
    auto caller = settingsFor("VE2ABC", 1);
    auto callee = settingsFor("W1AW", 2);
    caller.short_attempts = 1;
    callee.short_attempts = 1;
    Station a{caller};
    Station b{callee};
    Air air{0, 11, 22};
    CHECK(a.core.call(callee.callsign));
    while (b.identified.empty() && air.at < kLinkLost)
        step(a, b, air, kQuiet);
    CHECK(a.connected.size() == 1 && a.connected.front().short_call);
    CHECK(b.connected.size() == 1 && b.connected.front().short_call);
    CHECK(a.controls_sent.size() == 3 && a.controls_sent.back().control == ControlJob::Ident);
    CHECK(a.sent == 3 && b.sent == 2);
    CHECK(b.identified.size() == 1 &&
          b.identified.front().peer == wire::hashCallsign(caller.callsign));
    if (!b.identified.empty() && !b.connected.empty())
        CHECK(b.identified.front().seq == b.connected.front().seq);
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, 60, [&] { return b.saw(Kind::Disconnected); }) >= 0);
    CHECK(a.sent == 4 && b.sent == 3);
    CHECK(a.controls_sent.size() == 4 && a.controls_sent.back().control == ControlJob::Disconnect);
    CHECK(b.controls_sent.size() == 3 && b.controls_sent.back().control == ControlJob::Ident);
    CHECK(!a.saw(Kind::AckHeard) && !a.saw(Kind::FileSent) && !b.saw(Kind::FileReceived));
}

ULTRA_TEST(aLostShortConnectAckIdentifiesTheRenewedCall) {
    auto caller = settingsFor("VE2ABC", 1);
    auto callee = settingsFor("W1AW", 2);
    caller.short_attempts = 1;
    callee.short_attempts = 1;
    Station a{caller};
    Station b{callee};
    Air air{0, 11, 22};
    const auto file = fileOf(16, 5);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callee.callsign));
    loseShortConnectAck(a, b, air);

    // B can report the old Disconnected in the same poll as the new PeerIdentified.
    // Require the proof before the new Connected, without relying on their adjacency.
    while (b.identified.empty() && air.at < kLinkLost)
        step(a, b, air, kQuiet);
    CHECK(b.identified.size() == 1 && b.connected.size() == 1);
    CHECK(runUntil(a, b, air, 180, [&] { return b.count(Kind::Disconnected) == 2; }) >= 0);
    CHECK(a.connected.size() == 1 && b.connected.size() == 2 && b.identified.size() == 1);
    if (a.connected.size() != 1 || b.connected.size() != 2 || b.identified.size() != 1) return;

    const StationEvent& renewed = b.connected[1];
    CHECK(b.connected[0].short_call && !renewed.short_call && !a.connected[0].short_call);
    CHECK(b.connected[0].seq != renewed.seq && a.connected[0].seq == renewed.seq);
    CHECK(a.connected[0].data_rung == renewed.data_rung);
    CHECK(renewed.peer == wire::hashCallsign(caller.callsign));
    CHECK(b.identified[0].peer == renewed.peer && b.identified[0].seq == renewed.seq);
    CHECK(b.identified[0].at < renewed.at);

    // A keys the signature, ShortConnect, Connect, one full window of DATA, then Disconnect.
    const auto window = static_cast<std::uint32_t>(dataWindow(Band::Wide, renewed.data_rung));
    CHECK((a.data_frames_sent == std::vector<std::uint32_t>{0, 0, 0, window, 0}));
    CHECK(std::ranges::all_of(b.data_frames_sent, [](std::uint32_t n) { return n == 0; }));
    CHECK(a.count(Kind::FileSent) == 1 && b.count(Kind::FileReceived) == 1);
    CHECK(b.timeOf(Kind::FileReceived) < a.timeOf(Kind::FileSent));
    std::vector<std::uint8_t> bytes;
    CHECK(b.core.takeFile(bytes) && bytes == file);
    CHECK(!b.core.takeFile(bytes));
}

}  // namespace ultra::engine
