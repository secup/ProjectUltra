// A sender that hangs up during DATA must remember that burst's ACK length after its
// transfer has gone away. The key-down report comes later. The file is one tail burst, shorter
// than W: a peer that lost its descriptor answers from where W would have ended, so the held
// Disconnect waits past that answer (link.md, The tail).

#include <cstddef>

#include "audio/playout.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/file_fixture.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

// CONNECT and CONNECT_ACK round the bound up to the next 10 ms on the air.
SampleTime announcedBy(const Station& station) {
    constexpr SampleTime kTenMs = 480;
    const SampleTime bound = audio::deafAfterBound(station.keying, kPeriod);
    return (bound + kTenMs - 1) / kTenMs * kTenMs;
}

void checkHeldDisconnect(RungCode rung) {
    Station caller(ofdmSettingsFor("VE2ABC", 7, rung));
    auto settings = slowToHear("W1AW", 8);
    settings.data_rung = rung;
    Station peer(settings);
    Air air{0, 71, 72};
    const auto file = fileOf(1000, 3);
    CHECK(caller.core.sendFile(file));
    CHECK(caller.core.call(settings.callsign));
    const SampleTime start = firstBurstStart(caller, peer, air);
    CHECK(start > 0 && caller.sent == 1);
    if (start <= 0 || caller.sent != 1) return;
    const SampleTime hung = air.at;
    CHECK(caller.core.hangUp());
    CHECK(runUntil(caller, peer, air, 120.0, [&] {
              return caller.saw(StationEventKind::Disconnected) &&
                     peer.saw(StationEventKind::Disconnected);
          }) > 0.0);
    // CONNECT, the already playing burst and DISCONNECT.
    const auto mine = transmissions(caller);
    CHECK(mine.size() == 3 && caller.sent_at.size() == 3);
    CHECK(peer.sent == 3);  // ConnectAck, DATA ACK, closing Ident
    CHECK(peer.controls_sent.size() == 2 &&
          peer.controls_sent.back().control == session::ControlJob::Ident);
    if (mine.size() != 3 || caller.sent_at.size() != 3) return;
    const SampleTime end = caller.sent_at[1];
    // firstBurstStart finds the first nonzero sample. The burst may start in silence.
    CHECK(start >= end - fullBurstSamples(Band::Wide, rung) && start < hung && hung < end);
    const std::size_t slots = caller.data_frames_sent[1];
    const std::size_t w =
        streamWindow(Band::Wide, rung, link_fixture::encodedFile(file).bytes.size());
    CHECK(slots >= kWideOfdmLastFrameFloor && slots < w);
    const SampleTime w_end =
        end + dataBurstSamples(Band::Wide, rung, w) - dataBurstSamples(Band::Wide, rung, slots);
    const auto window = link::replyWindow(w_end, announcedBy(caller));
    const SampleTime ack_end = window.latest + tx::ackShapeFor(Band::Wide, rung).rendered_samples;
    const SampleTime bound = link::replyNotBefore(ack_end, announcedBy(peer));
    // Count back from the exclusive frame end to include any leading silence: the Disconnect, then
    // the caller's Ident behind it on the same key-down.
    const auto code = tx::controlCode(tx::kControlModulation, wire::kShortContentBytes);
    const SampleTime duration =
        tx::robustFrameSamples(Band::Wide, tx::kControlModulation, code.air_bits);
    CHECK(caller.sent_at.back() - session::CallControl::longFrameSamples(Band::Wide) - duration ==
          bound);
    CHECK(mine.back().first >= bound);
    checkDisconnectWaitsForB(caller, peer, audio::deafAfterBound(peer.keying, kPeriod));
}

}  // namespace

ULTRA_TEST(aHeldDisconnectWaitsForTheOutstandingBurstsAckShape) {
    checkHeldDisconnect(RungCode{5});
    checkHeldDisconnect(RungCode{6});
}

}  // namespace ultra::engine
