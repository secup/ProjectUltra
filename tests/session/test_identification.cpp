// What session learns from the frames it hears, besides the exchange itself: whether the peer
// proved its callsign, and where each frame heard ends (call_harness.hpp).

#include "call_harness.hpp"
#include "check.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

using namespace harness;

// A full exchange identifies both ends: the answerer by the caller's Connect, the caller by the
// answer's ConnectAck (each carries its sender's callsign, which wire checks against its hash). A
// finished call forgets it: the next exchange proves its peer again.
ULTRA_TEST(aFullExchangeIdentifiesEachPeerByItsOwnFrame) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    CHECK(!a.control.peerIdentified() && !b.control.peerIdentified());
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    CHECK(b.control.peerIdentified() && !a.control.peerIdentified());
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(ack));
    CHECK(a.control.peerIdentified());
    a.control.hangUp();
    const OnAir bye = a.transmit(ack.end, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(bye));
    CHECK(!a.control.peerIdentified() && !b.control.peerIdentified());
}

// The peer is free after the frame it was actually heard sending, not a frame assumed from its
// kind: a shorter frame frees it as much sooner.
ULTRA_TEST(thePeerIsFreeAfterTheFrameHeardNotAnAssumedOne) {
    const auto free_after = [](SampleTime samples) {
        Station a = stationOf("VE2ABC", 1);
        Station b = stationOf("W1AW", 2);
        b.control.takeCalls(true);
        a.control.call(callsignOf("W1AW"));
        Heard connect = heardOf(a.transmit(0, b.hash).value_or(OnAir{}));
        connect.samples = samples;
        b.control.heard(connect);
        return b.control.peerFreeAt();
    };
    CHECK(free_after(353'536) - free_after(107'776) == 353'536 - 107'776);
}

}  // namespace ultra::session
