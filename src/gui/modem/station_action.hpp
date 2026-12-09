#pragma once

// What a station's protocol layer does to its receiver, as data: the replay applies a station's
// recorded actions to its ModemEngine (src/replay/replay_runner.cpp), a monitor's session follower
// applies the actions it derives from what it heard (src/gui/modem/monitor_station.hpp), and the
// live station (StationCore) applies the same connection-state step (applyConnectionStateToModem).
// One copy, so a replayed or followed receiver cannot drift from the station's.

#include "protocol/frame_v2.hpp"  // WaveformMode
#include "ultra/types.hpp"

#include <cstdint>
#include <functional>
#include <string>

namespace ultra {
namespace protocol {
enum class ConnectionState;  // protocol/connection.hpp
}  // namespace protocol

namespace gui {

class ModemEngine;

struct StationAction {
    enum class Kind {
        ConnectionState,     // state: protocol::ConnectionState as int
        Waveform,            // the negotiated waveform (setModeNegotiatedCallback)
        DataMode,            // modulation/rate/cw (setDataModeChangedCallback)
        PongSent,            // the responder PONGed: bare-chirp PING reception off
        PhyMask,             // PHY_MASK_V1 negotiated: carrier-LDPC interleaver
        HandshakeConfirmed,  // setHandshakeComplete(true)
        ConnectWaveform,     // CONNECT retries moved to 16-FSK (MFSK) or back (MC_DPSK)
        Crossing,            // waveform follow: crossConnectedWaveform
        ToneAckArm,          // the sender armed its tone-ACK monitor (Connection, after a burst)
        RxRungPrior,         // the rung the station's tone ACK commanded (enabled; else none)
        // An initiator's wait for a tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001): tone bursts
        // verified in crc_domain, the call's, on the call's band (enabled: 500 Hz) for window_ms;
        // the data-ACK domain ends the wait (ModemEngine::expectConnectAckTone).
        ConnectAckToneWait,
    };
    int64_t t_ms = 0;
    Kind kind = Kind::ConnectionState;
    int state = 0;
    bool enabled = false;
    protocol::WaveformMode waveform = protocol::WaveformMode::MC_DPSK;
    bool has_waveform = false;
    Modulation modulation = Modulation::DQPSK;
    bool has_modulation = false;
    CodeRate code_rate = CodeRate::R1_4;
    bool has_code_rate = false;
    int cw_count = 0;
    uint32_t window_ms = 0;
    uint16_t crc_domain = 0;  // ConnectAckToneWait
    std::string source_event;
};

// The session's two addresses as the receiving station sees them: local = the station whose
// receiver this is, peer = the station it hears. Compact DATA frames (MC-DPSK and OFDM) seed their
// CRC from the pair (INV-MCDPSK-FRAME-001, INV-OFDM-FRAME-001). 0 = unknown: not set.
struct StationAddresses {
    uint32_t local_hash = 0;
    uint32_t peer_hash = 0;
    bool known() const { return local_hash != 0 && peer_hash != 0; }
};

// The addresses of a station with these callsigns (empty: unknown).
StationAddresses stationAddressesFor(const std::string& local_call, const std::string& peer_call);

// What StationCore and wireModemToProtocol do to the modem for one protocol event. The station's
// own TX side (PONG, ACKs, CONNECT_ACK) is not here: only its receiver.
void applyStationAction(ModemEngine& modem, const StationAction& action,
                        const StationAddresses& addresses);

// The modem's side of a connection-state change (StationCore::onConnectionChanged): the idle
// receiver's session reasons off at the end, control-only receive through the close (and while the
// station tears down: `teardown_active`), connected through DISCONNECTING, bare-chirp PING reception
// while a bare chirp is what comes next (idle or PROBING), and at DISCONNECTED the idle waveforms and
// the end of the call's bandwidth. `quiesce_input` (may be empty) brackets the decoder reset of an
// ended session: the live front end stops taking capture audio meanwhile.
void applyConnectionStateToModem(ModemEngine& modem, protocol::ConnectionState state,
                                 bool teardown_active,
                                 const std::function<void(bool begin)>& quiesce_input);

}  // namespace gui
}  // namespace ultra
