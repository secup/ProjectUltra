#include "gui/modem/station_action.hpp"

#include "gui/modem/modem_engine.hpp"
#include "protocol/connection.hpp"
#include "protocol/connection_policy.hpp"

#include <optional>

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;
using protocol::ConnectionState;

StationAddresses stationAddressesFor(const std::string& local_call, const std::string& peer_call) {
    StationAddresses a;
    if (!local_call.empty() && !peer_call.empty()) {
        a.local_hash = v2::hashCallsign(local_call);
        a.peer_hash = v2::hashCallsign(peer_call);
    }
    return a;
}

void applyConnectionStateToModem(ModemEngine& modem, ConnectionState state, bool teardown_active,
                                 const std::function<void(bool begin)>& quiesce_input) {
    // The session (and any close grace in it) is over: no idle receiver beside a session that is
    // gone (StationCore::tick starts it while a grace runs). Only a flag.
    if (state == ConnectionState::DISCONNECTED) {
        modem.setCloseGraceReceive(false);
        modem.setHalfOpenReceive(false);
    }
    // The modem stays connected through DISCONNECTING to receive the close ACK on the session's
    // waveform, but restricted to the hardened one-codeword control geometry: a false lock on the
    // final ACK's tail must not escalate to the data geometry and hold the decoder.
    const bool modem_connected =
        state == ConnectionState::CONNECTED || state == ConnectionState::DISCONNECTING;
    modem.setControlOnlyReceive(state == ConnectionState::DISCONNECTING || teardown_active);
    // BUG-TNC-SESSION-001: at the end of a session the capture path stops while the modem resets
    // its decoders, then what queued meanwhile is drained.
    if (quiesce_input) quiesce_input(true);
    modem.setConnected(modem_connected);
    // #70 stage 2: bare-chirp PING reception only while a bare chirp is what comes next - idle (a
    // PING) or PROBING (the PONG). CONNECTING expects a CONNECT_ACK, a data frame.
    modem.setBareChirpExpected(state == ConnectionState::PROBING ||
                               state == ConnectionState::DISCONNECTED);
    if (quiesce_input) quiesce_input(false);
    if (state == ConnectionState::DISCONNECTED) {
        // Idle: the next session starts from the connect waveform, MC-DPSK.
        modem.setWaveformMode(protocol::WaveformMode::OFDM_CHIRP);
        modem.setConnectWaveform(protocol::WaveformMode::MC_DPSK);
        // The call is over, a session or a handshake that never became one: the next call decides
        // its own bandwidth (BUG-STICKY-NARROWBAND-DETECTION).
        modem.endCall();
    }
}

void applyStationAction(ModemEngine& modem, const StationAction& a,
                        const StationAddresses& addresses) {
    switch (a.kind) {
        case StationAction::Kind::ConnectionState: {
            const auto state = static_cast<ConnectionState>(a.state);
            // Connection::enterConnected hands the session's addresses to the modem before the
            // state callback (compact MC-DPSK and OFDM data frames seed their CRC from them).
            if (state == ConnectionState::CONNECTED && addresses.known()) {
                modem.setMcDpskSessionAddresses(addresses.local_hash, addresses.peer_hash);
            }
            applyConnectionStateToModem(modem, state, /*teardown_active=*/false, {});
            break;
        }
        case StationAction::Kind::Waveform:
            modem.setWaveformMode(a.waveform);
            break;
        case StationAction::Kind::DataMode:
            if (a.has_modulation && a.has_code_rate) {
                modem.setDataMode(a.modulation, a.code_rate);
            }
            if (a.cw_count > 0) {
                modem.setFixedFrameCodewords(a.cw_count);
            }
            break;
        case StationAction::Kind::PongSent:
            modem.setBareChirpExpected(false);
            break;
        case StationAction::Kind::PhyMask:
            modem.setCarrierLdpcInterleaver(a.enabled);
            break;
        case StationAction::Kind::HandshakeConfirmed:
            modem.setHandshakeComplete(true);
            break;
        case StationAction::Kind::ConnectWaveform:
            modem.setConnectWaveform(a.waveform);
            break;
        case StationAction::Kind::Crossing:
            modem.crossConnectedWaveform(a.waveform, a.modulation, a.code_rate, a.cw_count, 0, 0);
            break;
        case StationAction::Kind::ToneAckArm:
            // A sender's ACK reception: the monitor runs only while armed, and only the station's
            // own transmission arms it. The arm keeps the later deadline, as ToneBurstAckMonitor::arm.
            modem.armToneBurstAckMonitor(a.window_ms);
            break;
        case StationAction::Kind::ConnectAckToneWait:
            modem.expectConnectAckTone(a.crc_domain, a.window_ms, a.enabled);
            break;
        case StationAction::Kind::RxRungPrior:
            // wireModemToProtocol's RX rung prior (INV-DESC-RUNG-PRIOR-001). A prior from an older
            // log has no codeword count: the rung's frame layout on the session waveform.
            if (a.enabled && a.has_modulation && a.has_code_rate) {
                const int cw = a.cw_count > 0
                    ? a.cw_count
                    : protocol::connection_policy::recommendCWCount(a.modulation, a.code_rate,
                                                                    modem.getWaveformMode());
                modem.setRxRungPrior(StreamingDecoder::RungProfile{a.modulation, a.code_rate, cw});
            } else {
                modem.setRxRungPrior(std::nullopt);
            }
            break;
    }
}

}  // namespace gui
}  // namespace ultra
