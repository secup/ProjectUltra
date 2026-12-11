#pragma once

// StationCore: one radio station's protocol <-> modem behaviour, for every front end.
//
// ultra_gui and ultra_tnc are two front ends on the same station: one ProtocolEngine, one
// ModemEngine, a transmitter and a receiver. Separate per-front-end wiring drifts (the carrier-LDPC
// interleaver PHY_MASK_V1 negotiates, the listen-before-ACK rule), so StationCore is the single copy - the GUI's,
// which the gates measure - and a front end supplies only what is its own: how audio reaches its
// transmitter, whether that transmitter is keyed, and what it shows the operator (StationFrontend).
//
// What it owns:
//  - the modem -> protocol binding (wireModemToProtocol) and the tone-ACK staircase it feeds;
//  - every protocol -> modem callback: frames, bursts, the outbound call's start, the tone-burst ACK with
//    listen-before-ACK, data mode, waveform, connect waveform, handshake, disconnect teardown,
//    channel-busy and transmitter-keyed queries;
//  - the modem's side of every connection-state change (connected, control-only receive,
//    the session-end reset) and its diagnostics session events;
//  - the callbook's learning from this station's own sessions (StationFrontend::callbook);
//  - tick(): the protocol's tick on the station clock, then the deferred ACK's listen-before-ACK poll.
//
// Threading: protocol callbacks run with the ProtocolEngine mutex held (on the decode thread or the
// front end's tick); the core never calls the ProtocolEngine from them, and neither may a front-end
// hook marked "protocol mutex held". tick() runs on the front end's main loop.

#include "diagnostics/diagnostics_recorder.hpp"
#include "gui/modem/callbook.hpp"
#include "gui/modem/modem_engine.hpp"
#include "gui/modem/modem_protocol_binding.hpp"
#include "gui/modem/operator_snr.hpp"
#include "gui/modem/tone_ack_staircase.hpp"
#include "gui/modem/tx_level_model.hpp"
#include "protocol/protocol_engine.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ultra::gui {

// What StationCore hands StationFrontend::queue_tx as `context`: one name per kind of transmission
// (the front end's ALC and StationCore::noteTransmitted read them).
namespace tx_context {
inline constexpr const char* kFrame = "TX audio";  // a v2 frame (handshake, control, MC-DPSK)
inline constexpr const char* kBurst = "TX burst audio";  // a connected data burst
inline constexpr const char* kToneConnectAck = "TX tone CONNECT_ACK audio";
inline constexpr const char* kToneAck = "TX tone-burst ACK audio";
}  // namespace tx_context

struct StationFrontend {
    // Required: put rendered audio on the transmitter. `context` names it in logs; `in_qso_data`
    // marks a DATA frame or burst and `disconnect_control` the close handshake (the front end's
    // carrier-sense and teardown rules). True when queued or deferred, false when dropped.
    std::function<bool(const std::vector<float>& samples, const char* context, bool in_qso_data,
                       bool disconnect_control)>
        queue_tx;
    // Required: our transmitter is keyed now (audio queued or still playing). Read under the
    // protocol mutex: an atomic read, nothing more.
    std::function<bool()> tx_active;
    // Around the decoder reset at a session's end: stop taking capture audio (true), then drain
    // what queued meanwhile and resume (false). Protocol mutex held.
    std::function<void(bool begin)> quiesce_input;
    // An operator-log line (the GUI's guiLog file; the TNC's log). Any thread.
    std::function<void(const std::string& line)> log;
    // The station's remembered callsigns (callbook.hpp, INV-CALLBOOK-001), or null. At each
    // session's start the core learns this station's callsign and the peer's as its handshake frame
    // named it - each only if it hashes to the address it came with. The front end saves it.
    std::shared_ptr<Callbook> callbook;

    // Observers, after the core's own handling. Protocol mutex held unless noted.
    // ended_session: a DISCONNECTED that closed a connected session (not a failed attempt).
    std::function<void(protocol::ConnectionState state, const std::string& info, bool ended_session)>
        on_connection_changed;
    // The session's debrief, written at DISCONNECTED.
    std::function<void(const diagnostics::SessionSummaryPath& summary)> on_session_debrief;
    std::function<void(Modulation mod, CodeRate rate, int cw_count, float peer_snr_db,
                       float peer_fading, int mc_dpsk_num_carriers, int mc_dpsk_samples_per_symbol,
                       bool snr_is_wire)>
        on_data_mode_changed;
    std::function<void(protocol::WaveformMode mode)> on_mode_negotiated;
    std::function<void(protocol::WaveformMode mode)> on_connect_waveform_changed;
    // The peer's verdict on our drive level, from its tone ACK (software ALC).
    std::function<void(uint8_t advisory, uint8_t group_seq)> on_drive_advisory;
    // The disconnect teardown phase (control-only receive, non-close TX blocked) began / ended.
    std::function<void(bool active)> on_teardown_changed;
};

class StationCore {
public:
    StationCore(ModemEngine& modem, protocol::ProtocolEngine& protocol);

    StationCore(const StationCore&) = delete;
    StationCore& operator=(const StationCore&) = delete;

    // Wire everything (once, before audio flows). `rx_hooks` are the front end's own reactions to
    // a decoded frame; the core feeds its tone-ACK staircase first.
    void install(StationFrontend frontend, ModemProtocolFrontendHooks rx_hooks = {});

    // The front end's main loop (every ~20 ms): listen-before-ACK for a deferred tone ACK.
    void tick();

    // The TX level model (INV-SNR-PAPR-001, tx_level_model.hpp). The front end says how its
    // transmitter scales bursts: to one peak (a radio, or the simulator's hardware TX model) or to
    // one average level (the simulator's `--tx-model sim`: the waveforms then sit level), and hands
    // the protocol the model's offset.
    void setTxPeakLimited(bool peak_limited);
    // Every transmission the front end sends: the context queue_tx was given and the peak it scaled
    // the samples to (its drive for that transmission).
    void noteTransmitted(const char* context, float peak);

    bool teardownActive() const { return teardown_active_.load(std::memory_order_acquire); }
    // The operator's channel SNR (operator_snr.hpp, INV-SNR-SCALE-001): what the GUI meter and the
    // TNC's SN / STATS show. Any thread; refreshed by tick(), so a reader never waits on the protocol.
    OperatorChannelSnr operatorChannelSnr() const;
    protocol::ConnectionState state() const { return state_.load(std::memory_order_relaxed); }

    // Frame classes (protocol v2 header).
    static bool isInQsoDataFrame(const Bytes& frame);
    static bool isDisconnectTeardownControlFrame(const Bytes& frame);

private:
    void onConnectionChanged(protocol::ConnectionState state, const std::string& info);
    void onToneBurstAck(const waveform::tone_burst_ack::ToneBurstAckPayload& payload,
                        bool inbound_group_complete);
    void onTeardown(bool active);
    void onLocalClose();
    void submitToneAck(const std::vector<float>& samples);
    void clearDeferredAck();
    void maybeFireDeferredAck();
    void log(const std::string& line) const;
    int64_t nowMs() const;  // the station clock (ModemEngine::clock), ms

    ModemEngine& modem_;
    protocol::ProtocolEngine& protocol_;
    StationFrontend fe_;
    ToneAckStaircase tone_ack_staircase_;
    TxLevelModel tx_level_;

    std::atomic<protocol::ConnectionState> state_{protocol::ConnectionState::DISCONNECTED};
    std::atomic<bool> teardown_active_{false};
    bool was_modem_connected_ = false;  // connection callbacks only (protocol mutex)

    // Listen-before-ACK: a tone ACK that could not key at once waits here for tick(). Leaf lock:
    // taken under the protocol mutex (ACK callback) and alone (tick), never the other way round.
    std::mutex ack_mutex_;
    bool ack_defer_pending_ = false;
    std::vector<float> ack_defer_samples_;
    int64_t ack_defer_deadline_ms_ = 0;  // station clock
    int64_t last_protocol_tick_ms_ = -1;  // tick(): the clock at the last protocol tick
    mutable std::mutex operator_snr_mutex_;  // leaf lock
    OperatorChannelSnr operator_snr_;
    int ack_defer_quiet_ticks_ = 0;
    bool ack_defer_inbound_group_complete_ = false;
    int64_t ack_defer_armed_substantive_ms_ = 0;
    bool ack_defer_timer_reconfirm_ = false;
    bool ack_defer_has_station_id_ = false;  // the deferred ACK's audio starts with our IDENT

    // This station's IDENT rendered for the head of its next transmission (INV-STATION-ID-001;
    // protocol mutex: set by the lead callback, taken by the burst / tone-ACK callbacks).
    std::vector<float> station_id_lead_;
    // A deferred ACK that carried the IDENT was dropped or superseded (ack_mutex_ held): due again.
    void noteDeferredStationIdLostLocked();
};

}  // namespace ultra::gui
