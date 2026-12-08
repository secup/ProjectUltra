#pragma once

// Monitor mode: a listen-only station that decodes other stations' sessions
// (docs/MONITOR_MODE_DESIGN_2026_12_07.md).
//
// A station's receiver follows its session because its protocol tells it what the session is: the
// connected state, the session's addresses (compact DATA frames seed their CRC from the two callsign
// hashes), the negotiated waveform and entry rung, PHY_MASK_V1. A listener learns the same from what
// the session puts on the air, so the monitor is the station's own receiver (ModemEngine, the gates'
// code path) driven by the station actions it derives from what it heard - the replay's model
// (src/replay/replay_runner.cpp) with the station's journal replaced by the air:
//
//  - MonitorStation: one idle receiver (disconnected, no callsign: it hears every station's PING,
//    PONG, CONNECT, CONNECT_ACK and MC-DPSK control frame) plus, per followed session, one receiver per
//    direction - the receiver each end of the QSO runs, set up as that end's protocol sets its own.
//    Every receiver gets the same audio blocks (feedAudio + processRxBuffer, synchronous, on the
//    monitor's thread). It never transmits: there is no transmitter in it.
//  - SessionFollower: one per heard session; turns the frames heard into StationActions for its two
//    direction receivers. Pure (no audio): CTest drives it with frames.
//  - MonitorEvent / MonitorEventQueue: what was heard, into a bounded single-producer queue the front
//    end drains. The receive path never waits on it: a full queue drops (and counts) the event.

#include "gui/modem/station_action.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/types.hpp"

#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace ultra {
namespace gui {

// ============================================================================
// Events
// ============================================================================
struct MonitorEvent {
    enum class Kind : uint8_t {
        Ping,          // a bare dual chirp (PING or PONG): the idle receiver's probe detection
        Frame,         // a decoded frame
        SessionStart,  // a session the monitor now follows (CONNECT or CONNECT_ACK heard)
        SessionEnd,    // DISCONNECT, CONNECT_NAK, the peers' silence past the protocol's link-loss
                       // bound, or the end of the audio
        // What passive reassembly made of a direction's DATA payloads (MonitorTraffic,
        // monitor_traffic.hpp; the live front ends, 2026-12-07): never from MonitorStation itself.
        Message,       // a whole text message (text)
        Binary,        // a whole binary block, e.g. a TNC data-port block (payload_bytes; no bytes)
        FileProgress,  // a file transfer heard (file_*; never saved)
    };
    Kind kind = Kind::Frame;
    int64_t t_ms = 0;                  // audio time when reported (ms of audio fed)
    uint32_t from_hash = 0;            // the sender (0: unknown - a PING)
    uint32_t to_hash = 0;
    std::string from;                  // callsign when a CONNECT / CONNECT_ACK named it, else #XXXXXX
    std::string to;
    bool has_frame_type = false;
    protocol::v2::FrameType frame_type = protocol::v2::FrameType::PROBE;
    uint16_t seq = 0;
    bool has_mode = false;             // the receiver's mode when it decoded the frame
    protocol::WaveformMode waveform = protocol::WaveformMode::MC_DPSK;
    Modulation modulation = Modulation::AUTO;
    CodeRate code_rate = CodeRate::AUTO;
    float snr_db = NAN;
    float cfo_hz = NAN;
    float evm_db = NAN;
    size_t frame_bytes = 0;
    size_t payload_bytes = 0;
    int burst_group = -1;              // an OFDM burst member: its group and index
    int burst_index = -1;
    uint64_t frame_fnv = 0;            // FNV-1a 64 of the decoded frame bytes (0: none)
    std::string receiver;              // the monitor receiver that decoded it ("idle", "from X")
    std::string summary;               // one line for the operator
    // Front-end additions (2026-12-07). Frame: the decoded frame's bytes (passive reassembly reads
    // the DATA payloads; MonitorRunner clears them before the front end sees the event).
    Bytes frame;
    bool narrowband = false;           // Ping: a 500 Hz chirp
    std::string text;                  // Message: the text; SessionEnd: why it ended
    std::string file_name;             // FileProgress: from FILE_START ("" while not heard)
    uint32_t file_size = 0;            // FileProgress: the file's size (FILE_START; 0 not heard)
    uint32_t file_received = 0;        // FileProgress: distinct bytes of the transfer heard
    uint32_t file_wire_size = 0;       // FileProgress: the transfer's bytes on the air (known at
                                       // its last chunk; 0 not yet) - smaller when compressed
    bool file_compressed = false;
    bool file_complete = false;        // every byte of the transfer heard
    // Stamped by MonitorRunner (2026-12-07). utc_ms: UTC when the event's audio was heard (ms since
    // the Unix epoch; -1 not stamped; monitor_utc.hpp). The copy fields: a frame of a followed
    // session, and its SessionEnd, carry the session's copy so far (MonitorCopyTally,
    // monitor_traffic.hpp).
    int64_t utc_ms = -1;
    bool has_copy = false;
    uint32_t copy_frames = 0;          // frames of the session decoded, both directions
    uint32_t copy_missed = 0;          // DATA sequence numbers proven sent and not decoded
    int64_t session_ms = -1;           // audio since the session started
};

// Bounded single-producer / single-consumer ring. push() never blocks and never allocates a slot:
// when the ring is full the event is dropped and counted (the monitor's receive path must never wait
// on a display). pop() runs on the consumer's thread.
class MonitorEventQueue {
public:
    explicit MonitorEventQueue(size_t capacity);
    bool push(MonitorEvent&& event);   // producer only; false = dropped (full)
    bool pop(MonitorEvent& out);       // consumer only; false = empty
    size_t capacity() const { return slots_.size(); }
    size_t size() const;
    uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

private:
    std::vector<MonitorEvent> slots_;
    std::atomic<size_t> head_{0};      // next to pop (consumer)
    std::atomic<size_t> tail_{0};      // next to push (producer)
    std::atomic<uint64_t> dropped_{0};
};

// ============================================================================
// SessionFollower: heard frames -> station actions for the two direction receivers
// ============================================================================
// Direction 0 hears the initiator (it is the responder's receiver: local = responder, peer =
// initiator); direction 1 hears the responder (the initiator's receiver).
class SessionFollower {
public:
    static constexpr int kHearsInitiator = 0;
    static constexpr int kHearsResponder = 1;

    struct Command {
        enum class Kind {
            AdoptDecoder,    // the receiver that decoded this frame becomes the direction's receiver
                             // (it heard the sender's handshake chirp: the session CFO reference);
                             // the monitor starts a new idle receiver in its place
            CreateReceiver,  // a fresh receiver for the direction (if it has none)
            Apply,           // apply `action` to the direction's receiver
        };
        Kind kind = Kind::Apply;
        int direction = kHearsInitiator;
        StationAction action;
    };

    // One frame the monitor decoded, reduced to what the follower reads.
    struct Heard {
        int64_t t_ms = 0;
        protocol::v2::FrameType type = protocol::v2::FrameType::PROBE;
        uint32_t src_hash = 0;
        uint32_t dst_hash = 0;
        uint16_t seq = 0;
        std::optional<protocol::v2::ConnectFrame> connect;  // CONNECT / CONNECT_ACK / CONNECT_NAK
        bool narrowband_call = false;  // the decoding receiver's call bandwidth (a 500 Hz chirp)
        bool decoded_by_idle = false;  // the idle receiver decoded it
    };

    SessionFollower(uint32_t initiator_hash, uint32_t responder_hash, int64_t t_ms);

    // A frame between the session's two stations; the commands to apply, in order.
    std::vector<Command> onFrame(const Heard& frame);
    // Audio time advanced: the session ends past the protocol's own bounds (see silenceHorizonMs).
    void onTime(int64_t t_ms);
    uint32_t initiator() const { return initiator_; }
    uint32_t responder() const { return responder_; }
    bool involves(uint32_t a, uint32_t b) const {
        return (a == initiator_ && b == responder_) || (a == responder_ && b == initiator_);
    }
    // The direction a frame from `src` travels: the receiver that hears `src`. -1: not a station
    // of this session.
    int directionOfSender(uint32_t src) const;
    // The session addresses of a direction's receiver (local = the hearing station).
    StationAddresses addresses(int direction) const;

    bool ended() const { return ended_; }
    const std::string& endReason() const { return end_reason_; }
    int64_t endTimeMs() const { return end_t_ms_; }
    // A session that has carried anything past its handshake (a new CONNECT then opens a new one).
    bool established() const { return established_; }
    bool connectPickKnown() const { return pick_known_; }
    int64_t lastHeardMs() const { return last_heard_ms_; }
    // The protocol's own peer-silent link-loss bound (Connection::peerSilentLinkLostMs) for a
    // session on this rung (cw 0: the rung's frame layout): min(retry budget, max(4 RTO, 180 s)),
    // with the RTO and retry limit Connection::configureArqForCurrentDataMode sets for it.
    static uint32_t linkLossHorizonMs(protocol::WaveformMode waveform, Modulation mod, CodeRate rate,
                                      int cw);
    // The longest the session can stay silent and still be alive: linkLossHorizonMs at its connect
    // pick and at the most robust rung of every waveform it can run.
    uint32_t silenceHorizonMs() const;
    // The longest silenceHorizonMs() of any session: its most robust rung on the waveform with the
    // longest retransmission timeout. Bounds how long a sender can repeat an identical frame.
    static uint32_t longestSilenceHorizonMs();
    // The close: after a DISCONNECT the stations repeat it, and its ACK, for at most the close's hard
    // timeout; the follower keeps its receivers that long for the close ACK.
    uint32_t closeHorizonMs() const;

    // End the session now (end of audio, a new session between the same stations).
    void end(int64_t t_ms, const std::string& reason);

    // The session's mode as last known (the connect pick, or the waveform the receivers run).
    protocol::WaveformMode waveform() const { return waveform_; }

private:
    std::vector<Command> onConnect(const Heard& f);
    std::vector<Command> onConnectAck(const Heard& f);
    void applyPick(std::vector<Command>& out, int direction, bool include_state);

    uint32_t initiator_;
    uint32_t responder_;
    int64_t last_heard_ms_;
    bool have_receiver_[2] = {false, false};
    bool connected_[2] = {false, false};
    bool established_ = false;
    bool closing_ = false;
    int64_t closing_t_ms_ = 0;
    uint32_t closing_from_ = 0;
    bool ended_ = false;
    std::string end_reason_;
    int64_t end_t_ms_ = 0;
    bool narrowband_ = false;
    bool phy_mask_ = false;
    // The connect pick (CONNECT_ACK), when heard.
    bool pick_known_ = false;
    protocol::WaveformMode waveform_ = protocol::WaveformMode::OFDM_CHIRP;
    Modulation pick_mod_ = Modulation::QPSK;
    CodeRate pick_rate_ = CodeRate::R1_4;
    int pick_cw_ = 0;
};

// ============================================================================
// MonitorStation
// ============================================================================
class ModemEngine;

class MonitorStation {
public:
    struct Options {
        size_t event_capacity = 4096;
    };
    MonitorStation();
    explicit MonitorStation(const Options& options);
    ~MonitorStation();
    MonitorStation(const MonitorStation&) = delete;
    MonitorStation& operator=(const MonitorStation&) = delete;

    // One block of received audio (48 kHz mono) on the monitor's thread: every receiver gets it
    // (feedAudio + processRxBuffer), then the followers act on what was decoded. Never blocks on
    // the event consumer.
    void feedAudio(const float* samples, size_t count);
    // The audio ended (a file): every followed session ends ("end of audio").
    void finish();

    MonitorEventQueue& events() { return events_; }
    int64_t audioTimeMs() const;
    size_t followedSessions() const { return sessions_.size(); }
    size_t receiverCount() const;
    // A callsign learned from a CONNECT / CONNECT_ACK, else "#XXXXXX".
    std::string nameOf(uint32_t hash) const;

private:
    struct Receiver;
    struct Followed {
        std::unique_ptr<SessionFollower> follower;
        std::array<std::unique_ptr<Receiver>, 2> rx;
    };
    struct Report;

    std::unique_ptr<Receiver> makeReceiver(const std::string& label);
    void handleReport(Receiver* by, Report& report);
    void applyCommands(Followed& session, const std::vector<SessionFollower::Command>& commands,
                       Receiver* decoder);
    Followed* findSession(uint32_t a, uint32_t b);
    void startSession(uint32_t initiator, uint32_t responder, int64_t t_ms);
    void endSession(Followed& session, int64_t t_ms, const std::string& reason);
    void emit(MonitorEvent&& event);
    bool duplicateReport(uint64_t fnv, const Receiver* by);
    void isolateSessionCfo(uint32_t src);
    void expireDuplicateMemory();

    MonitorEventQueue events_;
    std::unique_ptr<Receiver> idle_;
    std::vector<Followed> sessions_;
    std::map<uint32_t, std::string> names_;
    uint64_t samples_fed_ = 0;
    int next_receiver_id_ = 0;
    // Each receiver reports an air frame at most once: identical frame bytes reported by another
    // receiver are the same transmission until that receiver has reported them as often.
    struct SeenFrame {
        std::map<int, int> reports;  // receiver id -> reports of these bytes
        int emitted = 0;
        int64_t last_t_ms = 0;
    };
    std::map<uint64_t, SeenFrame> seen_;
};

// FNV-1a 64 of a frame's bytes (the replay fingerprints use the same hash).
uint64_t monitorFrameFnv(const Bytes& bytes);

}  // namespace gui
}  // namespace ultra
