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
#include "phy/core/snr_scale.hpp"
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
        Frame,         // a decoded frame
        SessionStart,  // a session the monitor now follows (CONNECT or CONNECT_ACK heard)
        SessionEnd,    // DISCONNECT, CONNECT_NAK, the peers' silence past the protocol's link-loss
                       // bound, or the end of the audio
        // What passive reassembly made of a direction's DATA payloads (MonitorTraffic,
        // monitor_traffic.hpp; the live front ends, 2026-12-07): never from MonitorStation itself.
        Message,       // a whole text message (text)
        Binary,        // a whole binary block, e.g. a TNC data-port block (payload_bytes; no bytes)
        FileProgress,  // a file transfer heard (file_*): its progress, then its final state
        // Joined mid-QSO (2026-12-08): a direction the monitor followed by its CRC seed alone (its
        // frames carried placeholder addresses, alias_*: "?1 -> ?2") turned out to be from ->
        // to (a control frame or a CONNECT named the pair whose seed it is). Front ends move
        // what they showed under the aliases to the stations.
        Identified,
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
    // The frame's channel SNR (INV-SNR-SCALE-001, dB on the dial; NaN: it measured none), the bound
    // it stands for when the reading fell outside its estimator's range (snr_status).
    float snr_db = NAN;
    snr_scale::ChannelStatus snr_status = snr_scale::ChannelStatus::NotMeasured;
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
    std::string text;                  // Message: the text; SessionEnd: why it ended
    std::string file_name;             // FileProgress: from FILE_START ("" while not heard)
    uint32_t file_size = 0;            // FileProgress: the file's size (FILE_START; 0 not heard)
    uint32_t file_received = 0;        // FileProgress: distinct bytes of the transfer heard
    uint32_t file_wire_size = 0;       // FileProgress: the transfer's bytes on the air (known at
                                       // its last chunk; 0 not yet) - smaller when compressed
    bool file_compressed = false;
    bool file_complete = false;        // every byte of the transfer heard
    // FileProgress, interception (2026-12-07, monitor_traffic.hpp "Files"): the transfer's state;
    // Verified carries the file itself, its original bytes checked against the sender's CRC32.
    enum class FileState : uint8_t { Receiving, Verified, Failed, Incomplete };
    FileState file_state = FileState::Receiving;
    uint8_t file_id = 0;               // the transfer's identity (FILE_START; 0: an older sender)
    uint32_t file_holes = 0;           // gaps in what was heard, below the transfer's known end
    std::string file_error;            // Failed / Incomplete: why
    std::shared_ptr<const Bytes> file_data;  // Verified only
    // Stamped by MonitorRunner (2026-12-07). utc_ms: UTC when the event's audio was heard (ms since
    // the Unix epoch; -1 not stamped; monitor_utc.hpp). The copy fields: a frame of a followed
    // session, and its SessionEnd, carry the session's copy so far (MonitorCopyTally,
    // monitor_traffic.hpp).
    int64_t utc_ms = -1;
    bool has_copy = false;
    uint32_t copy_frames = 0;          // frames of the session decoded, both directions
    uint32_t copy_missed = 0;          // DATA sequence numbers proven sent and not decoded
    int64_t session_ms = -1;           // audio since the session started
    // Joined mid-QSO (2026-12-08). SessionStart: the monitor heard none of the session's
    // handshake. Identified: the placeholder addresses (and their names) now known as from_hash /
    // to_hash. A placeholder is a 24-bit value the monitor assigned; it never names a station.
    bool joined = false;
    uint32_t alias_from_hash = 0;
    uint32_t alias_to_hash = 0;
    std::string alias_from;
    std::string alias_to;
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
        bool disconnect_ack = false;  // the close's ACK (v2::isDisconnectAck), not a SACK at base 0xFFFF
        std::optional<protocol::v2::ConnectFrame> connect;  // CONNECT / CONNECT_ACK / CONNECT_NAK
        bool narrowband_call = false;  // the decoding receiver's call bandwidth (a 500 Hz chirp)
        bool decoded_by_idle = false;  // the idle receiver decoded it
    };

    SessionFollower(uint32_t initiator_hash, uint32_t responder_hash, int64_t t_ms);

    // A frame between the session's two stations; the commands to apply, in order.
    std::vector<Command> onFrame(const Heard& frame);
    // Joined mid-QSO (2026-12-08): the monitor heard none of the handshake, only a frame that
    // names both stations (a control frame's v2 header, or a DATA frame whose solved CRC seed is
    // the pair's - INV-MONITOR-SEED-001) on `waveform`. Both direction receivers start connected
    // as the station's own are in a session: waveform, PHY mask (every build advertises
    // PHY_MASK_V1), connected, handshake confirmed; the rung unknown (each OFDM group's descriptor
    // declares its own). Call once, before onFrame(frame).
    std::vector<Command> onJoin(const Heard& frame, protocol::WaveformMode waveform);
    bool joined() const { return joined_; }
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
    void waitForToneConnectAck(std::vector<Command>& out);
    void endToneConnectAckWait(std::vector<Command>& out);

    uint32_t initiator_;
    uint32_t responder_;
    int64_t last_heard_ms_;
    bool have_receiver_[2] = {false, false};
    bool connected_[2] = {false, false};
    bool established_ = false;
    bool joined_ = false;
    bool closing_ = false;
    int64_t closing_t_ms_ = 0;
    uint32_t closing_from_ = 0;
    bool ended_ = false;
    std::string end_reason_;
    int64_t end_t_ms_ = 0;
    bool narrowband_ = false;
    bool phy_mask_ = false;
    // The initiator's receiver listens for a tone CONNECT_ACK in the call's CRC domain (the CONNECT
    // said its sender hears one: CONNECT_TONE_ACK_OK), as the initiator does.
    bool tone_wait_ = false;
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

class MonitorSeedBook;
class Callbook;

// A name MonitorStation::nameOf took from the callbook ("~CALL"): '~' is in no callsign shown
// (displaySafeCallsign escapes it), no "#XXXXXX" hash and no "?N" placeholder.
inline bool monitorRememberedName(const std::string& name) { return !name.empty() && name[0] == '~'; }

class MonitorStation {
public:
    struct Options {
        size_t event_capacity = 4096;
        // Join sessions mid-QSO (2026-12-08, INV-MONITOR-SEED-001): two scout receivers (wideband
        // OFDM with its dual-listen MC-DPSK decoder, and 500 Hz OFDM), connected with no session,
        // decode the control frames of any session and solve the CRC seed of compact DATA frames.
        // Off: only sessions whose CONNECT / CONNECT_ACK was heard are followed (the A/B arm).
        bool join_mid_qso = true;
        // Remembered callsigns (callbook.hpp, INV-CALLBOOK-001): a station never named on the air
        // since the monitor started is named from it - as "~CALL", never as a name heard - and every
        // handshake frame whose callsign hashes to its address is learned into it. Null: none.
        std::shared_ptr<Callbook> callbook;
    };
    // What joining mid-QSO did so far (CTest, `ultra prx --monitor`).
    struct JoinStats {
        uint64_t candidates = 0;        // seed candidates the scouts solved
        uint64_t seeds_confirmed = 0;   // by a second frame with another seq
        uint64_t seeds_by_pair = 0;     // by a pair of hashes heard together
        uint64_t joins = 0;             // sessions joined mid-QSO
        uint64_t identified = 0;        // placeholder directions identified
        uint64_t foreign_groups_dropped = 0;  // BUG-MONITOR-FOREIGN-DESCRIPTOR resets
        // The receivers' rung ladder (BUG-MONITOR-LONE-FRAME-NO-PICK): lone frames it ran on, its
        // demodulations and turbo decodes, the frames it recovered.
        uint64_t ladder_frames = 0;
        uint64_t ladder_demodulations = 0;
        uint64_t ladder_decodes = 0;
        uint64_t ladder_recovered = 0;
        // MC-DPSK join (BUG-MONITOR-MCDPSK-NO-JOIN): first frames whose seed solve the CPU bound
        // skipped (setSeedSolveAllowed), and chirps whose hypotheses disagreed on the seed.
        uint64_t mcdpsk_solve_skipped = 0;
        uint64_t mcdpsk_ambiguous = 0;
    };
    // The live monitor's CPU bound on the MC-DPSK seed solve (MonitorRunner: false while its audio
    // backlog is past its bound). Any thread.
    void setSeedSolveAllowed(bool allowed);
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
    // A callsign learned from a CONNECT / CONNECT_ACK, else one the callbook remembers for the hash
    // ("~CALL": remembered, never heard here - a front end shows it as such), else "#XXXXXX"; a
    // placeholder address of a direction known by its seed alone: "?N" (once identified: the
    // station's name).
    std::string nameOf(uint32_t hash) const;
    JoinStats joinStats();

private:
    struct Receiver;
    struct Followed {
        std::unique_ptr<SessionFollower> follower;
        std::array<std::unique_ptr<Receiver>, 2> rx;
    };
    struct Report;
    // Joining mid-QSO (INV-MONITOR-SEED-001).
    struct HeldFrame;
    struct PendingSeed;
    struct SeedDirection {        // a direction known by its seed alone, frames shown as ?N -> ?M
        uint32_t seed = 0;        // the OFDM seed (ofdm_frame::sessionCrcSeed)
        uint32_t src = 0;         // placeholder addresses (24-bit, never a heard hash)
        uint32_t dst = 0;
        int64_t last_ms = 0;
    };

    std::unique_ptr<Receiver> makeReceiver(const std::string& label);
    std::unique_ptr<Receiver> makeScout(protocol::WaveformMode waveform);
    void handleReport(Receiver* by, Report& report, bool isolate = true);
    void handleToneConnectAck(Receiver* by, const Report& report);
    void noteSeedCandidate(Receiver* by, int64_t t_ms);
    void releaseHeld(PendingSeed& pending, uint32_t src, uint32_t dst);
    void notePairHeard(uint32_t src, uint32_t dst, int64_t t_ms);
    void identifyPair(uint32_t a, uint32_t b, int64_t t_ms);
    bool joinable(const protocol::v2::HeaderInfo& header) const;
    protocol::WaveformMode sessionWaveformOf(const Receiver* by, const Report& rep) const;
    Followed* joinSession(uint32_t src, uint32_t dst, protocol::WaveformMode waveform,
                          const SessionFollower::Heard& heard, int64_t t_ms);
    bool recentlyEnded(uint32_t a, uint32_t b, int64_t t_ms) const;
    void refreshSeedBooks();
    void expireJoinState(int64_t t_ms);
    bool isPlaceholder(uint32_t hash) const { return placeholders_.count(hash) != 0; }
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

    // Joining mid-QSO (INV-MONITOR-SEED-001).
    Options options_;
    std::array<std::unique_ptr<Receiver>, 2> scouts_;   // [0] wideband, [1] 500 Hz
    // Seed candidates, frames held: [0] OFDM, [1] MC-DPSK. Each waveform holds its own, with its own
    // bound, so one waveform's junk never evicts the other's real candidates
    // (BUG-MONITOR-MCDPSK-NO-JOIN); a seed held in both still confirms across them (one 32-bit seed
    // space, ofdm_frame::ofdmSeedOfMcDpskSeed).
    std::array<std::vector<std::unique_ptr<PendingSeed>>, 2> pending_;
    std::vector<SeedDirection> anonymous_;               // confirmed by seed alone
    struct HeardPair {
        uint32_t src = 0;
        uint32_t dst = 0;
        int64_t t_ms = 0;
    };
    std::vector<HeardPair> heard_pairs_;                 // named together by an on-air header
    std::map<uint32_t, int> placeholders_;               // placeholder address -> its number N
    std::map<uint32_t, uint32_t> identified_;            // placeholder -> the station's hash
    std::map<std::pair<uint32_t, uint32_t>, int64_t> ended_;  // session pairs ended, when
    int next_placeholder_ = 1;
    JoinStats join_stats_;
};

// FNV-1a 64 of a frame's bytes (the replay fingerprints use the same hash).
uint64_t monitorFrameFnv(const Bytes& bytes);
// True when a frame's sequence number carries information; every front end shows a seq only where
// this is true (MonitorStation's summary, the GUI window, the TNC's MONITOR FRAME line). Header-only:
// the TNC's line formatter (ultra_core) uses it without the modem engine.
inline bool monitorFrameSeqMeaningful(protocol::v2::FrameType type, uint16_t seq) {
    // A frame's sequence number carries information only where its builder takes it from the
    // protocol's state (src/protocol/frame_v2.cpp and their callers):
    //   DATA (makeData)          the sender's per-direction ARQ frame number;
    //   ACK, NACK (makeAck/Nack) the selective-repeat base (SACK), the frame NACKed, or the
    //                            MODE_CHANGE number an ACK answers;
    //   MODE_CHANGE              the session's mode-change number (the ACK echoes it);
    //   BURST_HEADER             the sender's burst group number.
    // Every other builder writes a constant: TURNOVER, TURN_REQUEST, FILE_CANCEL, CONNECT,
    // CONNECT_ACK, CONNECT_NAK 0; DISCONNECT, and the ACK that answers it, DISCONNECT_SEQ (0xFFFF,
    // a marker, not a number).
    if (protocol::v2::isDataFrame(type)) return true;
    switch (type) {
        case protocol::v2::FrameType::ACK:
        case protocol::v2::FrameType::NACK:
        case protocol::v2::FrameType::MODE_CHANGE:
        case protocol::v2::FrameType::BURST_HEADER:
            return seq != protocol::v2::DISCONNECT_SEQ;
        default:
            return false;
    }
}


}  // namespace gui
}  // namespace ultra
