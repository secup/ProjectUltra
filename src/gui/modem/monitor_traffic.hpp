#pragma once

// MonitorTraffic: what a heard session carried, rebuilt from the air alone (monitor mode front
// ends; docs/MONITOR_MODE_DESIGN_2026_12_07.md, "Front ends").
//
// A station's Connection turns the DATA frames its ARQ delivers in sequence order into text
// messages, binary blocks and files (SelectiveRepeatARQ, Connection::handleDataPayload,
// FileTransferController). A monitor hears the same frames - plus every resend, minus the ones it
// missed - and rebuilds the same objects, per direction (src -> dst), with the protocol's own rules:
//  - Delivery in sequence order from an anchor. The anchor is a frame stamped EPOCH_REBASE (created
//    at its sender's window base: nothing below it was outstanding) or a move-epoch change carrying
//    it; a frame at or below the delivery point, or one already held, is a resend.
//  - A frame missed for good is proven by the window: a sender never has a frame more than
//    selective_repeat_arq_policy::kMaxWindow past its oldest unretired one, so hearing seq s proves
//    every seq <= s - kMaxWindow retired at the receiver; a later EPOCH_REBASE proves the same for
//    everything below it. The monitor skips those seqs and drops the object they cut: it never
//    shows a message with a hole in it. Until a fragment that ends an object passes, the
//    reassembly is out of step (a fragment's first byte is content, not a payload type) and only
//    file chunks of a transfer whose FILE_START was heard are used.
//  - Out of step, a text object is still taken PROVISIONALLY (2026-12-08, INV-MONITOR-TEXT-001):
//    a frame whose payload reads {TEXT_MESSAGE_OBJECT, id != 0} starts one; it is reassembled as
//    usual and shown only if the whole object is text a chat or TNC line can hold (strict UTF-8,
//    no control character but TAB / LF / CR, no DEL, no C1) and its id was not delivered. A
//    fragment from inside a text object starts with a byte of its sender's text: 0x04 there is
//    an EOT control, which no such line holds. Cut short (a skipped seq, a move-epoch change, a
//    binary frame, kMaxObjectBytes) or failing the test, it is dropped unseen and the direction
//    stays out of step until the next object end - as without it. Residual: a sender whose own
//    text (or a binary block's bytes) holds 0x04 exactly at a fragment boundary, followed by
//    clean text, is shown as a message: that fragment's tail, the byte after the 0x04 taken as
//    the id. So the first message a joined direction carries is shown, not lost.
//  - Fragments (MORE_FRAG) accumulate; the last completes the object: a text message
//    (TEXT_MESSAGE_OBJECT, legacy TEXT_MESSAGE), a binary block (BINARY_OBJECT, DATA_START..END);
//    OBJECT_RESUME continues an object a move-epoch change interrupted (from the prefix kept at the
//    change); an object id already delivered is the sender's idempotent resend.
//  - Files (interception, 2026-12-07, INV-MONITOR-INTERCEPT-001): FILE_START / FILE_DATA are
//    offset-addressed, so a transfer's wire bytes are kept at their offsets as they are heard (the
//    first copy of a byte wins, as at the station) and its progress is the distinct bytes heard.
//    FileTransferController::checkAndFinalizeReceive's rules decide it: sent as it is, complete at
//    every byte of its size (more is cut off); compressed, complete at every byte up to its last
//    chunk's end (the chunk without MORE_FRAG), then inflated - into at most its declared size and
//    16 MiB (protocol::kFileTransferMaxBytes, the station's bound: INV-OFFAIR-001), so a stream
//    that inflates past what FILE_START declared fails (a decompression bomb never allocates more
//    than the file it claims to be). Then the size and the CRC32 of the original bytes against
//    FILE_START's (protocol::fileCrc32, the sender's function): Verified (CRC OK: integrity against
//    the channel, not proof of who sent it) - the event carries the file - or Failed. Never filled,
//    never guessed: a transfer the monitor did not hear whole ends Incomplete with what it heard
//    and its holes - at the session's end, when the sender starts its next file (it starts one only
//    once the last one left its ARQ), when the 8-bit transfer id comes round, or when its bytes are
//    dropped for memory. Chunks heard before a transfer's FILE_START are staged up to
//    FileTransferController::MAX_PRESTART_STAGE_BYTES, as at the station; a transfer FILE_START
//    never named is never shown; chunks are staged for one transfer of a direction (the newest), as
//    at the station. Memory (stated): a transfer keeps at most protocol::kFileTransferMaxBytes (16
//    MiB - 1, the 24-bit field), bytes past its declared size dropped; a direction holds two
//    transfers at most (the one FILE_START opened, one staged); transfers in progress keep at most
//    kMaxHeldFileBytes (64 MiB) between them - past it the least recently heard other transfer's
//    bytes are dropped (it ends Incomplete). A Verified file's bytes leave with its event (the
//    front end decides how long it keeps them); nothing here writes to disk.
// Pure (no audio, no threads): MonitorRunner runs it on the monitor's thread; CTest drives it.

#include "gui/modem/monitor_station.hpp"
#include "protocol/file_transfer.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/selective_repeat_arq_policy.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace ultra {
namespace gui {

class MonitorTraffic {
public:
    // A sender's DATA frames span at most this many sequence numbers past its oldest unretired one.
    static constexpr uint16_t kMaxWindow =
        static_cast<uint16_t>(protocol::selective_repeat_arq_policy::kMaxWindow);
    // The largest object OBJECT_RESUME can address (its 24-bit offset): a reassembly past it is
    // not an object any sender makes; it is dropped. The stations' own bound (BUG-REASSEMBLY-UNBOUNDED).
    static constexpr size_t kMaxObjectBytes = protocol::kMaxObjectWireBytes;
    // Directions remembered (a memory bound, not a channel quantity: a frequency carries a few
    // sessions at once; the least recently heard direction goes first).
    static constexpr size_t kMaxDirections = 64;
    // Wire bytes of transfers in progress kept, every direction together (a memory bound: four
    // transfers of the largest size). Past it the least recently heard other transfer is dropped.
    static constexpr size_t kMaxHeldFileBytes = size_t{64} << 20;

    MonitorTraffic() = default;
    // A smaller bound than kMaxHeldFileBytes (CTest drives the memory bound with it).
    explicit MonitorTraffic(size_t max_held_file_bytes) : max_held_bytes_(max_held_file_bytes) {}

    // One event from the monitor station, in order. Returns what it completed (Message, Binary),
    // and the final FileProgress of the files a session's end (or a direction forgotten) closed.
    // File progress is coalesced: flushProgress() reports it.
    std::vector<MonitorEvent> onEvent(const MonitorEvent& event);
    // One FileProgress event per transfer heard to move since the last call (call after each
    // block of audio: a burst group's frames are reported together). A transfer's final state
    // (Verified, with the file; Failed; Incomplete) is reported once, then nothing more of it.
    std::vector<MonitorEvent> flushProgress(int64_t t_ms);
    // The audio ended (a recording's end): every transfer still open ends Incomplete (`why`) and is
    // reported; every direction is forgotten.
    std::vector<MonitorEvent> closeAll(int64_t t_ms, const std::string& why);

    size_t directions() const { return dirs_.size(); }
    // Wire bytes of transfers in progress kept now (allocated: vector capacities).
    size_t heldFileBytes() const { return held_bytes_; }

private:
    struct Slot {
        protocol::v2::FrameType type = protocol::v2::FrameType::DATA;
        uint8_t flags = 0;
        Bytes payload;
    };
    struct FileRx {
        uint8_t id = 0;
        bool started = false;      // FILE_START heard
        std::string name;
        uint32_t size = 0;         // the original file's size (FILE_START)
        uint32_t crc = 0;          // the original file's CRC32 (FILE_START)
        bool compressed = false;
        // The wire bytes heard, at their offsets: disjoint, never adjacent blocks (start -> bytes).
        std::map<uint32_t, Bytes> blocks;
        uint32_t received = 0;     // distinct wire bytes heard (the blocks' bytes)
        uint32_t final_end = 0;    // end of the last chunk (FILE_DATA without MORE_FRAG); 0 unknown
        bool prestart_overflow = false;  // not named yet and past the staging bound: not staged
        bool complete = false;     // every byte heard (then verified at once: `final`)
        bool final = false;        // its final state is decided; its bytes are gone
        MonitorEvent::FileState state = MonitorEvent::FileState::Receiving;
        std::string error;         // Failed / Incomplete: why
        uint32_t holes = 0;        // at its final state
        std::shared_ptr<const Bytes> verified;  // Verified: until the event that reports it
        bool dirty = false;        // moved since flushProgress
        int64_t t_ms = 0;          // last heard
    };
    struct Direction {
        uint32_t src = 0;
        uint32_t dst = 0;
        std::string from;
        std::string to;
        int64_t last_ms = 0;               // last heard (eviction order)
        bool session_start_heard = false;  // created at the session's start (seq 0 starts it)
        int epoch = -1;                    // the adopted move epoch (-1: none yet)
        bool anchored = false;
        bool ever_anchored = false;
        uint16_t next_seq = 0;             // next to deliver (anchored)
        std::map<uint16_t, Slot> slots;    // heard, not delivered yet
        std::deque<uint16_t> arrival;      // unanchored: arrival order of `slots` (bounded)
        bool in_step = false;              // at an object boundary: payload types can be trusted
        // The reassembly in progress is a text object started out of step (INV-MONITOR-TEXT-001):
        // in_step is true only on its word; its completion must pass the text test.
        bool provisional = false;
        Bytes reassembly;
        bool reassembly_active = false;
        bool reassembly_binary = false;
        uint8_t reassembly_epoch = 0;
        Bytes resume_stash;
        std::deque<uint8_t> delivered_ids;
        std::map<uint8_t, FileRx> files;
        std::vector<FileRx> retired;       // replaced by a new transfer of the same id: reported once
    };
    using Key = std::pair<uint32_t, uint32_t>;

    Direction& slotFor(const Key& key);
    Direction& direction(const MonitorEvent& ev);
    void onDataFrame(Direction& d, const MonitorEvent& ev, std::vector<MonitorEvent>& out);
    void anchorAt(Direction& d, uint16_t seq);
    void deliverReady(Direction& d, std::vector<MonitorEvent>& out);
    void skipTo(Direction& d, uint16_t seq, std::vector<MonitorEvent>& out);
    void discardSlotsForEpoch(Direction& d);
    void deliver(Direction& d, const Slot& slot, std::vector<MonitorEvent>& out);
    // A provisional text object cut short: dropped unseen, the direction out of step again.
    static void dropProvisional(Direction& d);
    void deliverInStep(Direction& d, Bytes payload, protocol::v2::FrameType type, uint8_t flags,
                       std::vector<MonitorEvent>& out);
    void completeObject(Direction& d, const Bytes& object, bool binary_frames,
                        std::vector<MonitorEvent>& out);
    bool fileFrame(Direction& d, const Bytes& payload, bool more, bool trusted);
    bool fileStart(Direction& d, const Bytes& payload, bool trusted);
    // Keeps the bytes of [lo, lo + len) not held yet; returns how many were new.
    uint32_t keepBytes(FileRx& f, uint32_t lo, const uint8_t* src, uint32_t len);
    static void updateComplete(FileRx& f);
    static uint32_t holesOf(const FileRx& f);
    void verify(FileRx& f);
    // A final state without every byte (Incomplete) or past what is kept (Failed); bytes released.
    void endWith(FileRx& f, MonitorEvent::FileState state, const std::string& why);
    void releaseBytes(FileRx& f);
    bool compressedOverrun(FileRx& f);
    void stageOnly(Direction& d, FileRx& f);
    void boundHeldBytes(const FileRx* keep);
    // A direction about to go: its open transfers end Incomplete and are reported.
    void closeDirection(Direction& d, const std::string& why, std::vector<MonitorEvent>& out);
    MonitorEvent fileEvent(const Direction& d, FileRx& f) const;
    void progressOf(Direction& d, std::vector<MonitorEvent>& out);
    bool alreadyDelivered(const Direction& d, uint8_t id) const;
    void noteDelivered(Direction& d, uint8_t id);
    MonitorEvent derived(const Direction& d, MonitorEvent::Kind kind) const;

    std::map<Key, Direction> dirs_;
    int64_t now_ms_ = 0;
    size_t held_bytes_ = 0;
    size_t max_held_bytes_ = kMaxHeldFileBytes;
    std::vector<MonitorEvent> pending_;    // reports of a direction forgotten between calls
};

// MonitorCopyTally: how well the monitor copied each session it follows - for the operator, the
// difference between "nothing was sent" and "I did not copy it" (2026-12-07). Per session:
//  - frames: the session's frames the monitor decoded, both directions, control frames included (a
//    resend is an air frame of its own and counts);
//  - missed: DATA sequence numbers proven sent that the monitor never decoded. A sender numbers its
//    DATA frames consecutively within a move era (SelectiveRepeatARQ: tx_next_seq_ + 1; a move-epoch
//    bump rewinds to the window base and re-uses seqs, or skips past abandoned ones, and starts a new
//    era), so every seq between two seqs heard in one era was on the air. Counted per direction and
//    era, only between seqs heard: what a sender sent before the first or after the last frame the
//    monitor decoded is unknown and not counted (a lower bound, never a guess; a session's first era
//    need not start at seq 0 - the move epoch is not reset with the sequence numbers). A hole a resend
//    fills is no longer missed; kMaxWindow behind the newest seq, or below an EPOCH_REBASE frame, a
//    hole is final (the sender retired it).
//  - Not counted: control frames the monitor missed (nothing numbers them) and the burst members a
//    descriptor announced but the monitor did not decode (MonitorStation reports decoded members
//    only).
// Pure; MonitorRunner runs it on the monitor's thread and stamps the events it passes on.
class MonitorCopyTally {
public:
    static constexpr int32_t kMaxWindow = MonitorTraffic::kMaxWindow;
    // Sessions remembered (memory bound, as MonitorTraffic::kMaxDirections).
    static constexpr size_t kMaxSessions = 64;

    // One event from the monitor station, in order: counts it, and stamps a frame of a followed
    // session with the session's copy so far (has_copy, copy_frames, copy_missed, session_ms).
    // Reads a DATA frame's bytes (its move era).
    void onEvent(MonitorEvent& event);
    // After a block's events: stamps each SessionEnd in `batch` with its session's final copy and
    // forgets ended sessions. MonitorStation reports a session's end before the frame that ended it
    // (the DISCONNECT's ACK), so the end is stamped once that frame has been counted.
    void closeEnded(std::vector<MonitorEvent>& batch);

    size_t sessions() const { return sessions_.size(); }

private:
    struct Era {
        bool started = false;
        uint8_t epoch = 0;
        int32_t lo = 0;            // oldest seq still open (unwrapped)
        int32_t hi = 0;            // newest seq heard (unwrapped)
        bool lo_final = false;     // seqs below lo were retired: a frame there is never sent again
        std::set<int32_t> heard;   // seqs heard in [lo, hi] (at most kMaxWindow + rebase span)
    };
    struct Dir {
        Era era;
        uint32_t missed_final = 0;
    };
    struct Session {
        uint32_t initiator = 0;
        uint32_t responder = 0;
        int64_t start_ms = 0;
        int64_t last_ms = 0;
        bool ended = false;
        int64_t end_ms = 0;
        uint32_t frames = 0;
        Dir dirs[2];               // [0]: initiator -> responder, [1]: responder -> initiator
    };

    Session* find(uint32_t a, uint32_t b, int64_t t_ms);
    static void noteSeq(Dir& d, uint16_t seq, uint8_t flags);
    static void closeEra(Dir& d);
    static uint32_t missedOf(const Session& s);
    static void stamp(const Session& s, MonitorEvent& event);

    std::vector<Session> sessions_;
};

}  // namespace gui
}  // namespace ultra
