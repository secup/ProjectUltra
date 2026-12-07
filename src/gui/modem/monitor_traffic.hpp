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
//  - Fragments (MORE_FRAG) accumulate; the last completes the object: a text message
//    (TEXT_MESSAGE_OBJECT, legacy TEXT_MESSAGE), a binary block (BINARY_OBJECT, DATA_START..END);
//    OBJECT_RESUME continues an object a move-epoch change interrupted (from the prefix kept at the
//    change); an object id already delivered is the sender's idempotent resend.
//  - FILE_START / FILE_DATA are offset-addressed: a file's progress is the distinct bytes heard of
//    its transfer (FILE_START names it). Nothing is ever written to disk.
// Pure (no audio, no threads): MonitorRunner runs it on the monitor's thread; CTest drives it.

#include "gui/modem/monitor_station.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/selective_repeat_arq_policy.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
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
    // not an object any sender makes; it is dropped.
    static constexpr size_t kMaxObjectBytes = size_t{1} << 24;
    // Directions remembered (a memory bound, not a channel quantity: a frequency carries a few
    // sessions at once; the least recently heard direction goes first).
    static constexpr size_t kMaxDirections = 64;

    // One event from the monitor station, in order. Returns what it completed (Message, Binary).
    // File progress is coalesced: flushProgress() reports it.
    std::vector<MonitorEvent> onEvent(const MonitorEvent& event);
    // One FileProgress event per transfer heard to move since the last call (call after each
    // block of audio: a burst group's frames are reported together).
    std::vector<MonitorEvent> flushProgress(int64_t t_ms);

    size_t directions() const { return dirs_.size(); }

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
        uint32_t size = 0;         // the file's size (FILE_START)
        bool compressed = false;
        std::map<uint32_t, uint32_t> ranges;  // [start, end) heard, disjoint
        uint32_t received = 0;
        uint32_t final_end = 0;    // end of the last chunk (FILE_DATA without MORE_FRAG); 0 unknown
        bool complete = false;
        bool dirty = false;        // moved since flushProgress
        int64_t t_ms = 0;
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
        Bytes reassembly;
        bool reassembly_active = false;
        bool reassembly_binary = false;
        uint8_t reassembly_epoch = 0;
        Bytes resume_stash;
        std::deque<uint8_t> delivered_ids;
        std::map<uint8_t, FileRx> files;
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
    void deliverInStep(Direction& d, Bytes payload, protocol::v2::FrameType type, uint8_t flags,
                       std::vector<MonitorEvent>& out);
    void completeObject(Direction& d, const Bytes& object, bool binary_frames,
                        std::vector<MonitorEvent>& out);
    bool fileFrame(Direction& d, const Bytes& payload, bool more, bool trusted);
    static void updateComplete(FileRx& f);
    void progressOf(Direction& d, std::vector<MonitorEvent>& out);
    bool alreadyDelivered(const Direction& d, uint8_t id) const;
    void noteDelivered(Direction& d, uint8_t id);
    MonitorEvent derived(const Direction& d, MonitorEvent::Kind kind) const;

    std::map<Key, Direction> dirs_;
    int64_t now_ms_ = 0;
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
