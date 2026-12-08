// monitor_traffic.cpp - passive reassembly of a heard session's DATA payloads (monitor_traffic.hpp).

#include "gui/modem/monitor_traffic.hpp"

#include "protocol/file_transfer.hpp"

#include <algorithm>
#include <cctype>
#include <iterator>

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;
using protocol::PayloadType;

namespace {

// Connection::kDeliveredMessageObjectIdHistory: ids are allocated "most recent + 1", so a new
// object's id is never in the window; the window only has to outlive one object's re-grids.
constexpr size_t kDeliveredIdHistory = 8;

// Seq b - a in the 16-bit sequence space (positive: b is ahead of a).
int seqDelta(uint16_t a, uint16_t b) { return static_cast<int16_t>(static_cast<uint16_t>(b - a)); }

bool isFilePayload(const Bytes& p) {
    return !p.empty() && (p[0] == static_cast<uint8_t>(PayloadType::FILE_START) ||
                          p[0] == static_cast<uint8_t>(PayloadType::FILE_DATA));
}

uint32_t be32(const Bytes& p, size_t at) {
    return (static_cast<uint32_t>(p[at]) << 24) | (static_cast<uint32_t>(p[at + 1]) << 16) |
           (static_cast<uint32_t>(p[at + 2]) << 8) | static_cast<uint32_t>(p[at + 3]);
}

// A name a sender's FILE_START carries: non-empty, no control characters.
bool plausibleFileName(const std::string& name) {
    if (name.empty()) return false;
    return std::none_of(name.begin(), name.end(),
                        [](char c) { return std::iscntrl(static_cast<unsigned char>(c)) != 0; });
}

}  // namespace

MonitorEvent MonitorTraffic::derived(const Direction& d, MonitorEvent::Kind kind) const {
    MonitorEvent ev;
    ev.kind = kind;
    ev.t_ms = now_ms_;
    ev.from_hash = d.src;
    ev.to_hash = d.dst;
    ev.from = d.from;
    ev.to = d.to;
    return ev;
}

MonitorTraffic::Direction& MonitorTraffic::slotFor(const Key& key) {
    if (dirs_.find(key) == dirs_.end() && dirs_.size() >= kMaxDirections) {
        auto oldest = std::min_element(dirs_.begin(), dirs_.end(), [](const auto& a, const auto& b) {
            return a.second.last_ms < b.second.last_ms;
        });
        dirs_.erase(oldest);
    }
    Direction& d = dirs_[key];
    d.last_ms = now_ms_;
    return d;
}

MonitorTraffic::Direction& MonitorTraffic::direction(const MonitorEvent& ev) {
    Direction& d = slotFor({ev.from_hash, ev.to_hash});
    if (d.src == 0 && d.dst == 0) {
        d.src = ev.from_hash;
        d.dst = ev.to_hash;
    }
    // A CONNECT / CONNECT_ACK heard later names a station: keep the latest names.
    if (!ev.from.empty()) d.from = ev.from;
    if (!ev.to.empty()) d.to = ev.to;
    return d;
}

std::vector<MonitorEvent> MonitorTraffic::onEvent(const MonitorEvent& ev) {
    std::vector<MonitorEvent> out;
    now_ms_ = std::max(now_ms_, ev.t_ms);
    switch (ev.kind) {
        case MonitorEvent::Kind::SessionStart:
            if (ev.joined) {
                // Joined mid-QSO: none of the session's start was heard, so nothing is known to
                // start over. A direction already followed (frames heard under placeholder
                // addresses, then identified) keeps its state; a new one is out of step until an
                // object boundary, as any direction heard without its start.
                for (const Key& k :
                     {Key{ev.from_hash, ev.to_hash}, Key{ev.to_hash, ev.from_hash}}) {
                    Direction& d = slotFor(k);
                    d.src = k.first;
                    d.dst = k.second;
                    d.from = k.first == ev.from_hash ? ev.from : ev.to;
                    d.to = k.first == ev.from_hash ? ev.to : ev.from;
                }
                return out;
            }
            [[fallthrough]];
        case MonitorEvent::Kind::SessionEnd: {
            // Both directions start over: a session's sequence numbers, move epochs, object ids
            // and transfer ids are its own. A new session's directions know where they start.
            // A file's last progress is reported before its direction goes.
            for (const Key& k : {Key{ev.from_hash, ev.to_hash}, Key{ev.to_hash, ev.from_hash}}) {
                auto it = dirs_.find(k);
                if (it == dirs_.end()) continue;
                progressOf(it->second, out);
                dirs_.erase(it);
            }
            if (ev.kind == MonitorEvent::Kind::SessionStart) {
                for (const Key& k :
                     {Key{ev.from_hash, ev.to_hash}, Key{ev.to_hash, ev.from_hash}}) {
                    Direction& d = slotFor(k);
                    d.src = k.first;
                    d.dst = k.second;
                    d.from = k.first == ev.from_hash ? ev.from : ev.to;
                    d.to = k.first == ev.from_hash ? ev.to : ev.from;
                    d.session_start_heard = true;
                }
            }
            return out;
        }
        case MonitorEvent::Kind::Identified: {
            // A direction heard under placeholder addresses is from -> to: its reassembly moves to
            // the stations' key (a direction already there that holds nothing gives way to it).
            auto it = dirs_.find(Key{ev.alias_from_hash, ev.alias_to_hash});
            if (it == dirs_.end()) return out;
            Direction moved = std::move(it->second);
            dirs_.erase(it);
            const Key target{ev.from_hash, ev.to_hash};
            auto existing = dirs_.find(target);
            if (existing != dirs_.end()) {
                const Direction& e = existing->second;
                if (e.ever_anchored || !e.slots.empty() || !e.files.empty() || e.reassembly_active) {
                    return out;  // the stations' own direction already carries traffic
                }
                dirs_.erase(existing);
            }
            moved.src = ev.from_hash;
            moved.dst = ev.to_hash;
            moved.from = ev.from;
            moved.to = ev.to;
            dirs_.emplace(target, std::move(moved));
            return out;
        }
        case MonitorEvent::Kind::Frame:
            break;
        default:
            return out;
    }
    if (!ev.has_frame_type || !v2::isDataFrame(ev.frame_type) || ev.frame.empty()) return out;
    if (ev.from_hash == 0 || ev.to_hash == 0) return out;
    onDataFrame(direction(ev), ev, out);
    return out;
}

void MonitorTraffic::onDataFrame(Direction& d, const MonitorEvent& ev,
                                 std::vector<MonitorEvent>& out) {
    auto frame = v2::DataFrame::deserialize(ev.frame);
    if (!frame || frame->payload.empty()) return;
    Slot slot;
    slot.type = frame->type;
    slot.flags = frame->flags;
    slot.payload = std::move(frame->payload);
    const uint16_t seq = frame->seq;
    const int epoch = v2::epochFromFlags(slot.flags);
    const bool rebase = (slot.flags & v2::Flags::EPOCH_REBASE) != 0;

    if (epoch != d.epoch) {
        // A new move era (SelectiveRepeatARQ::handleMoveEpochOnData): the old era's undelivered
        // frames are gone at the receiver too; with EPOCH_REBASE this frame is the era's base.
        d.epoch = epoch;
        discardSlotsForEpoch(d);
        d.anchored = false;
        if (rebase) anchorAt(d, seq);
    } else if (d.anchored && rebase && seqDelta(d.next_seq, seq) > 0) {
        // Nothing below an EPOCH_REBASE frame was outstanding at its sender when it was made:
        // what the monitor still lacks below it was retired at the receiver.
        d.slots.emplace(seq, slot);
        deliverReady(d, out);
        if (seqDelta(d.next_seq, seq) > 0) skipTo(d, seq, out);
    } else if (!d.anchored && rebase) {
        // The era's base, heard late (an RTO resend): anchor; keep what is held at or above it. A
        // frame held just below it that ends an object puts the anchor on an object boundary.
        auto below = d.slots.find(static_cast<uint16_t>(seq - 1));
        if (below != d.slots.end() && (below->second.flags & v2::Flags::MORE_FRAG) == 0) {
            d.in_step = true;
        }
        anchorAt(d, seq);
        for (auto it = d.slots.begin(); it != d.slots.end();) {
            const int delta = seqDelta(seq, it->first);
            it = (delta < 0 || delta >= kMaxWindow) ? d.slots.erase(it) : std::next(it);
        }
        d.arrival.clear();
    }

    if (!d.anchored) {
        // Hold it for the anchor (bounded: the window is the most an anchor can make deliverable);
        // a file chunk of a transfer already named is used now (offset-addressed).
        if (slot.type == v2::FrameType::DATA) {
            fileFrame(d, slot.payload, (slot.flags & v2::Flags::MORE_FRAG) != 0, false);
        }
        if (d.slots.emplace(seq, std::move(slot)).second) {
            d.arrival.push_back(seq);
            while (d.arrival.size() > kMaxWindow) {
                d.slots.erase(d.arrival.front());
                d.arrival.pop_front();
            }
        }
        return;
    }

    const int delta = seqDelta(d.next_seq, seq);
    if (delta < 0) return;  // a resend of a delivered frame
    if (delta >= kMaxWindow) {
        // Its sender's oldest unretired frame is above seq - kMaxWindow: every seq up to there was
        // delivered at the receiver (or given up), heard here or not.
        d.slots.emplace(seq, std::move(slot));
        skipTo(d, static_cast<uint16_t>(seq - kMaxWindow + 1), out);
    } else {
        d.slots.emplace(seq, std::move(slot));  // a resend of a held frame changes nothing
    }
    deliverReady(d, out);
}

void MonitorTraffic::anchorAt(Direction& d, uint16_t seq) {
    // The first anchor of a direction whose session start was heard, at seq 0, is the session's
    // first frame: it begins an object. Any other anchor may fall inside one.
    if (!d.ever_anchored && d.session_start_heard && seq == 0) d.in_step = true;
    d.anchored = true;
    d.ever_anchored = true;
    d.next_seq = seq;
}

void MonitorTraffic::deliverReady(Direction& d, std::vector<MonitorEvent>& out) {
    for (auto it = d.slots.find(d.next_seq); it != d.slots.end(); it = d.slots.find(d.next_seq)) {
        Slot slot = std::move(it->second);
        d.slots.erase(it);
        d.next_seq = static_cast<uint16_t>(d.next_seq + 1);
        deliver(d, slot, out);
    }
}

// Move the delivery point up to `seq`, delivering what is held on the way: a seq not held there
// was retired at the receiver unheard - the object it was part of is lost here.
void MonitorTraffic::skipTo(Direction& d, uint16_t seq, std::vector<MonitorEvent>& out) {
    while (seqDelta(d.next_seq, seq) > 0) {
        auto it = d.slots.find(d.next_seq);
        if (it != d.slots.end()) {
            Slot slot = std::move(it->second);
            d.slots.erase(it);
            d.next_seq = static_cast<uint16_t>(d.next_seq + 1);
            deliver(d, slot, out);
            continue;
        }
        d.next_seq = static_cast<uint16_t>(d.next_seq + 1);
        d.in_step = false;
        d.reassembly.clear();
        d.reassembly_active = false;
        d.reassembly_binary = false;
    }
    deliverReady(d, out);
}

void MonitorTraffic::discardSlotsForEpoch(Direction& d) {
    // SelectiveRepeatARQ::discardRxStateForEpochAdoption: buffered file chunks reach the file layer
    // (offset-addressed: durable), everything else is dropped - the sender re-sends it in the new era.
    for (auto& [seq, slot] : d.slots) {
        (void)seq;
        if (slot.type == v2::FrameType::DATA) {
            fileFrame(d, slot.payload, (slot.flags & v2::Flags::MORE_FRAG) != 0, false);
        }
    }
    d.slots.clear();
    d.arrival.clear();
}

void MonitorTraffic::deliver(Direction& d, const Slot& slot, std::vector<MonitorEvent>& out) {
    const bool more = (slot.flags & v2::Flags::MORE_FRAG) != 0;
    if (!d.in_step) {
        // Out of step: a fragment's first byte may be content. A chunk of a named transfer is
        // still a chunk (offset-addressed); the first fragment that ends an object puts the
        // reassembly back in step.
        if (slot.type == v2::FrameType::DATA) fileFrame(d, slot.payload, more, false);
        if (!more) d.in_step = true;
        return;
    }
    deliverInStep(d, slot.payload, slot.type, slot.flags, out);
}

// Connection::handleDataPayload, without the protocol side effects.
void MonitorTraffic::deliverInStep(Direction& d, Bytes payload, v2::FrameType type, uint8_t flags,
                                   std::vector<MonitorEvent>& out) {
    if (payload.empty()) return;
    const uint8_t frame_epoch = v2::epochFromFlags(flags);
    if ((flags & v2::Flags::EPOCH_REBASE) != 0 && d.reassembly_active &&
        frame_epoch != d.reassembly_epoch) {
        // A move-epoch change interrupted the object: keep its prefix for OBJECT_RESUME.
        if (d.reassembly.size() >= protocol::kMessageObjectPrefixBytes &&
            (d.reassembly[0] == static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT) ||
             d.reassembly[0] == static_cast<uint8_t>(PayloadType::BINARY_OBJECT))) {
            d.resume_stash = std::move(d.reassembly);
        }
        d.reassembly.clear();
        d.reassembly_active = false;
        d.reassembly_binary = false;
    }
    if (!d.reassembly_active && payload.size() >= protocol::kObjectResumeHeaderBytes &&
        payload[0] == static_cast<uint8_t>(PayloadType::OBJECT_RESUME)) {
        const uint8_t obj_type = payload[1];
        const uint8_t object_id = payload[2];
        const uint32_t off = (static_cast<uint32_t>(payload[3]) << 16) |
                             (static_cast<uint32_t>(payload[4]) << 8) |
                             static_cast<uint32_t>(payload[5]);
        const bool object_type = obj_type == static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT) ||
                                 obj_type == static_cast<uint8_t>(PayloadType::BINARY_OBJECT);
        Bytes rebuilt;
        if (object_type && d.resume_stash.size() >= off &&
            off >= protocol::kMessageObjectPrefixBytes && d.resume_stash[0] == obj_type &&
            d.resume_stash[1] == object_id) {
            rebuilt.assign(d.resume_stash.begin(), d.resume_stash.begin() + off);
        } else if (object_type && alreadyDelivered(d, object_id)) {
            rebuilt = {obj_type, object_id};  // completes as a duplicate
        } else {
            // The prefix is not held here (the monitor missed part of it): never show the object.
            rebuilt = {protocol::kUnresumableObjectMarker};
        }
        d.resume_stash.clear();
        rebuilt.insert(rebuilt.end(), payload.begin() + protocol::kObjectResumeHeaderBytes,
                       payload.end());
        deliverInStep(d, std::move(rebuilt), type,
                      static_cast<uint8_t>(flags & ~v2::Flags::EPOCH_REBASE), out);
        return;
    }

    const bool more = (flags & v2::Flags::MORE_FRAG) != 0;
    const bool binary_frames = type == v2::FrameType::DATA_START ||
                               type == v2::FrameType::DATA_CONT || type == v2::FrameType::DATA_END;
    // Only a frame that can start a payload is the file layer's (BUG-FRAGMENT-ROUTED-AS-FILE).
    bool file_receiving = false;
    for (const auto& [id, f] : d.files) {
        (void)id;
        file_receiving = file_receiving || (f.started && !f.complete);
    }
    const bool mid_object = d.reassembly_active && !file_receiving;
    if (!binary_frames && !mid_object && isFilePayload(payload)) {
        fileFrame(d, payload, more, true);
        return;
    }
    if (more) {
        if (d.reassembly_active && d.reassembly_binary != binary_frames) {
            d.reassembly.clear();
            d.reassembly_active = false;
        }
        if (!d.reassembly_active) {
            d.reassembly_active = true;
            d.reassembly_binary = binary_frames;
            d.reassembly_epoch = frame_epoch;
        }
        d.reassembly.insert(d.reassembly.end(), payload.begin(), payload.end());
        if (d.reassembly.size() > kMaxObjectBytes) {
            d.reassembly.clear();
            d.reassembly_active = false;
            d.in_step = false;  // its remaining fragments are content, not payload types
        }
        return;
    }
    Bytes object;
    if (d.reassembly_active && d.reassembly_binary != binary_frames) {
        d.reassembly.clear();
        d.reassembly_active = false;
    }
    if (!d.reassembly.empty()) {
        object = std::move(d.reassembly);
        object.insert(object.end(), payload.begin(), payload.end());
    } else {
        object = std::move(payload);
    }
    d.reassembly.clear();
    d.reassembly_active = false;
    d.reassembly_binary = false;
    d.reassembly_epoch = 0;
    completeObject(d, object, binary_frames, out);
}

void MonitorTraffic::completeObject(Direction& d, const Bytes& object, bool binary_frames,
                                    std::vector<MonitorEvent>& out) {
    if (object.empty()) return;
    const bool has_prefix = object.size() >= protocol::kMessageObjectPrefixBytes;
    const uint8_t kind = object[0];
    auto binary = [&](size_t start) {
        MonitorEvent ev = derived(d, MonitorEvent::Kind::Binary);
        ev.payload_bytes = object.size() - std::min(start, object.size());
        ev.summary = "data block " + std::to_string(ev.payload_bytes) + " bytes";
        out.push_back(std::move(ev));
    };
    if (binary_frames) {
        if (has_prefix && kind == static_cast<uint8_t>(PayloadType::BINARY_OBJECT)) {
            if (alreadyDelivered(d, object[1])) return;
            noteDelivered(d, object[1]);
            binary(protocol::kMessageObjectPrefixBytes);
        } else {
            binary(0);  // a bare block from an older sender
        }
        return;
    }
    size_t start = 0;
    if (has_prefix && kind == static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT)) {
        if (alreadyDelivered(d, object[1])) return;
        noteDelivered(d, object[1]);
        start = protocol::kMessageObjectPrefixBytes;
    } else if (has_prefix && kind == static_cast<uint8_t>(PayloadType::BINARY_OBJECT)) {
        if (alreadyDelivered(d, object[1])) return;
        noteDelivered(d, object[1]);
        binary(protocol::kMessageObjectPrefixBytes);
        return;
    } else if (kind == static_cast<uint8_t>(PayloadType::TEXT_MESSAGE)) {
        start = 1;
    } else {
        return;  // not a whole object (Connection drops it the same way)
    }
    if (object.size() <= start) return;
    MonitorEvent ev = derived(d, MonitorEvent::Kind::Message);
    ev.text.assign(object.begin() + static_cast<std::ptrdiff_t>(start), object.end());
    ev.payload_bytes = ev.text.size();
    ev.summary = "message " + d.from + " -> " + d.to + ": " + ev.text;
    out.push_back(std::move(ev));
}

// A FILE_START / FILE_DATA payload. `trusted`: the reassembly is in step (it is a payload's first
// byte); else only a chunk of a transfer whose FILE_START was heard is taken.
bool MonitorTraffic::fileFrame(Direction& d, const Bytes& p, bool more, bool trusted) {
    if (!isFilePayload(p)) return false;
    if (p[0] == static_cast<uint8_t>(PayloadType::FILE_START)) {
        // TYPE(1) FLAGS(1) SIZE(4: transfer id << 24 | size) CRC32(4) NAME
        if (p.size() < protocol::FileTransferController::MIN_FILE_START_PAYLOAD) return false;
        const uint32_t size_field = be32(p, 2);
        const uint8_t id = protocol::fileTransferIdOf(size_field);
        std::string name(p.begin() + protocol::FileTransferController::FILE_START_FIXED_OVERHEAD,
                         p.end());
        if (!trusted && (id == 0 || !plausibleFileName(name))) return false;
        FileRx& f = d.files[id];
        const uint32_t size = id != 0 ? protocol::fileTransferValueOf(size_field) : size_field;
        if (f.started && f.name == name && f.size == size) return true;  // a resent FILE_START
        if (f.started) f = FileRx{};  // the 8-bit transfer id came round to a new file
        f.id = id;
        f.started = true;
        f.name = std::move(name);
        f.size = size;
        f.compressed = (p[1] & protocol::FileFlags::COMPRESSED) != 0;
        updateComplete(f);  // chunks heard before it (staged, as the receiver stages them)
        f.dirty = true;
        f.t_ms = now_ms_;
        return true;
    }
    // FILE_DATA: TYPE(1) OFFSET(4: transfer id << 24 | offset) DATA
    if (p.size() <= protocol::FileTransferController::FILE_DATA_OVERHEAD) return false;
    const uint32_t offset_field = be32(p, 1);
    const uint8_t id = protocol::fileTransferIdOf(offset_field);
    auto it = d.files.find(id);
    if (!trusted && (it == d.files.end() || !it->second.started)) return false;
    FileRx& f = d.files[id];
    f.id = id;
    if (f.complete) return true;  // a late copy of a finished transfer's chunk
    const uint32_t start = id != 0 ? protocol::fileTransferValueOf(offset_field) : offset_field;
    const uint32_t len =
        static_cast<uint32_t>(p.size() - protocol::FileTransferController::FILE_DATA_OVERHEAD);
    uint32_t lo = start;
    uint32_t hi = start + len;
    if (!more) f.final_end = hi;
    // Merge [lo, hi) into the disjoint ranges; count only bytes not heard before.
    auto r = f.ranges.upper_bound(lo);
    if (r != f.ranges.begin()) {
        auto prev = std::prev(r);
        if (prev->second >= lo) r = prev;
    }
    uint32_t covered = 0;
    while (r != f.ranges.end() && r->first <= hi) {
        const uint32_t a = std::max(lo, r->first);
        const uint32_t b = std::min(hi, r->second);
        if (b > a) covered += b - a;
        lo = std::min(lo, r->first);
        hi = std::max(hi, r->second);
        r = f.ranges.erase(r);
    }
    f.ranges.emplace(lo, hi);
    f.received += len - std::min(len, covered);
    updateComplete(f);
    f.dirty = true;
    f.t_ms = now_ms_;
    return true;
}

// Complete: every byte from 0 to the end - the file's size when sent as it is, the last chunk's
// end when compressed (its compressed length is known only then). A transfer never named by its
// FILE_START is not shown at all.
void MonitorTraffic::updateComplete(FileRx& f) {
    const uint32_t end = (f.started && !f.compressed) ? f.size : f.final_end;
    f.complete = f.started && end > 0 && f.ranges.size() == 1 && f.ranges.begin()->first == 0 &&
                 f.ranges.begin()->second >= end;
}

std::vector<MonitorEvent> MonitorTraffic::flushProgress(int64_t t_ms) {
    std::vector<MonitorEvent> out;
    now_ms_ = std::max(now_ms_, t_ms);
    for (auto& [key, d] : dirs_) {
        (void)key;
        progressOf(d, out);
    }
    return out;
}

void MonitorTraffic::progressOf(Direction& d, std::vector<MonitorEvent>& out) {
    for (auto& [id, f] : d.files) {
        (void)id;
        if (!f.dirty || !f.started) continue;  // a transfer is shown once FILE_START names it
        f.dirty = false;
        MonitorEvent ev = derived(d, MonitorEvent::Kind::FileProgress);
        ev.file_name = f.name;
        ev.file_size = f.size;
        ev.file_received = f.received;
        ev.file_compressed = f.compressed;
        ev.file_wire_size = f.compressed ? f.final_end : f.size;
        ev.file_complete = f.complete;
        ev.summary = "file " + f.name + " " + d.from + " -> " + d.to + ": " +
                     std::to_string(f.received) +
                     (ev.file_wire_size > 0 ? " of " + std::to_string(ev.file_wire_size) : "") +
                     " bytes" + (f.complete ? ", complete" : "");
        out.push_back(std::move(ev));
    }
}

bool MonitorTraffic::alreadyDelivered(const Direction& d, uint8_t id) const {
    return std::find(d.delivered_ids.begin(), d.delivered_ids.end(), id) != d.delivered_ids.end();
}

void MonitorTraffic::noteDelivered(Direction& d, uint8_t id) {
    d.delivered_ids.push_back(id);
    while (d.delivered_ids.size() > kDeliveredIdHistory) d.delivered_ids.pop_front();
}

// ============================================================================
// MonitorCopyTally
// ============================================================================

MonitorCopyTally::Session* MonitorCopyTally::find(uint32_t a, uint32_t b, int64_t t_ms) {
    // The live session of the pair; else one that ended in this same report (its last frame).
    Session* ended = nullptr;
    for (auto& s : sessions_) {
        const bool pair = (s.initiator == a && s.responder == b) || (s.initiator == b && s.responder == a);
        if (!pair) continue;
        if (!s.ended) return &s;
        if (s.end_ms == t_ms) ended = &s;
    }
    return ended;
}

void MonitorCopyTally::closeEra(Dir& d) {
    Era& e = d.era;
    if (e.started) {
        d.missed_final += static_cast<uint32_t>(e.hi - e.lo + 1) - static_cast<uint32_t>(e.heard.size());
    }
    e = Era{};
}

void MonitorCopyTally::noteSeq(Dir& d, uint16_t seq, uint8_t flags) {
    Era& e = d.era;
    const uint8_t epoch = v2::epochFromFlags(flags);
    // A new move era: what the old one lacks stays missed (its seqs are re-used or abandoned).
    if (e.started && epoch != e.epoch) closeEra(d);
    if (!e.started) {
        e.started = true;
        e.epoch = epoch;
        e.lo = e.hi = seq;
        e.heard.insert(seq);
        return;
    }
    // Unwrapped next to the newest seq (16-bit sequence numbers; an era spans far less than 2^15).
    const auto hi16 = static_cast<uint16_t>(static_cast<uint32_t>(e.hi));
    const int32_t u = e.hi + static_cast<int16_t>(static_cast<uint16_t>(seq - hi16));
    // A seq the sender has retired is never on the air again: such a frame is not this era's.
    if (u <= e.hi - kMaxWindow || (e.lo_final && u < e.lo)) return;
    if (u < e.lo) e.lo = u;  // a resend below the first seq heard: the seqs between were sent
    e.heard.insert(u);
    if (u > e.hi) e.hi = u;
    // Final below: kMaxWindow behind the newest seq; below an EPOCH_REBASE frame (nothing below it
    // was outstanding at its sender).
    int32_t final_below = e.hi - kMaxWindow + 1;
    if ((flags & v2::Flags::EPOCH_REBASE) != 0) final_below = std::max(final_below, u);
    if (final_below > e.lo) {
        const auto end = e.heard.lower_bound(final_below);
        const auto heard = static_cast<uint32_t>(std::distance(e.heard.begin(), end));
        d.missed_final += static_cast<uint32_t>(final_below - e.lo) - heard;
        e.heard.erase(e.heard.begin(), end);
        e.lo = final_below;
        e.lo_final = true;
    }
}

uint32_t MonitorCopyTally::missedOf(const Session& s) {
    uint32_t missed = 0;
    for (const Dir& d : s.dirs) {
        missed += d.missed_final;
        if (d.era.started) {
            missed += static_cast<uint32_t>(d.era.hi - d.era.lo + 1) -
                      static_cast<uint32_t>(d.era.heard.size());
        }
    }
    return missed;
}

void MonitorCopyTally::stamp(const Session& s, MonitorEvent& ev) {
    ev.has_copy = true;
    ev.copy_frames = s.frames;
    ev.copy_missed = missedOf(s);
    ev.session_ms = std::max<int64_t>(0, (s.ended ? s.end_ms : ev.t_ms) - s.start_ms);
}

void MonitorCopyTally::onEvent(MonitorEvent& ev) {
    switch (ev.kind) {
        case MonitorEvent::Kind::SessionStart: {
            // A new session of the pair replaces what is left of an old one.
            sessions_.erase(std::remove_if(sessions_.begin(), sessions_.end(),
                                           [&](const Session& s) {
                                               return (s.initiator == ev.from_hash && s.responder == ev.to_hash) ||
                                                      (s.initiator == ev.to_hash && s.responder == ev.from_hash);
                                           }),
                            sessions_.end());
            if (sessions_.size() >= kMaxSessions) {
                auto oldest = std::min_element(sessions_.begin(), sessions_.end(),
                                               [](const Session& a, const Session& b) {
                                                   return a.last_ms < b.last_ms;
                                               });
                sessions_.erase(oldest);
            }
            Session s;
            s.initiator = ev.from_hash;
            s.responder = ev.to_hash;
            s.start_ms = s.last_ms = ev.t_ms;
            sessions_.push_back(std::move(s));
            return;
        }
        case MonitorEvent::Kind::SessionEnd: {
            Session* s = find(ev.from_hash, ev.to_hash, ev.t_ms);
            if (s && !s->ended) {
                s->ended = true;
                s->end_ms = ev.t_ms;
                stamp(*s, ev);  // final once closeEnded() has counted the report's last frame
            }
            return;
        }
        case MonitorEvent::Kind::Frame:
            break;
        default:
            return;
    }
    if (!ev.has_frame_type || ev.from_hash == 0 || ev.to_hash == 0) return;
    Session* s = find(ev.from_hash, ev.to_hash, ev.t_ms);
    if (!s) return;
    ++s->frames;
    s->last_ms = std::max(s->last_ms, ev.t_ms);
    if (v2::isDataFrame(ev.frame_type) && !ev.frame.empty()) {
        if (auto df = v2::DataFrame::deserialize(ev.frame)) {
            noteSeq(s->dirs[ev.from_hash == s->initiator ? 0 : 1], df->seq, df->flags);
        }
    }
    stamp(*s, ev);
}

void MonitorCopyTally::closeEnded(std::vector<MonitorEvent>& batch) {
    for (MonitorEvent& ev : batch) {
        if (ev.kind != MonitorEvent::Kind::SessionEnd || !ev.has_copy) continue;
        for (const Session& s : sessions_) {
            if (s.ended && s.end_ms == ev.t_ms &&
                ((s.initiator == ev.from_hash && s.responder == ev.to_hash) ||
                 (s.initiator == ev.to_hash && s.responder == ev.from_hash))) {
                stamp(s, ev);
                break;
            }
        }
    }
    sessions_.erase(std::remove_if(sessions_.begin(), sessions_.end(),
                                   [](const Session& s) { return s.ended; }),
                    sessions_.end());
}

}  // namespace gui
}  // namespace ultra
