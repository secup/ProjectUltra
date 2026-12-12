// monitor_traffic.cpp - passive reassembly of a heard session's DATA payloads (monitor_traffic.hpp).

#include "gui/modem/monitor_traffic.hpp"

#include "ultra/display_safe.hpp"

#include "protocol/compression.hpp"
#include "protocol/file_transfer.hpp"
#include "wire/v2_frame.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <iterator>
#include <optional>
#include <string_view>
#include <utility>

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

// A payload that can start a text object: {TEXT_MESSAGE_OBJECT, object id}. A sender never
// allocates id 0 (Connection::allocateMessageObjectId: "no identity"), so {0x04, 0x00} starts none.
bool startsTextObject(const Bytes& p) {
    return p.size() >= protocol::kMessageObjectPrefixBytes &&
           p[0] == static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT) && p[1] != 0;
}

// Text a chat or TNC line can hold (INV-MONITOR-TEXT-001): strict UTF-8 (shortest form, no
// surrogates, nothing past U+10FFFF) with no C0 control but TAB, LF and CR, no DEL, no C1. The test a
// text object started out of step must pass before it is shown. Bytes that are not text fail it fast:
// a random byte string of n bytes passes with probability ~0.47^n (each position must be one of the
// 98 printable / TAB / LF / CR values, or open a well-formed multi-byte character): 1.5e-10 at 30.
bool plausibleText(const Bytes& b, size_t start) {
    if (start >= b.size()) return false;
    const std::string_view s(reinterpret_cast<const char*>(b.data()) + start, b.size() - start);
    for (size_t i = 0; i < s.size();) {
        uint32_t cp = 0;
        const size_t len = display_safe_detail::decodeUtf8(s, i, cp);
        if (len == 0) return false;
        if (cp < 0x20 && cp != '\t' && cp != '\n' && cp != '\r') return false;
        if (cp >= 0x7F && cp <= 0x9F) return false;  // DEL, C1
        i += len;
    }
    return true;
}

// A name or a message off the air in a one-line summary: the shared display escape (controls,
// bidi / format characters, bytes that are not UTF-8 shown as escapes; INV-OFFAIR-001).
std::string printable(const std::string& s) { return displaySafe(s); }

std::string hex32(uint32_t v) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%08X", static_cast<unsigned>(v));
    return buf;
}

// 16 MiB, or N bytes below a MiB.
std::string bytesText(size_t n) {
    if (n >= (size_t{1} << 20) && n % (size_t{1} << 20) == 0) return std::to_string(n >> 20) + " MiB";
    return std::to_string(n) + " bytes";
}

using FileState = MonitorEvent::FileState;
using protocol::FileTransferController;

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
        closeDirection(oldest->second, "forgotten: heard less recently than any other direction",
                       pending_);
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
            // A file still open ends Incomplete and is reported before its direction goes.
            const std::string why =
                ev.kind == MonitorEvent::Kind::SessionEnd
                    ? "the session ended" + (ev.text.empty() ? std::string() : " (" + ev.text + ")")
                    : std::string("a new session between the two stations began");
            for (const Key& k : {Key{ev.from_hash, ev.to_hash}, Key{ev.to_hash, ev.from_hash}}) {
                auto it = dirs_.find(k);
                if (it == dirs_.end()) continue;
                closeDirection(it->second, why, out);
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
            break;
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
            if (ev.has_frame_type && v2::isDataFrame(ev.frame_type) && !ev.frame.empty() &&
                ev.from_hash != 0 && ev.to_hash != 0) {
                onDataFrame(direction(ev), ev, out);
            }
            break;
        default:
            break;
    }
    // A direction forgotten meanwhile (kMaxDirections) reports its open files too.
    for (auto& p : pending_) out.push_back(std::move(p));
    pending_.clear();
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
            dropProvisional(d);  // an older era's provisional object never reaches this boundary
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
        d.provisional = false;
        d.reassembly.clear();
        d.reassembly_active = false;
        d.reassembly_binary = false;
    }
    deliverReady(d, out);
}

void MonitorTraffic::dropProvisional(Direction& d) {
    if (!d.provisional) return;
    d.provisional = false;
    d.in_step = false;
    d.reassembly.clear();
    d.reassembly_active = false;
    d.reassembly_binary = false;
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
    if (d.provisional) {
        // A provisional text object goes on only in plain DATA frames of its own move era: a
        // binary frame (DATA_START..END) or any frame of another era cuts it - dropped, never
        // resumed (an OBJECT_RESUME continues only an object whose start was trusted).
        if (slot.type != v2::FrameType::DATA ||
            v2::epochFromFlags(slot.flags) != d.reassembly_epoch) {
            dropProvisional(d);
        }
    }
    if (!d.in_step) {
        // Out of step: a fragment's first byte may be content. A chunk of a named transfer is
        // still a chunk (offset-addressed); the first fragment that ends an object puts the
        // reassembly back in step. A frame that reads as a text object's start starts one
        // provisionally (INV-MONITOR-TEXT-001): shown only if the whole object passes the text test.
        if (slot.type == v2::FrameType::DATA) fileFrame(d, slot.payload, more, false);
        if (slot.type != v2::FrameType::DATA || !startsTextObject(slot.payload)) {
            if (!more) d.in_step = true;
            return;
        }
        d.in_step = true;
        d.provisional = true;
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
        payload[protocol::file_payload::kType] == static_cast<uint8_t>(PayloadType::OBJECT_RESUME)) {
        namespace resume = protocol::file_payload::resume;
        const uint8_t obj_type = payload[resume::kObjectType];
        const uint8_t object_id = payload[resume::kObjectId];
        const uint32_t off = v2::layout::getBe24(payload.data() + resume::kOffset);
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
        file_receiving = file_receiving || (f.started && !f.final);
    }
    const bool mid_object = d.reassembly_active && !file_receiving;
    if (!binary_frames && !mid_object && isFilePayload(payload)) {
        // Inside a provisional object the step is not proven: a FILE_START must stand on its own.
        fileFrame(d, payload, more, !d.provisional);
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
            d.provisional = false;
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
    // An object started out of step is shown only as a whole text object its sender could have
    // made (INV-MONITOR-TEXT-001); anything else ends here unseen. Either way its last fragment
    // ended an object: the direction is in step after it.
    const bool provisional = std::exchange(d.provisional, false);
    if (object.empty()) return;
    const bool has_prefix = object.size() >= protocol::kMessageObjectPrefixBytes;
    const uint8_t kind = object[0];
    if (provisional &&
        (binary_frames || !has_prefix || kind != static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT) ||
         object[1] == 0 || !plausibleText(object, protocol::kMessageObjectPrefixBytes))) {
        return;
    }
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
    ev.summary = "message " + d.from + " -> " + d.to + ": " + printable(ev.text);
    out.push_back(std::move(ev));
}

// A FILE_START / FILE_DATA payload. `trusted`: the reassembly is in step (it is a payload's first
// byte); else only a chunk of a transfer whose FILE_START was heard is taken.
bool MonitorTraffic::fileFrame(Direction& d, const Bytes& p, bool more, bool trusted) {
    if (!isFilePayload(p)) return false;
    if (p[0] == static_cast<uint8_t>(PayloadType::FILE_START)) return fileStart(d, p, trusted);
    // FILE_DATA: TYPE(1) OFFSET(4: transfer id << 24 | offset) DATA
    if (p.size() <= FileTransferController::FILE_DATA_OVERHEAD) return false;
    const uint32_t offset_field = be32(p, protocol::file_payload::data::kOffsetField);
    const uint8_t id = protocol::fileTransferIdOf(offset_field);
    auto it = d.files.find(id);
    if (!trusted && (it == d.files.end() || !it->second.started)) return false;
    FileRx& f = d.files[id];
    f.id = id;
    if (f.final) return true;  // a late copy of a finished transfer's chunk
    const uint32_t start = id != 0 ? protocol::fileTransferValueOf(offset_field) : offset_field;
    const auto len = static_cast<uint32_t>(p.size() - FileTransferController::FILE_DATA_OVERHEAD);
    const uint64_t end = uint64_t{start} + len;
    f.t_ms = now_ms_;
    if (end > protocol::kFileTransferMaxBytes) {
        // Past what a transfer addresses (24-bit offsets; an older sender's are 32-bit): no file
        // this monitor keeps.
        if (f.started) {
            endWith(f, FileState::Failed,
                    "past the " + bytesText(protocol::kFileTransferMaxBytes) + " a transfer can be");
        }
        return true;
    }
    if (!more) f.final_end = static_cast<uint32_t>(end);
    if (compressedOverrun(f)) return true;
    // Nothing past the file's size is the file's (the station drops it): sent as it is, the file
    // ends there; compressed, its stream is shorter still (the sender compresses only to shrink).
    uint32_t keep_end = static_cast<uint32_t>(end);
    if (f.started) keep_end = std::min(keep_end, f.size);
    if (!f.started) stageOnly(d, f);
    if (keep_end > start) {
        const uint32_t n = keep_end - start;
        if (!f.started) {
            // Ahead of its FILE_START: staged, as the station stages, within the station's bound
            // (past it the station NACKs and the sender sends them again).
            if (f.prestart_overflow) return true;
            if (size_t{f.received} + n > FileTransferController::MAX_PRESTART_STAGE_BYTES) {
                f.prestart_overflow = true;
                return true;
            }
        }
        f.received += keepBytes(f, start, p.data() + FileTransferController::FILE_DATA_OVERHEAD, n);
        boundHeldBytes(&f);
    }
    f.dirty = true;
    updateComplete(f);
    if (f.complete && !f.final) verify(f);
    return true;
}

// FILE_START: TYPE(1) FLAGS(1) SIZE(4: transfer id << 24 | size) CRC32(4) NAME.
bool MonitorTraffic::fileStart(Direction& d, const Bytes& p, bool trusted) {
    if (p.size() < FileTransferController::MIN_FILE_START_PAYLOAD) return false;
    const uint32_t size_field = be32(p, protocol::file_payload::start::kSizeField);
    const uint8_t id = protocol::fileTransferIdOf(size_field);
    std::string name(p.begin() + FileTransferController::FILE_START_FIXED_OVERHEAD, p.end());
    if (!trusted && (id == 0 || !plausibleFileName(name))) return false;
    const uint32_t size = id != 0 ? protocol::fileTransferValueOf(size_field) : size_field;
    const uint32_t crc = be32(p, protocol::file_payload::start::kCrc32);
    const bool compressed = (p[protocol::file_payload::start::kFlags] & protocol::FileFlags::COMPRESSED) != 0;
    FileRx& f = d.files[id];
    if (f.started && f.name == name && f.size == size && f.crc == crc && f.compressed == compressed) {
        return true;  // a resent FILE_START
    }
    // A new transfer. Its sender starts one only once its last one left the ARQ, delivered or given
    // up (FileTransferController::isBusy, the ARQ-idle completion gate), so any other transfer of
    // this direction still open is over: what the monitor heard of it is all there is.
    for (auto& [other_id, o] : d.files) {
        if (other_id != id && o.started && !o.final) {
            endWith(o, FileState::Incomplete, "its sender started its next file");
        }
    }
    if (f.started) {
        // The 8-bit transfer id came round to a new file: the old transfer is reported, then forgotten.
        if (!f.final) endWith(f, FileState::Incomplete, "its sender started its next file");
        if (f.dirty) d.retired.push_back(std::move(f));
        f = FileRx{};
    }
    f.id = id;
    f.started = true;
    f.name = std::move(name);
    f.size = size;
    f.crc = crc;
    f.compressed = compressed;
    f.prestart_overflow = false;
    f.t_ms = now_ms_;
    f.dirty = true;
    if (size > protocol::kFileTransferMaxBytes) {
        endWith(f, FileState::Failed,
                "past the " + bytesText(protocol::kFileTransferMaxBytes) + " a transfer can be");
        return true;
    }
    if (compressedOverrun(f)) return true;
    updateComplete(f);  // chunks staged before it (as the receiver drains its staging)
    if (f.complete) verify(f);
    return true;
}

// Blocks stay disjoint and never adjacent: [lo, lo + len) joins every block it overlaps or touches.
// The bytes already held win (heard first; a conforming sender's copies are identical). An in-order
// chunk extends its block in place (amortised), so a file costs its own size, not its square.
uint32_t MonitorTraffic::keepBytes(FileRx& f, uint32_t lo, const uint8_t* src, uint32_t len) {
    const uint32_t hi = lo + len;
    auto first = f.blocks.upper_bound(lo);
    if (first != f.blocks.begin()) {
        auto prev = std::prev(first);
        if (prev->first + prev->second.size() >= lo) first = prev;
    }
    auto last = first;
    while (last != f.blocks.end() && last->first <= hi) ++last;
    if (first == last) {
        Bytes b(src, src + len);
        held_bytes_ += b.capacity();
        f.blocks.emplace(lo, std::move(b));
        return len;
    }
    size_t capacity_before = 0;
    size_t held_in = 0;
    for (auto it = first; it != last; ++it) {
        capacity_before += it->second.capacity();
        held_in += it->second.size();
    }
    const uint32_t new_lo = std::min(lo, first->first);
    const auto back = std::prev(last);
    const uint32_t new_hi =
        std::max<uint32_t>(hi, back->first + static_cast<uint32_t>(back->second.size()));
    Bytes merged;
    auto rest = first;
    if (first->first <= lo) {
        merged = std::move(first->second);  // the block holding lo grows in place
        ++rest;
    }
    const uint32_t filled_to = new_lo + static_cast<uint32_t>(merged.size());
    merged.resize(new_hi - new_lo);
    if (hi > filled_to) {
        std::copy(src + (filled_to - lo), src + len, merged.begin() + (filled_to - new_lo));
    }
    for (auto it = rest; it != last; ++it) {
        std::copy(it->second.begin(), it->second.end(), merged.begin() + (it->first - new_lo));
    }
    f.blocks.erase(first, last);
    held_bytes_ = held_bytes_ - std::min(held_bytes_, capacity_before) + merged.capacity();
    f.blocks.emplace(new_lo, std::move(merged));
    return static_cast<uint32_t>((new_hi - new_lo) - held_in);
}

// A compressed transfer whose last chunk ends past the size it declared: its stream is not what the
// sender makes (it compresses only when that shrinks the file), and inflated it could only fail.
bool MonitorTraffic::compressedOverrun(FileRx& f) {
    if (!f.started || !f.compressed || f.final || f.final_end <= f.size) return false;
    endWith(f, FileState::Failed,
            "its compressed stream runs to " + std::to_string(f.final_end) + " bytes, past the " +
                std::to_string(f.size) + " it declared");
    return true;
}

// Chunks ahead of their FILE_START are staged for one transfer of a direction, as at the station
// (FileTransferController's rx_prestart_id_): the newest transfer wins, another one's staged bytes
// are dropped. With the one transfer FILE_START opened (a new one ends the last), a direction holds
// at most two transfers' bytes - the station's own bound.
void MonitorTraffic::stageOnly(Direction& d, FileRx& f) {
    for (auto& [id, o] : d.files) {
        (void)id;
        if (&o == &f || o.started || (o.blocks.empty() && o.received == 0)) continue;
        releaseBytes(o);
        o.received = 0;
        o.final_end = 0;
        o.prestart_overflow = false;
    }
}

// FileTransferController::checkAndFinalizeReceive's trigger: sent as it is, every byte of its size;
// compressed, every byte up to its last chunk's end (its compressed length is known only then). A
// file of size 0 sent as it is is complete at its FILE_START, as at the station.
void MonitorTraffic::updateComplete(FileRx& f) {
    if (!f.started || (f.compressed && f.final_end == 0)) {
        f.complete = false;
        return;
    }
    const uint32_t end = f.compressed ? f.final_end : f.size;
    f.complete = end == 0 || (!f.blocks.empty() && f.blocks.begin()->first == 0 &&
                              f.blocks.begin()->second.size() >= end);
}

// Gaps in what was heard below the transfer's end (its size, or a compressed transfer's last chunk's
// end once heard; before that, below the last byte heard: the tail is not known to be missing).
uint32_t MonitorTraffic::holesOf(const FileRx& f) {
    const uint32_t end = f.compressed ? f.final_end : (f.started ? f.size : 0);
    uint32_t holes = 0;
    uint32_t at = 0;
    for (const auto& [start, b] : f.blocks) {
        if (end > 0 && start >= end) break;
        if (start > at) ++holes;
        at = start + static_cast<uint32_t>(b.size());
    }
    if (end > 0 && at < end) ++holes;
    return holes;
}

// Every byte heard: the station's finalize - inflated (compressed), cut at its size (sent as it is),
// its CRC32 against the sender's.
void MonitorTraffic::verify(FileRx& f) {
    const uint32_t end = f.compressed ? f.final_end : f.size;
    Bytes wire;
    if (end > 0) {
        Bytes& block = f.blocks.begin()->second;
        held_bytes_ -= std::min(held_bytes_, block.capacity());
        wire = std::move(block);
        wire.resize(end);
    }
    releaseBytes(f);
    f.final = true;
    f.dirty = true;
    f.holes = 0;
    Bytes original;
    if (f.compressed) {
        // A decompression bomb never gets more than the file it claims to be (<= the 16 MiB a
        // transfer can be), as at the station.
        const size_t cap = f.size;
        std::optional<Bytes> inflated;
        if (cap > 0 && !wire.empty()) inflated = protocol::Compression::decompress(wire, cap);
        if (!inflated) {
            f.state = FileState::Failed;
            f.error = "its " + std::to_string(wire.size()) +
                      " compressed bytes do not inflate to the " + std::to_string(f.size) +
                      " bytes it declared";
            return;
        }
        original = std::move(*inflated);
    } else {
        original = std::move(wire);
    }
    if (original.size() != f.size) {
        f.state = FileState::Failed;
        f.error = std::to_string(original.size()) + " bytes, not the " + std::to_string(f.size) +
                  " it declared";
        return;
    }
    const uint32_t crc = protocol::fileCrc32(original);
    if (crc != f.crc) {
        f.state = FileState::Failed;
        f.error = "CRC32 " + hex32(crc) + " of " + std::to_string(original.size()) +
                  " bytes, the sender's " + hex32(f.crc);
        return;
    }
    f.state = FileState::Verified;
    f.verified = std::make_shared<const Bytes>(std::move(original));
}

void MonitorTraffic::endWith(FileRx& f, FileState state, const std::string& why) {
    f.holes = holesOf(f);
    // Over, and its length on the air never heard (compressed, its last chunk missed): what follows
    // the last byte heard is missing too - one more hole, of a length nobody heard.
    if (state == FileState::Incomplete && f.compressed && f.final_end == 0) ++f.holes;
    releaseBytes(f);
    f.final = true;
    f.state = state;
    f.error = why;
    f.dirty = true;
}

void MonitorTraffic::releaseBytes(FileRx& f) {
    for (const auto& [at, b] : f.blocks) {
        (void)at;
        held_bytes_ -= std::min(held_bytes_, b.capacity());
    }
    f.blocks.clear();
}

// Transfers in progress keep at most kMaxHeldFileBytes between them: the least recently heard other
// transfer goes first (it ends Incomplete; one never named is dropped and stages no more).
void MonitorTraffic::boundHeldBytes(const FileRx* keep) {
    while (held_bytes_ > max_held_bytes_) {
        FileRx* victim = nullptr;
        for (auto& [key, d] : dirs_) {
            (void)key;
            for (auto& [id, f] : d.files) {
                (void)id;
                if (&f != keep && !f.blocks.empty() &&
                    (victim == nullptr || f.t_ms < victim->t_ms)) {
                    victim = &f;
                }
            }
        }
        if (victim == nullptr) return;
        if (victim->started) {
            endWith(*victim, FileState::Incomplete,
                    "dropped: the monitor keeps at most " + bytesText(max_held_bytes_) +
                        " of files in progress");
        } else {
            releaseBytes(*victim);
            victim->prestart_overflow = true;
        }
    }
}

void MonitorTraffic::closeDirection(Direction& d, const std::string& why,
                                    std::vector<MonitorEvent>& out) {
    // File chunks held behind a frame never heard are heard bytes all the same (offset-addressed:
    // the station keeps them too, SelectiveRepeatARQ::discardRxStateForEpochAdoption).
    for (auto& [seq, slot] : d.slots) {
        (void)seq;
        if (slot.type == v2::FrameType::DATA) {
            fileFrame(d, slot.payload, (slot.flags & v2::Flags::MORE_FRAG) != 0, false);
        }
    }
    d.slots.clear();
    d.arrival.clear();
    for (auto& [id, f] : d.files) {
        (void)id;
        if (f.started && !f.final) {
            endWith(f, FileState::Incomplete, why);
        } else if (!f.started) {
            releaseBytes(f);  // never named: never shown
        }
    }
    progressOf(d, out);
}

std::vector<MonitorEvent> MonitorTraffic::flushProgress(int64_t t_ms) {
    std::vector<MonitorEvent> out;
    now_ms_ = std::max(now_ms_, t_ms);
    for (auto& [key, d] : dirs_) {
        (void)key;
        progressOf(d, out);
    }
    for (auto& p : pending_) out.push_back(std::move(p));
    pending_.clear();
    return out;
}

std::vector<MonitorEvent> MonitorTraffic::closeAll(int64_t t_ms, const std::string& why) {
    std::vector<MonitorEvent> out = flushProgress(t_ms);
    for (auto& [key, d] : dirs_) {
        (void)key;
        closeDirection(d, why, out);
    }
    dirs_.clear();
    held_bytes_ = 0;
    return out;
}

MonitorEvent MonitorTraffic::fileEvent(const Direction& d, FileRx& f) const {
    MonitorEvent ev = derived(d, MonitorEvent::Kind::FileProgress);
    ev.file_name = f.name;
    ev.file_size = f.size;
    ev.file_received = f.received;
    ev.file_compressed = f.compressed;
    ev.file_wire_size = f.compressed ? f.final_end : f.size;
    ev.file_complete = f.complete;
    ev.file_state = f.state;
    ev.file_id = f.id;
    ev.file_holes = f.final ? f.holes : holesOf(f);
    ev.file_error = f.error;
    ev.file_data = std::move(f.verified);  // the file leaves with its one report
    const std::string head = "file " + printable(f.name) + " " + d.from + " -> " + d.to + ": ";
    const std::string of =
        ev.file_wire_size > 0 ? " of " + std::to_string(ev.file_wire_size) : std::string();
    const std::string holes =
        std::to_string(ev.file_holes) + (ev.file_holes == 1 ? " hole" : " holes");
    switch (f.state) {
        case FileState::Receiving:
            ev.summary = head + std::to_string(f.received) + of + " bytes heard" +
                         (f.compressed ? " (compressed)" : "") +
                         (ev.file_holes > 0 ? ", " + holes : std::string());
            break;
        case FileState::Verified:
            ev.summary = head + "complete, CRC OK, " + std::to_string(f.size) + " bytes" +
                         (f.compressed
                              ? " (" + std::to_string(f.final_end) + " on the air, compressed)"
                              : std::string());
            break;
        case FileState::Failed:
            ev.summary = head + "complete, CRC FAIL: " + f.error;
            break;
        case FileState::Incomplete:
            ev.summary = head + "incomplete, " + std::to_string(f.received) + of +
                         " bytes heard, " + holes + ": " + f.error;
            break;
    }
    return ev;
}

void MonitorTraffic::progressOf(Direction& d, std::vector<MonitorEvent>& out) {
    for (FileRx& f : d.retired) {
        if (f.dirty && f.started) out.push_back(fileEvent(d, f));
    }
    d.retired.clear();
    for (auto& [id, f] : d.files) {
        (void)id;
        if (!f.dirty || !f.started) continue;  // a transfer is shown once FILE_START names it
        f.dirty = false;
        out.push_back(fileEvent(d, f));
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
