// Monitor mode, passive reassembly (src/gui/modem/monitor_traffic.hpp): what a heard session
// carried, rebuilt from the DATA frames a monitor decodes - resends, losses and arrival order
// included - with the protocol's own rules (SelectiveRepeatARQ delivery order, the move-epoch
// anchor, Connection::handleDataPayload's objects, FileTransferController's offsets).
//
//  1. A text message from out-of-order and duplicated fragments: shown once, whole.
//  2. The sender's idempotent resend of a delivered object (same object id): not shown twice.
//  3. A fragment missed for good (proven by a frame a window ahead): its message is never shown
//     with a hole; the messages after it are.
//  4. Joining mid-session: out of step until an object boundary, then in step.
//  5. A move-epoch change in the middle of a message: OBJECT_RESUME completes it.
//  6. A file: name and progress from FILE_START / FILE_DATA, duplicates not counted twice.
//  7. A binary block (BINARY_OBJECT): its size only.
//  8. MonitorRunner (the monitor's thread): pushAudio never waits for the monitor - an overflow
//     past the 20 s ring is dropped and counted - and a stop is asked, never joined.
//  9. UTC (monitor_utc.hpp): HH:MM:SSZ, truncated (never rounded into the next second or day), the
//     date of a saved log incl. a leap day, and the audio-to-UTC mapping MonitorRunner stamps with.
// 10. Copy quality (MonitorCopyTally): frames copied in both directions; missed = DATA sequence
//     numbers proven sent and not decoded - a gap closed by a resend, a gap final a window behind,
//     a retired seq heard again, the 16-bit wrap, a move era's own numbering, the other direction;
//     the end stamped with the frame that ended the session; another pair's frames not counted.
// 11. Save log (MonitorLogFile): the file is written on a thread of its own - start() returns at
//     once, one save at a time, the result taken once - and holds the text.
// 12. Joining mid-QSO: a direction heard under placeholder addresses, then identified - its
//     reassembly moves to the stations (the object it was first heard in stays out of step, the
//     next one is shown under the stations' names).

#include "gui/modem/monitor_runner.hpp"
#include "gui/modem/monitor_traffic.hpp"
#include "gui/modem/monitor_utc.hpp"
#include "gui/widgets/monitor_log_file.hpp"
#include "protocol/file_transfer.hpp"
#include "protocol/frame_v2.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <thread>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
using protocol::PayloadType;

namespace {

int failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

const std::string kA = "ALPHA";
const std::string kB = "BRAVO";

struct Frame {
    uint16_t seq = 0;
    Bytes payload;
    uint8_t flags = 0;  // MORE_FRAG, EPOCH_REBASE, epoch bits
    v2::FrameType type = v2::FrameType::DATA;
};

MonitorEvent heard(const Frame& f, const std::string& src = kA, const std::string& dst = kB,
                   int64_t t_ms = 0) {
    auto df = v2::DataFrame::makeData(src, dst, f.seq, f.payload);
    df.type = f.type;
    df.flags = static_cast<uint8_t>(df.flags | f.flags);
    MonitorEvent ev;
    ev.kind = MonitorEvent::Kind::Frame;
    ev.t_ms = t_ms;
    ev.has_frame_type = true;
    ev.frame_type = f.type;
    ev.seq = f.seq;
    ev.from_hash = v2::hashCallsign(src);
    ev.to_hash = v2::hashCallsign(dst);
    ev.from = src;
    ev.to = dst;
    ev.frame = df.serialize();
    return ev;
}

MonitorEvent sessionStart(const std::string& src = kA, const std::string& dst = kB) {
    MonitorEvent ev;
    ev.kind = MonitorEvent::Kind::SessionStart;
    ev.from_hash = v2::hashCallsign(src);
    ev.to_hash = v2::hashCallsign(dst);
    ev.from = src;
    ev.to = dst;
    return ev;
}

Bytes bytes(const std::string& s) { return Bytes(s.begin(), s.end()); }

Bytes textObject(uint8_t id, const std::string& text) {
    Bytes b{static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT), id};
    b.insert(b.end(), text.begin(), text.end());
    return b;
}

// An object cut into fragments of `size` bytes: MORE_FRAG on all but the last.
std::vector<Frame> fragments(const Bytes& object, size_t size, uint16_t first_seq, uint8_t epoch_flags) {
    std::vector<Frame> out;
    for (size_t at = 0; at < object.size(); at += size) {
        Frame f;
        f.seq = static_cast<uint16_t>(first_seq + out.size());
        f.payload.assign(object.begin() + static_cast<std::ptrdiff_t>(at),
                         object.begin() + static_cast<std::ptrdiff_t>(std::min(object.size(), at + size)));
        f.flags = epoch_flags;
        if (at + size < object.size()) f.flags = static_cast<uint8_t>(f.flags | v2::Flags::MORE_FRAG);
        out.push_back(std::move(f));
    }
    return out;
}

struct Collected {
    std::vector<std::string> messages;
    std::vector<MonitorEvent> files;
    std::vector<MonitorEvent> binaries;
};

void feed(MonitorTraffic& t, const MonitorEvent& ev, Collected& c) {
    for (const auto& out : t.onEvent(ev)) {
        if (out.kind == MonitorEvent::Kind::Message) c.messages.push_back(out.text);
        if (out.kind == MonitorEvent::Kind::Binary) c.binaries.push_back(out);
    }
    for (const auto& out : t.flushProgress(ev.t_ms)) {
        if (out.kind == MonitorEvent::Kind::FileProgress) c.files.push_back(out);
    }
}

void testOutOfOrderDuplicates() {
    MonitorTraffic t;
    Collected c;
    feed(t, sessionStart(), c);
    const std::string text = "The quick brown fox jumps over the lazy dog, twice over.";
    auto frags = fragments(textObject(1, text), 20, 0, 0);
    frags[0].flags = static_cast<uint8_t>(frags[0].flags | v2::Flags::EPOCH_REBASE);  // seq 0 at the window base
    check(frags.size() == 3, "the message is three fragments");
    // Arrival: last first, duplicates of every fragment (ARQ resends), the middle one last.
    for (int i : {2, 0, 2, 0, 1, 1, 2, 0}) feed(t, heard(frags[static_cast<size_t>(i)]), c);
    check(c.messages.size() == 1, "out-of-order + duplicated fragments: one message");
    check(!c.messages.empty() && c.messages[0] == text, "the message is whole and in order");

    // The sender re-sends the same object (same id) after a re-grid: no second message.
    auto again = fragments(textObject(1, text), 30, 3, 0);
    for (const auto& f : again) feed(t, heard(f), c);
    check(c.messages.size() == 1, "an object id already delivered is not shown again");

    // The reply in the other direction is its own stream.
    Collected back;
    Frame reply;
    reply.seq = 0;
    reply.flags = v2::Flags::EPOCH_REBASE;
    reply.payload = textObject(1, "roger");
    feed(t, heard(reply, kB, kA), back);
    check(back.messages.size() == 1 && back.messages[0] == "roger",
          "the other direction delivers its own message (same object id, other stream)");
}

void testHoleNeverShown() {
    MonitorTraffic t;
    Collected c;
    feed(t, sessionStart(), c);
    Frame first;
    first.seq = 0;
    first.flags = v2::Flags::EPOCH_REBASE;
    first.payload = textObject(1, "first");
    feed(t, heard(first), c);
    // Message 2 spans seqs 1-3; seq 2 is never heard.
    auto lost = fragments(textObject(2, "this one loses its middle fragment"), 12, 1, 0);
    check(lost.size() == 3, "message 2 is three fragments");
    feed(t, heard(lost[0]), c);
    feed(t, heard(lost[2]), c);
    // Then single-frame messages at seqs 4..18; seq 18 proves seq 2 retired (18 - 16 = 2).
    for (uint16_t s = 4; s <= 18; ++s) {
        Frame f;
        f.seq = s;
        f.payload = textObject(static_cast<uint8_t>(s), "m" + std::to_string(s));
        feed(t, heard(f), c);
    }
    bool hole_shown = false;
    for (const auto& m : c.messages) hole_shown = hole_shown || m.find("loses") != std::string::npos;
    check(!hole_shown, "a message with a fragment missed for good is never shown");
    const bool all_after =
        c.messages.size() == 16 && c.messages.front() == "first" && c.messages[1] == "m4" &&
        c.messages.back() == "m18";
    check(all_after, "the messages around the hole are shown, in order (" +
                         std::to_string(c.messages.size()) + " shown)");
}

void testJoinMidSession() {
    MonitorTraffic t;
    Collected c;
    // No session start heard: the first frames are a message's continuation.
    Frame cont;
    cont.seq = 7;
    cont.payload = bytes("tail of a message the monitor joined late");
    cont.flags = v2::Flags::MORE_FRAG;
    Frame end;
    end.seq = 8;
    end.payload = bytes(" - its end");
    feed(t, heard(cont), c);
    feed(t, heard(end), c);
    Frame next;
    next.seq = 9;
    next.flags = v2::Flags::EPOCH_REBASE;  // the next window's base
    next.payload = textObject(4, "the next message");
    feed(t, heard(next), c);
    check(c.messages.size() == 1 && c.messages[0] == "the next message",
          "joined mid-session: the cut message is not shown, the next one is");
}

// Joining mid-QSO (INV-MONITOR-SEED-001): a direction first heard under placeholder addresses
// (its CRC seed known, its stations not) and then identified. Its reassembly moves to the
// stations (sequence point, object boundary) and the session's joined start keeps it (nothing known
// to start over): the message heard from its middle stays out of step, the next one is shown.
void testIdentifiedPlaceholders() {
    MonitorTraffic t;
    Collected c;
    const std::string text = "a message heard first under placeholders, finished after";
    auto frags = fragments(textObject(3, text), 24, 0, 0);
    frags[0].flags = static_cast<uint8_t>(frags[0].flags | v2::Flags::EPOCH_REBASE);
    check(frags.size() == 3, "three fragments");
    // Placeholder addresses: 24-bit values the monitor drew, "?1" / "?2".
    const uint32_t p1 = 0x5A5A5A, p2 = 0x3C3C3C;
    auto placeholder = [&](const Frame& f) {
        MonitorEvent ev = heard(f);
        auto df = v2::DataFrame::deserialize(ev.frame);
        df->src_hash = p1;
        df->dst_hash = p2;
        ev.frame = df->serialize();
        ev.from_hash = p1;
        ev.to_hash = p2;
        ev.from = "?1";
        ev.to = "?2";
        return ev;
    };
    feed(t, placeholder(frags[0]), c);
    feed(t, placeholder(frags[1]), c);
    MonitorEvent id;
    id.kind = MonitorEvent::Kind::Identified;
    id.alias_from_hash = p1;
    id.alias_to_hash = p2;
    id.alias_from = "?1";
    id.alias_to = "?2";
    id.from_hash = v2::hashCallsign(kA);
    id.to_hash = v2::hashCallsign(kB);
    id.from = kA;
    id.to = kB;
    feed(t, id, c);
    MonitorEvent start = sessionStart();
    start.joined = true;
    feed(t, start, c);
    feed(t, heard(frags[2]), c);
    // Heard from mid-QSO, the direction is out of step until an object boundary (step 4's rule):
    // its first frame may have been an object's middle, so that object is not shown.
    check(c.messages.empty(), "joined mid-QSO: the object the direction was first heard in is not shown");
    // The direction's state moved to the stations' key: the frame after the boundary (seq 3, no
    // EPOCH_REBASE) is delivered in step there. A direction started afresh under the stations' key
    // would hold it for an anchor and show nothing.
    Collected after;
    Frame next;
    next.seq = 3;
    next.payload = textObject(4, "and the next one");
    feed(t, heard(next), after);
    check(after.messages.size() == 1 && after.messages[0] == "and the next one",
          "the direction keeps going under the stations' addresses");
}

void testObjectResume() {
    MonitorTraffic t;
    Collected c;
    feed(t, sessionStart(), c);
    // "Hello " then a rate change: the sender rewinds, bumps the move epoch and resumes the
    // object from byte 8 (2-byte prefix + "Hello ") with OBJECT_RESUME at the new era's base.
    Frame head;
    head.seq = 0;
    head.flags = v2::Flags::EPOCH_REBASE | v2::Flags::MORE_FRAG;
    head.payload = textObject(9, "Hello ");
    feed(t, heard(head), c);
    Frame resume;
    resume.seq = 1;
    resume.flags = static_cast<uint8_t>(v2::Flags::EPOCH_REBASE | v2::epochToFlags(1));
    resume.payload = {static_cast<uint8_t>(PayloadType::OBJECT_RESUME),
                      static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT), 9, 0, 0, 8};
    const std::string rest = "world";
    resume.payload.insert(resume.payload.end(), rest.begin(), rest.end());
    feed(t, heard(resume), c);
    check(c.messages.size() == 1 && c.messages[0] == "Hello world",
          "a message a move-epoch change interrupted completes through OBJECT_RESUME");
}

void testFileProgress() {
    MonitorTraffic t;
    Collected c;
    feed(t, sessionStart(), c);
    const std::string name = "log.txt";
    const std::string content = "0123456789";
    const uint8_t id = 1;
    Frame start;
    start.seq = 0;
    start.flags = v2::Flags::EPOCH_REBASE;
    const uint32_t size_field =
        (static_cast<uint32_t>(id) << 24) | static_cast<uint32_t>(content.size());
    start.payload = {static_cast<uint8_t>(PayloadType::FILE_START), 0,
                     static_cast<uint8_t>(size_field >> 24), static_cast<uint8_t>(size_field >> 16),
                     static_cast<uint8_t>(size_field >> 8), static_cast<uint8_t>(size_field),
                     0, 0, 0, 0};
    start.payload.insert(start.payload.end(), name.begin(), name.end());
    auto chunk = [&](uint16_t seq, uint32_t offset, size_t len, bool more) {
        Frame f;
        f.seq = seq;
        const uint32_t field = (static_cast<uint32_t>(id) << 24) | offset;
        f.payload = {static_cast<uint8_t>(PayloadType::FILE_DATA), static_cast<uint8_t>(field >> 24),
                     static_cast<uint8_t>(field >> 16), static_cast<uint8_t>(field >> 8),
                     static_cast<uint8_t>(field)};
        f.payload.insert(f.payload.end(), content.begin() + offset, content.begin() + offset + len);
        if (more) f.flags = v2::Flags::MORE_FRAG;
        return f;
    };
    feed(t, heard(start), c);
    feed(t, heard(chunk(1, 0, 6, true)), c);
    feed(t, heard(chunk(1, 0, 6, true)), c);  // a resend
    check(!c.files.empty() && c.files.back().file_name == name &&
              c.files.back().file_received == 6 && !c.files.back().file_complete,
          "file named, 6 of 10 bytes heard (a resend not counted twice)");
    feed(t, heard(chunk(2, 6, 4, false)), c);
    check(!c.files.empty() && c.files.back().file_received == 10 && c.files.back().file_complete &&
              c.files.back().file_size == 10,
          "file complete at 10 of 10 bytes");
    check(c.messages.empty(), "file chunks are never shown as messages");
}

void testBinaryObject() {
    MonitorTraffic t;
    Collected c;
    feed(t, sessionStart(), c);
    Bytes object{static_cast<uint8_t>(PayloadType::BINARY_OBJECT), 3};
    for (int i = 0; i < 300; ++i) object.push_back(static_cast<uint8_t>(i));
    auto frags = fragments(object, 128, 0, 0);
    frags[0].flags = static_cast<uint8_t>(frags[0].flags | v2::Flags::EPOCH_REBASE);
    for (auto& f : frags) f.type = v2::FrameType::DATA_CONT;
    frags.front().type = v2::FrameType::DATA_START;
    frags.back().type = v2::FrameType::DATA_END;
    for (const auto& f : frags) feed(t, heard(f), c);
    check(c.binaries.size() == 1 && c.binaries[0].payload_bytes == 300 && c.messages.empty(),
          "a binary block: its size, never its bytes as text");
}

void testRunner() {
    MonitorRunner runner;
    // 30 s of audio in one call on an empty ring: the ring takes its 20 s, the other 10 s are
    // dropped and counted - the call copies, it never waits for the monitor to decode.
    const size_t ring = MonitorRunner::kAudioQueueSamples;
    std::vector<float> audio(ring + ring / 2, 0.0f);
    runner.pushAudio(audio);
    check(runner.droppedSamples() == ring / 2,
          "overflow past the ring dropped and counted (" + std::to_string(runner.droppedSamples()) +
              " of " + std::to_string(ring / 2) + ")");
    // The monitor's thread works through the backlog at its own pace.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (runner.audioMs() < 1000 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    check(runner.audioMs() >= 1000, "the monitor's thread decodes the pushed audio");
    // A stop is asked (returns at once) and the thread ends within a block's work.
    runner.requestStop();
    const auto stop_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (!runner.finished() && std::chrono::steady_clock::now() < stop_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    check(runner.finished(), "the monitor's thread ends after requestStop");
    check(runner.audioMs() < static_cast<int64_t>(ring * 1000 / MonitorRunner::kSampleRate),
          "it stopped before the backlog's end (" + std::to_string(runner.audioMs()) + " ms)");
    MonitorEvent ev;
    size_t events = 0;
    while (runner.popEvent(ev)) ++events;
    check(events == 0, "silence decodes to no event");
}

void testUtc() {
    check(utcClock(1765136031250) == "19:33:51Z", "HH:MM:SSZ (" + utcClock(1765136031250) + ")");
    check(utcClock(1765151999999) == "23:59:59Z", "23:59:59.999 stays 23:59:59 (truncated)");
    check(utcDateTime(1765136031250) == "2025-12-07 19:33:51Z",
          "a saved log's date and time (" + utcDateTime(1765136031250) + ")");
    check(utcDateTime(951782400000) == "2000-02-29 00:00:00Z", "a leap day");
    check(utcDateTime(0) == "1970-01-01 00:00:00Z", "the epoch");
    check(utcFileStamp(1765136031250) == "20251207_193351Z", "a file name's stamp");
    check(utcClock(-1) == "-" && utcDateTime(-1) == "-", "an event never stamped: -");
    // An event 2 s of audio before the end of what the monitor has read, with 0.5 s more audio
    // queued behind it: heard 2.5 s before the newest sample arrived.
    check(utcOfAudioMs(8000, 10000, 500, 1765136031250) == 1765136031250 - 2500,
          "audio time -> UTC: backlog and the event's age behind the block subtracted");
    const int64_t now = utcNowMs();
    check(now > 1765065600000 && utcClock(now).size() == 9, "the clock reads UTC now");
}

MonitorEvent control(v2::FrameType type, const std::string& src, const std::string& dst,
                     int64_t t_ms, uint16_t seq = 0) {
    MonitorEvent ev;
    ev.kind = MonitorEvent::Kind::Frame;
    ev.t_ms = t_ms;
    ev.has_frame_type = true;
    ev.frame_type = type;
    ev.seq = seq;
    ev.from_hash = v2::hashCallsign(src);
    ev.to_hash = v2::hashCallsign(dst);
    ev.from = src;
    ev.to = dst;
    return ev;
}

MonitorEvent data(MonitorCopyTally& t, uint16_t seq, const std::string& src, const std::string& dst,
                  int64_t t_ms, uint8_t flags = 0) {
    Frame f;
    f.seq = seq;
    f.payload = bytes("x");
    f.flags = flags;
    MonitorEvent ev = heard(f, src, dst, t_ms);
    t.onEvent(ev);
    return ev;
}

void testCopyTally() {
    MonitorCopyTally t;
    MonitorEvent start = sessionStart();
    start.t_ms = 1000;
    t.onEvent(start);
    MonitorEvent e = control(v2::FrameType::CONNECT_ACK, kB, kA, 1500);
    t.onEvent(e);
    check(e.has_copy && e.copy_frames == 1 && e.copy_missed == 0 && e.session_ms == 500,
          "a control frame of the session is copied (frames " + std::to_string(e.copy_frames) + ")");

    for (uint16_t seq : {0, 1, 3, 4}) e = data(t, seq, kA, kB, 2000 + seq);
    check(e.copy_frames == 5 && e.copy_missed == 1,
          "ALPHA seqs 0 1 3 4: seq 2 proven sent and missed (missed " + std::to_string(e.copy_missed) + ")");
    e = data(t, 2, kA, kB, 2100);
    check(e.copy_frames == 6 && e.copy_missed == 0, "its resend copied: no longer missed");
    e = data(t, 0, kB, kA, 2200);
    e = data(t, 2, kB, kA, 2300);
    check(e.copy_missed == 1, "the other direction's gap counts too (BRAVO seq 1)");

    // ALPHA's seq 5 never heard; seqs 6..21 are: 16 (kMaxWindow) past it, it is final. A frame
    // numbered 5 heard now is not this era's (the sender retired 5) and changes nothing.
    for (uint16_t seq = 6; seq <= 21; ++seq) e = data(t, seq, kA, kB, 3000 + seq);
    check(e.copy_missed == 2, "a gap a window behind the newest seq is final (missed " +
                                  std::to_string(e.copy_missed) + ")");
    const uint32_t frames_before = e.copy_frames;
    e = data(t, 5, kA, kB, 3100);
    check(e.copy_missed == 2 && e.copy_frames == frames_before + 1,
          "a retired seq heard again: a frame copied, the gap stays missed");

    // A move era (epoch 1, its base stamped EPOCH_REBASE) re-uses ALPHA's numbers from 10: its gaps
    // are its own; the old era's stay missed.
    const auto era1 = static_cast<uint8_t>(v2::epochToFlags(1));
    e = data(t, 10, kA, kB, 4000, static_cast<uint8_t>(era1 | v2::Flags::EPOCH_REBASE));
    e = data(t, 12, kA, kB, 4001, era1);
    check(e.copy_missed == 3, "a new move era: seq 11 missed in it (missed " +
                                  std::to_string(e.copy_missed) + ")");
    e = data(t, 11, kA, kB, 4002, era1);
    check(e.copy_missed == 2, "the era's resend fills it");

    // Frames of another pair are no session's.
    MonitorEvent other = data(t, 0, "CHARLIE", "DELTA", 4100);
    check(!other.has_copy, "another pair's frame: not this session's copy");

    // The end: MonitorStation reports it before the frame that ended it (the DISCONNECT's ACK).
    MonitorEvent end;
    end.kind = MonitorEvent::Kind::SessionEnd;
    end.t_ms = 30000;
    end.from_hash = v2::hashCallsign(kA);
    end.to_hash = v2::hashCallsign(kB);
    std::vector<MonitorEvent> batch;
    t.onEvent(end);
    batch.push_back(end);
    MonitorEvent ack = control(v2::FrameType::ACK, kB, kA, 30000, v2::DISCONNECT_SEQ);
    t.onEvent(ack);
    batch.push_back(ack);
    t.closeEnded(batch);
    check(batch[0].has_copy && batch[0].copy_frames == ack.copy_frames &&
              batch[0].copy_frames == frames_before + 5 && batch[0].copy_missed == 2 &&
              batch[0].session_ms == 29000,
          "the end carries every frame incl. the one that ended it (frames " +
              std::to_string(batch[0].copy_frames) + ", missed " + std::to_string(batch[0].copy_missed) +
              ", " + std::to_string(batch[0].session_ms) + " ms)");
    check(t.sessions() == 0, "an ended session is forgotten");
    MonitorEvent late = control(v2::FrameType::ACK, kB, kA, 31000);
    t.onEvent(late);
    check(!late.has_copy, "a frame after the end belongs to no session");

    // The 16-bit wrap: 65534, 65535, 1 - seq 0 missed.
    MonitorCopyTally w;
    MonitorEvent s2 = sessionStart();
    w.onEvent(s2);
    data(w, 65534, kA, kB, 100);
    data(w, 65535, kA, kB, 101);
    e = data(w, 1, kA, kB, 102);
    check(e.copy_missed == 1, "across the 16-bit wrap: seq 0 missed (missed " +
                                  std::to_string(e.copy_missed) + ")");
}

void testLogFile() {
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / ("ultra_monitor_log_test_" + std::to_string(utcNowMs()));
    MonitorLogFile file;
    std::string text;
    for (int i = 0; i < 20000; ++i) text += "  2025-12-07 19:33:51Z ALPHA BRAVO DATA line " + std::to_string(i) + "\n";
    const auto t0 = std::chrono::steady_clock::now();
    const bool started = file.start(dir.string(), "log.txt", text);
    const auto start_us = std::chrono::duration_cast<std::chrono::microseconds>(
                              std::chrono::steady_clock::now() - t0).count();
    check(started, "a save starts");
    check(!file.start(dir.string(), "other.txt", "x") || !file.busy(),
          "one save at a time (a second start while the first runs is refused)");
    std::optional<MonitorLogFile::Result> r;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (!(r = file.poll()) && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    check(r && r->ok, "the save finishes (" + (r ? r->path + " " + r->error : std::string("no result")) + ")");
    check(!file.poll(), "its result is taken once");
    std::ifstream in(dir / "log.txt", std::ios::binary);
    const std::string back((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    check(back == text, "the file holds the text (" + std::to_string(back.size()) + " of " +
                            std::to_string(text.size()) + " bytes)");
    std::printf("       start() returned in %lld us for %zu bytes\n", static_cast<long long>(start_us),
                text.size());
    std::error_code ec;
    fs::remove_all(dir, ec);
}

}  // namespace

int main() {
    testOutOfOrderDuplicates();
    testHoleNeverShown();
    testJoinMidSession();
    testIdentifiedPlaceholders();
    testObjectResume();
    testFileProgress();
    testBinaryObject();
    testRunner();
    testUtc();
    testCopyTally();
    testLogFile();
    std::printf("\n%s: %d failure(s)\n", failures == 0 ? "PASS" : "FAIL", failures);
    return failures == 0 ? 0 : 1;
}
