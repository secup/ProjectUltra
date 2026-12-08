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
//     reassembly moves to the stations (the text object it was first heard at the start of is
//     shown whole, the next one too, under the stations' names).
// 12b. A text object started out of step (INV-MONITOR-TEXT-001): a joined direction's first message
//     (one frame, several) is shown; first heard in its middle, or a 0x04-led middle fragment whose
//     rest is not text (control bytes, a binary block's bytes), is not; the documented residual (an
//     EOT at a fragment boundary followed by clean text shows the tail); an id already delivered is
//     not shown again; a skipped seq or a move-epoch change inside it drops it; id 0 starts nothing.
// 13. Interception (INV-MONITOR-INTERCEPT-001): a file heard whole (out of order, a resend) is
//     verified by the sender's CRC32 and carried once with its exact bytes; a compressed file is
//     inflated to its declared size; a wrong CRC32 or a corrupted stream is CRC FAIL with no file; a
//     stream inflating past its declared size (a decompression bomb) fails without inflating past
//     it; a chunk past 16 MiB fails its transfer; a chunk missed for good leaves the file
//     incomplete at the session's end (bytes heard, holes; chunks held behind the miss counted),
//     and the sender's next FILE_START ends its last transfer the same way; the held-bytes bound
//     drops the least recently heard other transfer; an empty file is complete at FILE_START.
// 14. Intercepted file names (monitor_files.hpp): hostile names off the air (../../etc/passwd,
//     C:\x, con.txt, a NUL, 300 characters, empty, leading dots, control characters, non-ASCII)
//     become one safe basename; the stamp-and-stations prefix; a write never overwrites (a suffix)
//     and refuses a path; MonitorFileSaver writes on its own thread; the text test (strict UTF-8, no
//     control characters) and the preview.

#include "gui/modem/monitor_files.hpp"
#include "gui/modem/monitor_runner.hpp"
#include "gui/modem/monitor_traffic.hpp"
#include "protocol/off_air_file.hpp"
#include "gui/modem/monitor_utc.hpp"
#include "gui/widgets/monitor_log_file.hpp"
#include "protocol/compression.hpp"
#include "protocol/file_transfer.hpp"
#include "protocol/frame_v2.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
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
// stations (sequence point, object boundary, a provisional text object) and the session's joined
// start keeps it (nothing known to start over): the message first heard at its first fragment is
// shown whole (INV-MONITOR-TEXT-001), and the next one.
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
    // Heard from mid-QSO, the direction is out of step (step 4's rule), but its first frame read as
    // a text object's start: taken provisionally, and the whole object passed the text test
    // (INV-MONITOR-TEXT-001). Its reassembly moved with the direction: shown whole, under the
    // stations' names.
    check(c.messages.size() == 1 && c.messages[0] == text,
          "joined mid-QSO at a text object's first fragment: shown whole after the move");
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

// A text object started out of step (INV-MONITOR-TEXT-001): a direction heard without its session
// start shows its first message when its first frame reads {TEXT_MESSAGE_OBJECT, id}, and only if
// the whole object is text a chat / TNC line can hold; anything cut short or failing is never shown.
void testProvisionalText() {
    // Joined mid-QSO: a single-frame reply (the window's base) first heard - shown.
    {
        MonitorTraffic t;
        Collected c;
        MonitorEvent start = sessionStart();
        start.joined = true;
        feed(t, start, c);
        Frame reply;
        reply.seq = 40;
        reply.flags = v2::Flags::EPOCH_REBASE;
        reply.payload = textObject(7, "roger ALPHA, the late monitor should read this");
        feed(t, heard(reply, kB, kA), c);
        check(c.messages.size() == 1 && c.messages[0] == "roger ALPHA, the late monitor should read this",
              "provisional: a joined direction's single-frame first message is shown");
    }
    // A multi-fragment message whose first fragment is the first frame heard - shown whole, once.
    {
        MonitorTraffic t;
        Collected c;
        const std::string text = "line one\r\nline two\twith a tab, and UTF-8: caf\xC3\xA9 \xE2\x82\xAC";
        auto frags = fragments(textObject(3, text), 16, 100, 0);
        frags[0].flags = static_cast<uint8_t>(frags[0].flags | v2::Flags::EPOCH_REBASE);
        check(frags.size() >= 3, "provisional: the message is several fragments");
        for (const auto& f : frags) feed(t, heard(f), c);
        for (const auto& f : frags) feed(t, heard(f), c);  // ARQ resends: delivered already
        check(c.messages.size() == 1 && c.messages[0] == text,
              "provisional: a message first heard at its first fragment is shown whole, once");
    }
    // First heard: the MIDDLE of a message (content bytes) - not shown; the next one is.
    {
        MonitorTraffic t;
        Collected c;
        auto frags = fragments(textObject(4, "the start of this one was never heard here"), 14, 10, 0);
        check(frags.size() >= 3, "provisional: three fragments or more");
        frags[1].flags = static_cast<uint8_t>(frags[1].flags | v2::Flags::EPOCH_REBASE);
        for (size_t i = 1; i < frags.size(); ++i) feed(t, heard(frags[i]), c);
        Frame next;
        next.seq = static_cast<uint16_t>(10 + frags.size());
        next.payload = textObject(5, "the next message");
        feed(t, heard(next), c);
        check(c.messages.size() == 1 && c.messages[0] == "the next message",
              "provisional: a message first heard in its middle is not shown, the next one is");
    }
    // A middle fragment that happens to start with 0x04: the sender's text holds an EOT, and what
    // follows fails the text test (an ESC sequence) - not shown; the next one is.
    {
        MonitorTraffic t;
        Collected c;
        const std::string head = "abcdefghijklmn";  // 14 bytes: with the prefix, one 16-byte fragment
        const std::string text = head + std::string("\x04\x05\x1B[2Jcleared the screen?");
        auto frags = fragments(textObject(6, text), 16, 200, 0);
        check(frags.size() >= 2 && frags[1].payload[0] == 0x04 && frags[1].payload[1] == 0x05,
              "provisional: the second fragment reads {0x04, 0x05, ...}");
        frags[1].flags = static_cast<uint8_t>(frags[1].flags | v2::Flags::EPOCH_REBASE);
        for (size_t i = 1; i < frags.size(); ++i) feed(t, heard(frags[i]), c);
        Frame next;
        next.seq = static_cast<uint16_t>(200 + frags.size());
        next.payload = textObject(7, "after the binary-looking one");
        feed(t, heard(next), c);
        check(c.messages.size() == 1 && c.messages[0] == "after the binary-looking one",
              "provisional: a 0x04-led middle fragment followed by control bytes is not shown");
        // The same with a binary block's random bytes (BINARY_OBJECT in DATA frames): 0x04 at a
        // fragment start, then bytes that are not UTF-8.
        MonitorTraffic t2;
        Collected c2;
        Bytes block{static_cast<uint8_t>(PayloadType::BINARY_OBJECT), 9};
        for (int i = 0; i < 14; ++i) block.push_back(static_cast<uint8_t>(0x30 + i));
        block.push_back(0x04);
        block.push_back(0x11);
        for (int i = 0; i < 40; ++i) block.push_back(static_cast<uint8_t>((i * 97 + 0x81) & 0xFF));
        auto bfrags = fragments(block, 16, 300, 0);
        bfrags[1].flags = static_cast<uint8_t>(bfrags[1].flags | v2::Flags::EPOCH_REBASE);
        for (size_t i = 1; i < bfrags.size(); ++i) feed(t2, heard(bfrags[i]), c2);
        check(c2.messages.empty() && c2.binaries.empty(),
              "provisional: a binary block's 0x04-led middle fragment shows nothing");
    }
    // The residual case, documented: the sender's own text holds 0x04 exactly at a fragment boundary
    // and the rest is clean text. The fragment reads as a text object's start ({0x04, 'Z'}) and its
    // tail passes the test: shown as a message - that tail, without the text's head. Only a sender
    // whose text carries an EOT control there can cause it.
    {
        MonitorTraffic t;
        Collected c;
        const std::string text = std::string("abcdefghijklmn") + "\x04" + "Zthe tail is clean text";
        auto frags = fragments(textObject(8, text), 16, 400, 0);
        frags[1].flags = static_cast<uint8_t>(frags[1].flags | v2::Flags::EPOCH_REBASE);
        for (size_t i = 1; i < frags.size(); ++i) feed(t, heard(frags[i]), c);
        check(c.messages.size() == 1 && c.messages[0] == "the tail is clean text",
              "provisional (residual, documented): an EOT at a fragment boundary followed by clean "
              "text shows the tail");
    }
    // An object id already delivered (the sender's idempotent resend, heard out of step): not shown
    // again; the message after it is.
    {
        MonitorTraffic t;
        Collected c;
        Frame first;
        first.seq = 50;
        first.flags = v2::Flags::EPOCH_REBASE;
        first.payload = textObject(9, "first");
        feed(t, heard(first), c);
        Frame cont;  // seq 51 starts an object whose seq 52 is never heard
        cont.seq = 51;
        cont.flags = v2::Flags::MORE_FRAG;
        cont.payload = bytes("some other object's start");
        feed(t, heard(cont), c);
        Frame resend;  // seq 53, after the hole: object 9 again
        resend.seq = 53;
        resend.payload = textObject(9, "first");
        feed(t, heard(resend), c);
        Frame second;
        second.seq = 69;  // 17 past seq 52: proves it retired (the skip puts the direction out of step)
        second.payload = textObject(10, "second");
        feed(t, heard(second), c);
        Frame later;
        later.seq = 85;  // proves 54..69's holes retired: seq 69 is delivered
        later.payload = textObject(11, "later");
        feed(t, heard(later), c);
        check(c.messages.size() == 2 && c.messages[0] == "first" && c.messages[1] == "second",
              "provisional: an object id already delivered is not shown again (" +
                  std::to_string(c.messages.size()) + " shown)");
    }
    // A seq skipped inside a provisional object: dropped; the message after the proof is shown.
    {
        MonitorTraffic t;
        Collected c;
        auto frags = fragments(textObject(12, "three fragments, the middle one lost"), 14, 30, 0);
        check(frags.size() == 3, "provisional: three fragments");
        frags[0].flags = static_cast<uint8_t>(frags[0].flags | v2::Flags::EPOCH_REBASE);
        feed(t, heard(frags[0]), c);
        feed(t, heard(frags[2]), c);
        Frame after;  // the window's next base: nothing below it is outstanding (seq 31 retired)
        after.seq = 33;
        after.flags = v2::Flags::EPOCH_REBASE;
        after.payload = textObject(13, "after");
        feed(t, heard(after), c);
        check(c.messages.size() == 1 && c.messages[0] == "after",
              "provisional: a seq skipped inside the object drops it");
    }
    // A move-epoch change inside a provisional object: dropped (its OBJECT_RESUME is not shown); the
    // next message is.
    {
        MonitorTraffic t;
        Collected c;
        Frame head;
        head.seq = 20;
        head.flags = static_cast<uint8_t>(v2::Flags::EPOCH_REBASE | v2::Flags::MORE_FRAG);
        head.payload = textObject(14, "Hello ");
        feed(t, heard(head), c);
        Frame resume;
        resume.seq = 21;
        resume.flags = static_cast<uint8_t>(v2::Flags::EPOCH_REBASE | v2::epochToFlags(1));
        resume.payload = {static_cast<uint8_t>(PayloadType::OBJECT_RESUME),
                          static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT), 14, 0, 0, 8};
        const std::string rest = "world";
        resume.payload.insert(resume.payload.end(), rest.begin(), rest.end());
        feed(t, heard(resume), c);
        Frame next;
        next.seq = 22;
        next.flags = v2::epochToFlags(1);
        next.payload = textObject(15, "next");
        feed(t, heard(next), c);
        check(c.messages.size() == 1 && c.messages[0] == "next",
              "provisional: a move-epoch change drops the object, the next message is shown");
    }
    // Object id 0 (never allocated) starts nothing; nor does a payload of the bare type byte.
    {
        MonitorTraffic t;
        Collected c;
        Frame zero;
        zero.seq = 5;
        zero.flags = v2::Flags::EPOCH_REBASE;
        zero.payload = {static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT), 0, 'h', 'i'};
        feed(t, heard(zero), c);
        Frame ok;
        ok.seq = 6;
        ok.payload = textObject(1, "ok");
        feed(t, heard(ok), c);
        check(c.messages.size() == 1 && c.messages[0] == "ok", "provisional: object id 0 starts nothing");
    }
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
    const uint32_t crc = protocol::fileCrc32(bytes(content));
    start.payload = {static_cast<uint8_t>(PayloadType::FILE_START), 0,
                     static_cast<uint8_t>(size_field >> 24), static_cast<uint8_t>(size_field >> 16),
                     static_cast<uint8_t>(size_field >> 8), static_cast<uint8_t>(size_field),
                     static_cast<uint8_t>(crc >> 24), static_cast<uint8_t>(crc >> 16),
                     static_cast<uint8_t>(crc >> 8), static_cast<uint8_t>(crc)};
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
              c.files.back().file_size == 10 &&
              c.files.back().file_state == MonitorEvent::FileState::Verified &&
              c.files.back().file_data && *c.files.back().file_data == bytes(content),
          "file complete at 10 of 10 bytes, verified by its CRC32, its bytes carried");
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
    // A second start is refused while the first runs, and accepted only once it has finished - then
    // the first file is already whole. (Was `!start || !busy()`: a first save that finished before
    // the second start let the second one in, and busy() then read the SECOND save: a Linux CI flake.)
    const bool second_started = file.start(dir.string(), "other.txt", "x");
    bool first_whole = false;
    if (second_started) {
        std::ifstream first(dir / "log.txt", std::ios::binary);
        const std::string got((std::istreambuf_iterator<char>(first)), std::istreambuf_iterator<char>());
        first_whole = got == text;
    }
    check(!second_started || first_whole,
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

// --- Interception (INV-MONITOR-INTERCEPT-001) ------------------------------------------------

Bytes be32Bytes(uint32_t v) {
    return {static_cast<uint8_t>(v >> 24), static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 8),
            static_cast<uint8_t>(v)};
}

// FILE_START as FileTransferController::startSend makes it (MORE_FRAG: chunks follow).
Frame fileStartFrame(uint16_t seq, uint8_t id, const std::string& name, uint32_t size, uint32_t crc,
                     bool compressed) {
    Frame f;
    f.seq = seq;
    f.payload = {static_cast<uint8_t>(PayloadType::FILE_START),
                 static_cast<uint8_t>(compressed ? protocol::FileFlags::COMPRESSED : 0)};
    const Bytes sz = be32Bytes((static_cast<uint32_t>(id) << 24) | size);
    const Bytes c = be32Bytes(crc);
    f.payload.insert(f.payload.end(), sz.begin(), sz.end());
    f.payload.insert(f.payload.end(), c.begin(), c.end());
    f.payload.insert(f.payload.end(), name.begin(), name.end());
    f.flags = v2::Flags::MORE_FRAG;
    if (seq == 0) f.flags = static_cast<uint8_t>(f.flags | v2::Flags::EPOCH_REBASE);
    return f;
}

// The transfer's chunks of `wire` (its bytes on the air), `chunk` bytes each, seqs from first_seq;
// MORE_FRAG on all but the last.
std::vector<Frame> fileChunks(uint16_t first_seq, uint8_t id, const Bytes& wire, size_t chunk) {
    std::vector<Frame> out;
    for (size_t at = 0; at < wire.size(); at += chunk) {
        Frame f;
        f.seq = static_cast<uint16_t>(first_seq + out.size());
        f.payload = {static_cast<uint8_t>(PayloadType::FILE_DATA)};
        const Bytes off = be32Bytes((static_cast<uint32_t>(id) << 24) | static_cast<uint32_t>(at));
        f.payload.insert(f.payload.end(), off.begin(), off.end());
        f.payload.insert(f.payload.end(), wire.begin() + static_cast<std::ptrdiff_t>(at),
                         wire.begin() + static_cast<std::ptrdiff_t>(std::min(wire.size(), at + chunk)));
        if (at + chunk < wire.size()) f.flags = v2::Flags::MORE_FRAG;
        out.push_back(std::move(f));
    }
    return out;
}

// Every FileProgress event, from onEvent (a session's end) and flushProgress alike.
std::vector<MonitorEvent> fileEvents(MonitorTraffic& t, const MonitorEvent& ev) {
    std::vector<MonitorEvent> out;
    for (auto& e : t.onEvent(ev)) {
        if (e.kind == MonitorEvent::Kind::FileProgress) out.push_back(std::move(e));
    }
    for (auto& e : t.flushProgress(ev.t_ms)) {
        if (e.kind == MonitorEvent::Kind::FileProgress) out.push_back(std::move(e));
    }
    return out;
}

void append(std::vector<MonitorEvent>& all, std::vector<MonitorEvent> more) {
    for (auto& e : more) all.push_back(std::move(e));
}

size_t countState(const std::vector<MonitorEvent>& evs, MonitorEvent::FileState s) {
    return static_cast<size_t>(std::count_if(evs.begin(), evs.end(),
                                             [s](const MonitorEvent& e) { return e.file_state == s; }));
}

const MonitorEvent* lastFinal(const std::vector<MonitorEvent>& evs) {
    for (auto it = evs.rbegin(); it != evs.rend(); ++it) {
        if (it->file_state != MonitorEvent::FileState::Receiving) return &*it;
    }
    return nullptr;
}

MonitorEvent sessionEnd(const std::string& src = kA, const std::string& dst = kB) {
    MonitorEvent ev = sessionStart(src, dst);
    ev.kind = MonitorEvent::Kind::SessionEnd;
    ev.text = "DISCONNECT";
    return ev;
}

std::string englishText(size_t at_least) {
    const std::string para =
        "The band opened late in the afternoon and the signals from the south came up out of the "
        "noise one by one. A station that had been calling for an hour finally got an answer, and "
        "the two operators traded reports, names and the weather before the fade took them again.\n"
        "Later the same evening the path shortened, and the operators moved to a narrower filter to "
        "keep the adjacent traffic out of the passband.\n\n";
    std::string text;
    for (int i = 0; text.size() < at_least; ++i) text += "Paragraph " + std::to_string(i) + ". " + para;
    return text;
}

void testInterceptVerified() {
    check(protocol::fileCrc32(bytes("123456789")) == 0xCBF43926u,
          "the file CRC32 is IEEE 802.3 (check value 0xCBF43926), the sender's and the station's");
    MonitorTraffic t;
    std::vector<MonitorEvent> evs;
    append(evs, fileEvents(t, sessionStart()));
    const std::string text = englishText(3000);
    const Bytes content(text.begin(), text.end());
    auto chunks = fileChunks(1, 7, content, 400);
    append(evs, fileEvents(t, heard(fileStartFrame(0, 7, "notes.txt", static_cast<uint32_t>(content.size()),
                                                   protocol::fileCrc32(content), false))));
    // Out of order and a resend: the ARQ order puts them back; a byte is counted once.
    std::swap(chunks[1], chunks[2]);
    for (size_t i = 0; i < chunks.size(); ++i) {
        append(evs, fileEvents(t, heard(chunks[i])));
        if (i == 0) append(evs, fileEvents(t, heard(chunks[0])));
    }
    const MonitorEvent* fin = lastFinal(evs);
    check(fin && fin->file_state == MonitorEvent::FileState::Verified && fin->file_data &&
              *fin->file_data == content && fin->file_received == content.size() && fin->file_holes == 0,
          "a file heard whole (out of order, a resend): complete, its CRC32 the sender's, the bytes exact");
    check(countState(evs, MonitorEvent::FileState::Verified) == 1, "its final state is reported once");
    check(fin && fin->summary.find("CRC OK") != std::string::npos, "summary: " + (fin ? fin->summary : ""));
    check(t.heldFileBytes() == 0, "no wire bytes held once it is verified");
    std::vector<MonitorEvent> late = fileEvents(t, heard(chunks.back()));
    append(late, fileEvents(t, heard(fileStartFrame(0, 7, "notes.txt", static_cast<uint32_t>(content.size()),
                                                    protocol::fileCrc32(content), false))));
    check(late.empty(), "a late resend of a chunk or of FILE_START reports nothing more");
    check(fileEvents(t, sessionEnd()).empty(), "the session's end reports nothing more of a verified file");
}

void testInterceptCompressed() {
    MonitorTraffic t;
    std::vector<MonitorEvent> evs;
    append(evs, fileEvents(t, sessionStart()));
    const std::string text = englishText(6000);
    const Bytes original(text.begin(), text.end());
    const auto wire = protocol::Compression::compress(original);
    check(wire.has_value() && wire->size() < original.size() / 2,
          "the text deflates (" + std::to_string(wire ? wire->size() : 0) + " of " +
              std::to_string(original.size()) + " bytes)");
    if (!wire) return;
    append(evs, fileEvents(t, heard(fileStartFrame(0, 9, "report.txt", static_cast<uint32_t>(original.size()),
                                                   protocol::fileCrc32(original), true))));
    const auto chunks = fileChunks(1, 9, *wire, 64);
    for (size_t i = 0; i + 1 < chunks.size(); ++i) append(evs, fileEvents(t, heard(chunks[i])));
    check(!evs.empty() && evs.back().file_state == MonitorEvent::FileState::Receiving &&
              evs.back().file_wire_size == 0 && evs.back().file_compressed,
          "compressed: its length on the air unknown until its last chunk");
    append(evs, fileEvents(t, heard(chunks.back())));
    const MonitorEvent* fin = lastFinal(evs);
    check(fin && fin->file_state == MonitorEvent::FileState::Verified && fin->file_data &&
              *fin->file_data == original && fin->file_wire_size == wire->size() &&
              fin->file_size == original.size(),
          "compressed: every chunk heard, inflated to the declared size, CRC32 the sender's");
}

void testInterceptCrcFail() {
    {
        MonitorTraffic t;
        std::vector<MonitorEvent> evs;
        append(evs, fileEvents(t, sessionStart()));
        const Bytes content = bytes(englishText(900));
        append(evs, fileEvents(t, heard(fileStartFrame(0, 3, "a.txt", static_cast<uint32_t>(content.size()),
                                                       protocol::fileCrc32(content) ^ 1u, false))));
        for (const auto& f : fileChunks(1, 3, content, 256)) append(evs, fileEvents(t, heard(f)));
        const MonitorEvent* fin = lastFinal(evs);
        check(fin && fin->file_state == MonitorEvent::FileState::Failed && !fin->file_data &&
                  fin->file_error.find("CRC32") != std::string::npos,
              "every byte heard, the CRC32 not the sender's: CRC FAIL, no file (" +
                  (fin ? fin->file_error : std::string()) + ")");
    }
    {
        MonitorTraffic t;
        std::vector<MonitorEvent> evs;
        append(evs, fileEvents(t, sessionStart()));
        const Bytes original = bytes(englishText(4000));
        Bytes wire = *protocol::Compression::compress(original);
        wire[wire.size() / 2] ^= 0x5A;  // a corrupted stream (no sender makes one)
        append(evs, fileEvents(t, heard(fileStartFrame(0, 4, "b.txt", static_cast<uint32_t>(original.size()),
                                                       protocol::fileCrc32(original), true))));
        for (const auto& f : fileChunks(1, 4, wire, 256)) append(evs, fileEvents(t, heard(f)));
        const MonitorEvent* fin = lastFinal(evs);
        check(fin && fin->file_state == MonitorEvent::FileState::Failed && !fin->file_data,
              "a corrupted compressed stream: CRC FAIL (" + (fin ? fin->file_error : std::string()) + ")");
    }
}

void testInterceptBomb() {
    MonitorTraffic t;
    std::vector<MonitorEvent> evs;
    append(evs, fileEvents(t, sessionStart()));
    // 8 MiB of zeros deflates to ~8 KB; FILE_START declares 20000 bytes (more than the stream on the
    // air, so the stream is heard whole and it is the inflate cap that stops it).
    const Bytes zeros(size_t{8} << 20, 0);
    const Bytes wire = *protocol::Compression::compress(zeros);
    append(evs, fileEvents(t, heard(fileStartFrame(0, 5, "bomb.txt", 20000, protocol::fileCrc32(zeros), true))));
    for (const auto& f : fileChunks(1, 5, wire, 512)) append(evs, fileEvents(t, heard(f)));
    const MonitorEvent* fin = lastFinal(evs);
    check(fin && fin->file_state == MonitorEvent::FileState::Failed && !fin->file_data &&
              fin->file_error.find("do not inflate") != std::string::npos,
          "a stream inflating past its declared size fails, never inflated past it (" +
              std::to_string(wire.size()) + " bytes on the air; " + (fin ? fin->file_error : std::string()) + ")");
    check(t.heldFileBytes() == 0, "nothing held after a failed transfer");
    {
        // The same stream declared 1000 bytes: its last chunk ends past the size it declared - no
        // sender's (it compresses only to shrink): CRC FAIL before anything is inflated.
        MonitorTraffic u;
        std::vector<MonitorEvent> over;
        append(over, fileEvents(u, sessionStart()));
        append(over, fileEvents(u, heard(fileStartFrame(0, 5, "bomb.txt", 1000, protocol::fileCrc32(zeros), true))));
        for (const auto& f : fileChunks(1, 5, wire, 512)) append(over, fileEvents(u, heard(f)));
        const MonitorEvent* end = lastFinal(over);
        check(end && end->file_state == MonitorEvent::FileState::Failed && !end->file_data &&
                  end->file_error.find("past the 1000 it declared") != std::string::npos &&
                  u.heldFileBytes() == 0,
              "a compressed stream past its declared size: CRC FAIL, nothing inflated (" +
                  (end ? end->file_error : std::string()) + ")");
    }
    // A chunk past what a transfer addresses (16 MiB): the transfer fails, nothing is kept.
    const auto next_seq = static_cast<uint16_t>(1 + fileChunks(1, 5, wire, 512).size());
    std::vector<MonitorEvent> far;
    append(far, fileEvents(t, heard(fileStartFrame(next_seq, 6, "far.bin", 1000, 0, false))));
    Frame past;
    past.seq = static_cast<uint16_t>(next_seq + 1);
    past.payload = {static_cast<uint8_t>(PayloadType::FILE_DATA)};
    const Bytes off = be32Bytes((6u << 24) | 0xFFFFF0u);
    past.payload.insert(past.payload.end(), off.begin(), off.end());
    past.payload.insert(past.payload.end(), 100, 0x41);
    past.flags = v2::Flags::MORE_FRAG;
    append(far, fileEvents(t, heard(past)));
    const MonitorEvent* f2 = lastFinal(far);
    check(f2 && f2->file_state == MonitorEvent::FileState::Failed && t.heldFileBytes() == 0,
          "a chunk past 16 MiB fails its transfer (" + (f2 ? f2->file_error : std::string()) + ")");
}

void testInterceptIncomplete() {
    {
        MonitorTraffic t;
        std::vector<MonitorEvent> evs;
        append(evs, fileEvents(t, sessionStart()));
        const Bytes content(2000, 'x');
        append(evs, fileEvents(t, heard(fileStartFrame(0, 2, "log.txt", 2000, protocol::fileCrc32(content), false))));
        const auto chunks = fileChunks(1, 2, content, 400);  // seqs 1..5
        for (size_t i = 0; i < chunks.size(); ++i) {
            if (i == 2) continue;  // its frame never decoded here
            append(evs, fileEvents(t, heard(chunks[i])));
        }
        check(!evs.empty() && evs.back().file_state == MonitorEvent::FileState::Receiving,
              "a chunk missed: still receiving (a resend may fill it)");
        append(evs, fileEvents(t, sessionEnd()));
        const MonitorEvent* fin = lastFinal(evs);
        check(fin && fin->file_state == MonitorEvent::FileState::Incomplete && !fin->file_data &&
                  fin->file_received == 1600 && fin->file_wire_size == 2000 && fin->file_holes == 1,
              "the session ended with a chunk missing: incomplete, 1600 of 2000 heard, 1 hole (" +
                  (fin ? fin->summary : std::string()) + ")");
        check(countState(evs, MonitorEvent::FileState::Incomplete) == 1, "reported once");
        check(t.heldFileBytes() == 0, "its bytes released");
    }
    {
        // Compressed, its last chunk never heard: its length on the air unknown, the tail still a
        // hole (gate wb_good5 seed 44, 2026-12-07: "1005/? bytes, 0 holes" before).
        MonitorTraffic t;
        std::vector<MonitorEvent> evs;
        append(evs, fileEvents(t, sessionStart()));
        const std::string text = englishText(6000);
        const Bytes original(text.begin(), text.end());
        const auto wire = protocol::Compression::compress(original);
        if (wire) {
            append(evs, fileEvents(t, heard(fileStartFrame(0, 4, "tail.txt",
                                                           static_cast<uint32_t>(original.size()),
                                                           protocol::fileCrc32(original), true))));
            const auto chunks = fileChunks(1, 4, *wire, 64);
            for (size_t i = 0; i + 2 < chunks.size(); ++i) append(evs, fileEvents(t, heard(chunks[i])));
            check(!evs.empty() && evs.back().file_state == MonitorEvent::FileState::Receiving &&
                      evs.back().file_holes == 0,
                  "compressed, in progress, its tail not yet heard: no hole claimed (the tail may follow)");
            append(evs, fileEvents(t, sessionEnd()));
            const MonitorEvent* fin = lastFinal(evs);
            check(fin && fin->file_state == MonitorEvent::FileState::Incomplete && fin->file_wire_size == 0 &&
                      fin->file_holes == 1,
                  "compressed, ended without its last chunk: incomplete, its length unknown, the tail a hole (" +
                      (fin ? fin->summary : std::string()) + ")");
        }
        check(wire.has_value(), "the tail case's text deflates");
    }
    {
        // The sender's next file proves the last one is over (it starts one only once the last
        // left its ARQ): what was heard of it is all there is.
        MonitorTraffic t;
        std::vector<MonitorEvent> evs;
        append(evs, fileEvents(t, sessionStart()));
        const Bytes first(1200, 'a');
        const Bytes second(30 * 100, 'b');
        append(evs, fileEvents(t, heard(fileStartFrame(0, 1, "one.txt", 1200, protocol::fileCrc32(first), false))));
        const auto c1 = fileChunks(1, 1, first, 400);  // seqs 1..3; seq 3 (the tail) never decoded
        append(evs, fileEvents(t, heard(c1[0])));
        append(evs, fileEvents(t, heard(c1[1])));
        append(evs, fileEvents(t, heard(fileStartFrame(4, 2, "two.txt", 3000, protocol::fileCrc32(second), false))));
        const auto c2 = fileChunks(5, 2, second, 100);  // seqs 5..34: past the window, seq 3 retired
        for (const auto& f : c2) append(evs, fileEvents(t, heard(f)));
        const MonitorEvent* one = nullptr;
        const MonitorEvent* two = nullptr;
        for (const auto& e : evs) {
            if (e.file_name == "one.txt" && e.file_state != MonitorEvent::FileState::Receiving) one = &e;
            if (e.file_name == "two.txt" && e.file_state != MonitorEvent::FileState::Receiving) two = &e;
        }
        check(one && one->file_state == MonitorEvent::FileState::Incomplete && one->file_received == 800 &&
                  one->file_holes == 1 && one->file_error.find("next file") != std::string::npos,
              "the next FILE_START ends the last transfer: incomplete, its tail a hole");
        check(two && two->file_state == MonitorEvent::FileState::Verified && *two->file_data == second,
              "the next file verified");
    }
    {
        // Memory bound: two transfers in progress past the bound - the least recently heard goes.
        MonitorTraffic t(4096);
        std::vector<MonitorEvent> evs;
        append(evs, fileEvents(t, sessionStart()));
        append(evs, fileEvents(t, sessionStart("CHARLIE", "DELTA")));
        const Bytes a(6000, 'a');
        const Bytes c(6000, 'c');
        append(evs, fileEvents(t, heard(fileStartFrame(0, 1, "a.txt", 6000, protocol::fileCrc32(a), false))));
        append(evs, fileEvents(t, heard(fileStartFrame(0, 1, "c.txt", 6000, protocol::fileCrc32(c), false),
                                        "CHARLIE", "DELTA")));
        const auto ca = fileChunks(1, 1, a, 1000);
        const auto cc = fileChunks(1, 1, c, 1000);
        for (size_t i = 0; i < 3; ++i) {
            MonitorEvent ea = heard(ca[i]);
            ea.t_ms = static_cast<int64_t>(i * 10);
            append(evs, fileEvents(t, ea));
            MonitorEvent ec = heard(cc[i], "CHARLIE", "DELTA", static_cast<int64_t>(i * 10 + 5));
            append(evs, fileEvents(t, ec));
        }
        const MonitorEvent* dropped = lastFinal(evs);
        check(dropped && dropped->file_state == MonitorEvent::FileState::Incomplete &&
                  dropped->file_name == "c.txt" &&
                  dropped->file_error.find("keeps at most") != std::string::npos,
              "past the held-bytes bound the other transfer, the least recently heard, ends incomplete (" +
                  (dropped ? dropped->file_name + ": " + dropped->file_error : std::string()) + ")");
        check(countState(evs, MonitorEvent::FileState::Incomplete) == 1 && t.heldFileBytes() <= 4096,
              "the one being heard keeps its bytes, within the bound (" +
                  std::to_string(t.heldFileBytes()) + " bytes held)");
    }
}

void testEmptyFile() {
    MonitorTraffic t;
    std::vector<MonitorEvent> evs;
    append(evs, fileEvents(t, sessionStart()));
    Frame start = fileStartFrame(0, 8, "empty.txt", 0, protocol::fileCrc32(Bytes{}), false);
    append(evs, fileEvents(t, heard(start)));
    const MonitorEvent* fin = lastFinal(evs);
    check(fin && fin->file_state == MonitorEvent::FileState::Verified && fin->file_data &&
              fin->file_data->empty(),
          "an empty file is complete at its FILE_START, as at the station");
}

void testSanitizer() {
    struct Case {
        std::string raw;
        std::string want;
    };
    const std::vector<Case> cases = {
        {"../../etc/passwd", "passwd"},
        {"C:\\x", "x"},
        {"C:\\Windows\\System32\\cmd.exe", "cmd.exe"},
        {"con.txt", "_con.txt"},
        {"NUL", "_NUL"},
        {"Com1.log", "_Com1.log"},
        {"lpt9", "_lpt9"},
        {"COM10.txt", "COM10.txt"},
        {std::string("a\0b", 3), "a_b"},
        {"", "file"},
        {"..", "file"},
        {"...", "file"},
        {".bashrc", "bashrc"},
        {"-rf", "rf"},
        {"foo..bar.txt", "foo.bar.txt"},
        {"trail.", "trail"},
        {"line\r\nbreak.txt", "line__break.txt"},
        {"na\xC3\xAFve.txt", "na_ve.txt"},
        {"photo test.jpg", "photo test.jpg"},
        {"a/b\\c:d.txt", "c_d.txt"},
        {"/", "file"},
    };
    for (const auto& c : cases) {
        const std::string got = protocol::sanitizeOffAirFileName(c.raw);
        std::string shown = c.raw;
        for (char& ch : shown) {
            if (static_cast<unsigned char>(ch) < 0x20) ch = '?';
        }
        check(got == c.want, "sanitize \"" + shown + "\" -> \"" + got + "\" (want \"" + c.want + "\")");
    }
    const std::string long_name = std::string(296, 'a') + ".txt";
    const std::string s = protocol::sanitizeOffAirFileName(long_name);
    check(s.size() <= protocol::kMaxOffAirFileNameBytes && s.size() >= 90 && s.substr(s.size() - 4) == ".txt",
          "a 300-character name is cut to " + std::to_string(s.size()) + " bytes, its extension kept");
    const std::string no_ext = protocol::sanitizeOffAirFileName(std::string(300, 'b'));
    check(no_ext.size() == protocol::kMaxOffAirFileNameBytes, "a 300-character name without extension is cut");
    for (const auto& c : cases) {
        const std::string got = protocol::sanitizeOffAirFileName(c.raw);
        // Printable ASCII; a space only inside the name, one at a time.
        const bool safe = !got.empty() && got[0] != '.' && got[0] != '-' && got[0] != ' ' &&
                          got.back() != ' ' && got.find("  ") == std::string::npos &&
                          got.find_first_of("/\\:") == std::string::npos &&
                          std::all_of(got.begin(), got.end(), [](char ch) {
                              const auto u = static_cast<unsigned char>(ch);
                              return u >= 0x20 && u < 0x7F;
                          });
        if (!safe) check(false, "unsafe result for a hostile name: " + got);
    }
    // 2025-12-07 19:33:51Z: the prefix and the stations made safe (an unnamed one by its hash).
    const int64_t utc = 1765136031000;
    check(interceptedFileName(utc, "ALPHA", "#ABCDEF", "../x.txt") == "20251207_193351Z_ALPHA-0xABCDEF_x.txt",
          "interceptedFileName: " + interceptedFileName(utc, "ALPHA", "#ABCDEF", "../x.txt"));
    check(interceptedStationToken("W1AW/P") == "W1AW_P" && interceptedStationToken("") == "unknown",
          "a station token keeps no path separator");
}

void testWriteIntercepted() {
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / ("ultra_intercept_test_" + std::to_string(utcNowMs())) / "monitor";
    const Bytes one = bytes("first file\n");
    const Bytes two = bytes("second file, same name\n");
    const InterceptedSave a = writeInterceptedFile(dir.string(), "20251207_193351Z_A-B_notes.txt", one);
    const InterceptedSave b = writeInterceptedFile(dir.string(), "20251207_193351Z_A-B_notes.txt", two);
    auto read = [](const std::string& p) {
        std::ifstream in(p, std::ios::binary);
        return Bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    };
    check(a.ok && fs::path(a.path).filename() == "20251207_193351Z_A-B_notes.txt" && read(a.path) == one,
          "a verified file is written (" + a.path + a.error + ")");
    check(b.ok && fs::path(b.path).filename() == "20251207_193351Z_A-B_notes_1.txt" && read(b.path) == two &&
              read(a.path) == one,
          "the same name again: a suffix, the first file untouched (" + b.path + ")");
    for (const char* bad : {"../escape.txt", "a/b.txt", "..\\b.txt", ".hidden", "", "c:d"}) {
        const InterceptedSave r = writeInterceptedFile(dir.string(), bad, one);
        check(!r.ok, "writeInterceptedFile refuses \"" + std::string(bad) + "\"");
    }
    MonitorFileSaver saver;
    saver.save(dir.string(), "20251207_193352Z_A-B_saved.bin", std::make_shared<const Bytes>(two), 42);
    std::vector<InterceptedSave> done;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (done.empty() && std::chrono::steady_clock::now() < deadline) {
        done = saver.poll();
        if (done.empty()) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    check(done.size() == 1 && done[0].ok && done[0].tag == 42 && read(done[0].path) == two && saver.pending() == 0,
          "MonitorFileSaver writes on its own thread and reports once");
    std::error_code ec;
    fs::remove_all(dir.parent_path(), ec);
}

void testTextDetection() {
    check(looksLikeText(bytes("Hello, world.\r\nSecond line\tTabbed\n")), "ASCII text with CR LF and a tab is text");
    check(looksLikeText(bytes("caf\xC3\xA9 \xE2\x82\xAC 73\n")), "valid UTF-8 is text");
    check(!looksLikeText(Bytes{'a', 0, 'b'}), "a NUL is not text");
    check(!looksLikeText(bytes("\xC0\xAF")), "an overlong form is not text");
    check(!looksLikeText(bytes("\x80 abc")), "a lone continuation byte is not text");
    check(!looksLikeText(bytes("\xED\xA0\x80")), "a surrogate is not text");
    check(!looksLikeText(bytes("abc\xC3")), "a file ending inside a character is not text");
    check(!looksLikeText(bytes("bell\x07")), "a control character is not text");
    check(!looksLikeText(Bytes{}), "an empty file is not text");
    Bytes noise;
    uint32_t x = 12345;
    for (int i = 0; i < 4096; ++i) {
        x = x * 1664525u + 1013904223u;
        noise.push_back(static_cast<uint8_t>(x >> 24));
    }
    check(!looksLikeText(noise), "random bytes are not text");
    check(textPreview(bytes("a\r\nb\rc\td")) == "a\nb\nc    d", "preview: CR LF and CR are LF, a tab 4 spaces");
    Bytes big(kTextProbeBytes + 10, 'z');
    for (size_t i = 63; i < big.size(); i += 64) big[i] = '\n';  // 63-character lines
    big[kTextProbeBytes - 1] = 0xC3;  // a character cut at the probe's end
    big[kTextProbeBytes] = 0xA9;
    check(looksLikeText(big) && textPreview(big).size() == kTextProbeBytes - 1,
          "a character cut at the probe's end: text, the preview cut before it");
    // Shown, never interpreted: a bidi override, a zero-width space, an ESC sequence (not text: no
    // View) and a form feed come out as escapes; a line past kTextPreviewLineBytes is cut.
    check(textPreview(bytes("invoice\xE2\x80\xAEtxt.exe")) == "invoice\\u202Etxt.exe",
          "preview: a right-to-left override is shown as \\u202E");
    check(textPreview(bytes("a\xE2\x80\x8B" "b")) == "a\\u200Bb", "preview: a zero-width space is shown");
    check(textPreview(bytes("x\x1B[2Jy")) == "x\\x1B[2Jy" && !looksLikeText(bytes("x\x1B[2Jy")),
          "an ESC sequence is not text, and shown escaped");
    check(textPreview(bytes("a\fb")) == "a\\x0Cb", "preview: a form feed is shown escaped");
    const std::string long_line = textPreview(Bytes(5000, 'q'));
    check(long_line.size() < 1100 && long_line.compare(0, kTextPreviewLineBytes,
                                                       std::string(kTextPreviewLineBytes, 'q')) == 0 &&
              long_line.find("line cut") != std::string::npos,
          "preview: a 5000-character line is cut at " + std::to_string(kTextPreviewLineBytes));
}

}  // namespace

int main() {
    testOutOfOrderDuplicates();
    testHoleNeverShown();
    testJoinMidSession();
    testIdentifiedPlaceholders();
    testProvisionalText();
    testObjectResume();
    testFileProgress();
    testBinaryObject();
    testRunner();
    testUtc();
    testCopyTally();
    testLogFile();
    testInterceptVerified();
    testInterceptCompressed();
    testInterceptCrcFail();
    testInterceptBomb();
    testInterceptIncomplete();
    testEmptyFile();
    testSanitizer();
    testWriteIntercepted();
    testTextDetection();
    std::printf("\n%s: %d failure(s)\n", failures == 0 ? "PASS" : "FAIL", failures);
    return failures == 0 ? 0 : 1;
}
