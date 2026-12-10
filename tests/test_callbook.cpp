// The callbook (gui/modem/callbook.hpp, INV-CALLBOOK-001): the callsigns a station heard name
// themselves, remembered across runs.
//
//  1. learn: only a callsign (the alphabet A-Z 0-9 / -, 3..9 characters) whose hashCallsign is the
//     address it came with; lower case is the same callsign; a refresh keeps the later time.
//  2. A hash two remembered callsigns share names nobody.
//  3. The file read back strictly: hostile lines (control characters, ANSI escapes, bidi controls,
//     overlong lines, a hash field, other formats, impossible dates) are skipped; the hash is
//     recomputed; a 100 000-line file is read only to kMaxFileBytes and kept to kMaxEntries.
//  4. Round trip through a file (temp + rename), merged with what another process wrote meanwhile.
//  5. Eviction: past kMaxEntries the least recently heard goes; one older than all kept is not kept.
//  6. CallbookWriter: a write off the caller's thread, the last write on flush.
//  7. Connection's session callsigns (both ends of a handshake): this station's own and the peer's
//     as its handshake frame named it, each with its address - what StationCore learns from.

#include "gui/modem/callbook.hpp"
#include "helpers/temp_dir.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/protocol_engine.hpp"

#include <chrono>
#include <cstdio>
#include <fstream>
#include <queue>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;

namespace {

int failures = 0;

void check(bool ok, const std::string& what) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what.c_str());
    if (!ok) ++failures;
}

constexpr int64_t kT0 = 1765136030000;  // 2025-12-07 19:33:50Z

std::string readFile(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream s;
    s << in.rdbuf();
    return s.str();
}

void writeFile(const std::string& path, const std::string& text) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out << text;
}

void testLearn() {
    std::printf("\n--- learn: a callsign that hashes to the address it came with ---\n");
    Callbook b;
    check(!b.learn("N0CALL", v2::hashCallsign("N0CALL") ^ 1, kT0), "a wrong hash: not learned");
    check(b.size() == 0 && !b.dirty(), "nothing held, nothing to write");
    check(b.learn("n0call", v2::hashCallsign("N0CALL"), kT0), "lower case, its hash: learned");
    check(b.nameFor(v2::hashCallsign("N0CALL")) == "N0CALL", "kept upper case");
    check(b.dirty(), "something to write");
    check(!b.learn("N0CALL", v2::hashCallsign("N0CALL"), kT0 - 1000), "an older sighting: no change");
    check(b.learn("N0CALL", v2::hashCallsign("N0CALL"), kT0 + 1000), "a later one: refreshed");
    // Not callsigns: their hash matches, the alphabet or the length does not (one with a bidi
    // override, U+202E, inside: "N0" U+202E "CALL").
    const char* bad[] = {"AB", "ABCDEFGHIJKL", "VP2V/VE2ABC-16", "/VE2ABC", "N0 CALL", "N0CALL\x1B[2J", "N0\xE2\x80\xAE\x43\x41LL",
                         "N0CALL\n", "N0_CALL", "N0CALL~", "#ABCDEF", "?1", ""};
    bool none = true;
    for (const char* s : bad) none = none && !b.learn(s, v2::hashCallsign(s), kT0);
    check(none && b.size() == 1, "outside the protocol's callsign rule (INV-CALLSIGN-CODEC-001): never learned");
    check(b.learn("VK2ABC/P", v2::hashCallsign("VK2ABC/P"), kT0) &&
              b.learn("VK2-15", v2::hashCallsign("VK2-15"), kT0),
          "'/' and '-' are callsign characters");
    check(b.nameFor(0x123456).empty(), "an unknown hash names nobody");
}

void testAmbiguous() {
    std::printf("\n--- a hash two callsigns share names nobody ---\n");
    // Two strings in the callsign alphabet with one 24-bit hash (found by search).
    const std::string a = "25XKVSD", b = "N3NH8WNKD";
    const uint32_t h = v2::hashCallsign(a);
    check(h == v2::hashCallsign(b) && h == 0xC44590, "the pair shares hash 0xC44590");
    Callbook book;
    check(book.learn(a, h, kT0), "the first learned");
    check(book.nameFor(h) == a, "one callsign for the hash: named");
    check(book.learn(b, h, kT0 + 1), "the second learned");
    check(book.nameFor(h).empty(), "two: ambiguous, nobody named");
    // Through the file too.
    Callbook again;
    again.mergeText(book.text());
    check(again.size() == 2 && again.nameFor(h).empty(), "read back: still ambiguous");
}

void testLongCallsigns() {
    std::printf("\n--- every callsign the protocol carries (INV-CALLSIGN-CODEC-001) ---\n");
    Callbook b;
    bool all = true;
    for (const char* call : {"VP2V/VE2ABC-15", "VP2V/VE2ABC", "8P/VE2ABC", "W1AW-0"}) {
        all = all && b.learn(call, v2::hashCallsign(call), kT0) && b.nameFor(v2::hashCallsign(call)) == call;
    }
    check(all, "11-character bases and SSIDs (-0 too) learned and named exactly");
    Callbook again;
    again.mergeText(b.text());
    check(again.size() == 4 && again.nameFor(v2::hashCallsign("VP2V/VE2ABC-15")) == "VP2V/VE2ABC-15",
          "read back from the file exactly");
}

void testHostileFile() {
    std::printf("\n--- the file read back strictly ---\n");
    std::string text = "# a comment\n\n";
    text += "VE2ABC 2025-12-07T19:33:50Z\n";                 // good
    text += "ve2xyz 2025-12-07T19:33:50Z\r\n";               // lower case: not the kept form
    text += "VE2XYZ 2025-12-07T19:33:51Z\r\n";               // CRLF: good
    text += "VE2\x1B[2J 2025-12-07T19:33:50Z\n";             // ANSI escape
    text += "VE2\xE2\x80\xAE" "CBA 2025-12-07T19:33:50Z\n";  // bidi override
    text += "VE2\x01Q 2025-12-07T19:33:50Z\n";               // C0 control
    text += "VE2ABC  2025-12-07T19:33:50Z\n";                // two spaces
    text += "VE2ABC 2025-12-07T19:33:50Z extra\n";           // trailing field
    text += "VE2ABC 0xABCDEF 2025-12-07T19:33:50Z\n";        // a hash field
    text += "VE2ABC 2025-02-30T00:00:00Z\n";                 // no such date
    text += "VE2ABC 2025-12-07 19:33:50Z\n";                 // another time format
    text += "VE2ABC 1969-12-31T23:59:59Z\n";                 // before the epoch
    text += "VE2ABC 2024-02-29T12:00:00Z\n";                 // a leap day: good (older, no change)
    text += "ABCDEFGHIJKL 2025-12-07T19:33:50Z\n";           // a twelve-character base
    text += std::string(5000, 'A') + " 2025-12-07T19:33:50Z\n";  // overlong
    text += "VE2QQQ 2025-12-07T19:33:50Z";                   // no final newline: still a line
    Callbook b;
    const auto st = b.mergeText(text);
    std::printf("  accepted %zu, rejected %zu\n", st.accepted, st.rejected);
    check(b.size() == 3 && b.nameFor(v2::hashCallsign("VE2ABC")) == "VE2ABC" &&
              b.nameFor(v2::hashCallsign("VE2XYZ")) == "VE2XYZ" &&
              b.nameFor(v2::hashCallsign("VE2QQQ")) == "VE2QQQ",
          "three entries kept, every other line skipped");
    check(st.accepted == 4 && st.rejected == 12, "4 lines read as entries, 12 rejected");
    const std::string out = b.text();
    bool clean = true;
    for (unsigned char c : out) clean = clean && (c == '\n' || (c >= 0x20 && c < 0x7F));
    check(clean, "what it writes back is printable ASCII lines");
    check(out.find("VE2ABC 2025-12-07T19:33:50Z\n") != std::string::npos,
          "the later time of a callsign is kept");
    check(!b.dirty(), "a read is not something to write");

    // 100 000 lines: read to kMaxFileBytes, kept to kMaxEntries, quickly.
    test::TempDir dir("callbook_big");
    const std::string path = (dir.path() / "callbook.txt").string();
    {
        std::string big;
        big.reserve(100000 * 28);
        for (int i = 0; i < 100000; ++i) {
            char line[64];
            std::snprintf(line, sizeof(line), "W%dX%c%c 2025-12-07T%02d:%02d:%02dZ\n", i % 10,
                          'A' + (i / 10) % 26, 'A' + (i / 260) % 26, (i / 3600) % 24,
                          (i / 60) % 60, i % 60);
            big += line;
        }
        writeFile(path, big);
    }
    Callbook huge;
    const auto t0 = std::chrono::steady_clock::now();
    const auto hs = huge.load(path);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("  100 000-line file: %zu read, %zu kept, truncated %d, %.1f ms\n", hs.accepted,
                huge.size(), hs.truncated ? 1 : 0, ms);
    check(hs.ok && hs.truncated && huge.size() <= Callbook::kMaxEntries,
          "a 100 000-line file: read to its byte bound, kept to kMaxEntries");
    check(hs.accepted * 27 <= Callbook::kMaxFileBytes + 64, "no line past the byte bound was read");

    // Not a regular file: an error, nothing read, nothing thrown.
    Callbook dirbook;
    const auto ds = dirbook.load(dir.path().string());
    check(!ds.ok && dirbook.size() == 0, "a directory in its place: could not be read, nothing held");
    Callbook missing;
    const auto ms2 = missing.load((dir.path() / "none.txt").string());
    check(ms2.ok && missing.size() == 0, "no file: an empty callbook");
}

void testRoundTrip() {
    std::printf("\n--- round trip through a file, merged with another writer's ---\n");
    test::TempDir dir("callbook_rt");
    const std::string path = (dir.path() / "sub" / "callbook.txt").string();
    Callbook a;
    a.learn("VE2ABC", v2::hashCallsign("VE2ABC"), kT0);
    a.learn("VK2XYZ/P", v2::hashCallsign("VK2XYZ/P"), kT0 + 5000);
    std::string error;
    check(a.save(path, &error) && error.empty(), "saved (its directory created)");
    check(!a.dirty(), "nothing left to write");
    const std::string first = readFile(path);
    check(first.find("VK2XYZ/P 2025-12-07T19:33:55Z\nVE2ABC 2025-12-07T19:33:50Z\n") !=
              std::string::npos,
          "one line per callsign, the most recently heard first");
    Callbook b;
    b.load(path);
    check(b.size() == 2 && b.text() == a.text(), "read back: the same callbook");
    // Another process learned one meanwhile and wrote it: a's next save keeps it.
    b.learn("G4AAA", v2::hashCallsign("G4AAA"), kT0 + 9000);
    check(b.save(path), "the other process saved");
    a.learn("N0CALL", v2::hashCallsign("N0CALL"), kT0 + 7000);
    check(a.save(path), "saved again");
    Callbook c;
    c.load(path);
    check(c.size() == 4 && c.nameFor(v2::hashCallsign("G4AAA")) == "G4AAA" &&
              c.nameFor(v2::hashCallsign("N0CALL")) == "N0CALL",
          "the other writer's callsign kept (merged before the write)");
    bool no_temp = true;
    for (const auto& e : std::filesystem::directory_iterator(dir.path() / "sub")) {
        no_temp = no_temp && e.path().filename() == "callbook.txt";
    }
    check(no_temp, "no temporary file left beside it");
}

void testEviction() {
    std::printf("\n--- eviction: the least recently heard goes ---\n");
    Callbook b;
    auto call = [](size_t i) {
        char s[16];
        std::snprintf(s, sizeof(s), "K%zuQ%c", i, static_cast<char>('A' + i % 26));
        return std::string(s);
    };
    for (size_t i = 0; i < Callbook::kMaxEntries; ++i) {
        b.learn(call(i), v2::hashCallsign(call(i)), kT0 + static_cast<int64_t>(i) * 1000);
    }
    check(b.size() == Callbook::kMaxEntries, "full");
    const std::string extra = "VE9NEW";
    check(b.learn(extra, v2::hashCallsign(extra), kT0 + 100000000), "one more, heard now: kept");
    check(b.size() == Callbook::kMaxEntries, "still kMaxEntries");
    const std::string oldest = call(0);
    // call(0)'s hash may be shared by another kept callsign; check its line instead.
    check(b.text().find("\n" + oldest + " ") == std::string::npos, "the least recently heard went");
    check(!b.learn("VE9OLD", v2::hashCallsign("VE9OLD"), kT0 - 1000) &&
              b.text().find("VE9OLD") == std::string::npos,
          "one heard before every entry kept: not kept");
    // Refreshing an old entry saves it from the next eviction.
    b.learn(call(1), v2::hashCallsign(call(1)), kT0 + 200000000);
    b.learn("VE9NXT", v2::hashCallsign("VE9NXT"), kT0 + 300000000);
    check(b.text().find("\n" + call(1) + " ") != std::string::npos &&
              b.text().find("\n" + call(2) + " ") == std::string::npos,
          "refreshed: kept; the next least recently heard went");
}

void testWriter() {
    std::printf("\n--- CallbookWriter: off the caller's thread ---\n");
    test::TempDir dir("callbook_w");
    const std::string path = (dir.path() / "callbook.txt").string();
    auto book = std::make_shared<Callbook>();
    CallbookWriter w;
    w.attach(book, path);
    w.saveIfDirty();
    check(!std::filesystem::exists(path), "nothing learned: nothing written");
    book->learn("VE2ABC", v2::hashCallsign("VE2ABC"), kT0);
    w.saveIfDirty();
    for (int i = 0; i < 200 && (w.busy() || book->dirty()); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    check(readFile(path).find("VE2ABC ") != std::string::npos, "learned: written by the writer");
    book->learn("VE2XYZ", v2::hashCallsign("VE2XYZ"), kT0 + 1);
    w.flush();
    check(readFile(path).find("VE2XYZ ") != std::string::npos && !book->dirty(),
          "flush: the last write");
    CallbookWriter off;
    off.attach(book, "none");
    book->learn("VE2QQQ", v2::hashCallsign("VE2QQQ"), kT0 + 2);
    off.flush();
    check(!std::filesystem::exists("none"), "\"none\": never written");
}

void testUtc() {
    std::printf("\n--- its time format ---\n");
    int64_t t = 0;
    check(Callbook::formatUtc(kT0 + 999) == "2025-12-07T19:33:50Z", "formatted, seconds truncated");
    check(Callbook::parseUtc("2025-12-07T19:33:50Z", t) && t == kT0, "parsed back");
    check(Callbook::parseUtc("2024-02-29T00:00:00Z", t) && !Callbook::parseUtc("2023-02-29T00:00:00Z", t) &&
              !Callbook::parseUtc("2100-02-29T00:00:00Z", t) && Callbook::parseUtc("2000-02-29T00:00:00Z", t),
          "leap years");
    check(!Callbook::parseUtc("2025-12-07T24:00:00Z", t) && !Callbook::parseUtc("2025-13-01T00:00:00Z", t) &&
              !Callbook::parseUtc("+025-12-07T19:33:50Z", t) && !Callbook::parseUtc("2025-12-07T19:33:50", t),
          "no other form");
    Callbook b;
    b.learn("VE2ABC", v2::hashCallsign("VE2ABC"), int64_t{1} << 62);  // a clock set wildly wrong
    Callbook again;
    again.mergeText(b.text());
    check(again.size() == 1, "a time past year 9999 is written as one that reads back");
}

// Connection's session callsigns: both ends of a handshake hand over their own callsign and the
// peer's as its frame named it, each with its address; the callbook learns both.
class Channel {
public:
    Channel(protocol::ProtocolEngine& a, protocol::ProtocolEngine& b) : a_(a), b_(b) {
        a_.setTxDataCallback([this](const Bytes& d, bool) { to_b_.push(d); });
        b_.setTxDataCallback([this](const Bytes& d, bool) { to_a_.push(d); });
    }
    void run(int cycles) {
        for (int i = 0; i < cycles; ++i) {
            while (!to_a_.empty()) { a_.onRxData(to_a_.front()); to_a_.pop(); }
            while (!to_b_.empty()) { b_.onRxData(to_b_.front()); to_b_.pop(); }
            a_.tick(100);
            b_.tick(100);
        }
    }

private:
    protocol::ProtocolEngine& a_;
    protocol::ProtocolEngine& b_;
    std::queue<Bytes> to_a_, to_b_;
};

void testSessionCallsigns() {
    std::printf("\n--- the session's callsigns, from both ends of a handshake ---\n");
    protocol::ConnectionConfig config;
    config.auto_accept = true;
    protocol::ProtocolEngine alpha(config), bravo(config);
    alpha.setLocalCallsign("VE2ABC");
    bravo.setLocalCallsign("VK2XYZ");
    struct Seen {
        std::string local, peer;
        uint32_t local_hash = 0, peer_hash = 0;
        int calls = 0;
    } sa, sb;
    auto book = std::make_shared<Callbook>();
    auto hook = [&book](Seen& s) {
        return [&s, book](const std::string& l, uint32_t lh, const std::string& p, uint32_t ph) {
            s = Seen{l, p, lh, ph, s.calls + 1};
            book->learn(l, lh, kT0);
            if (!p.empty()) book->learn(p, ph, kT0);
        };
    };
    alpha.setSessionCallsignsCallback(hook(sa));
    bravo.setSessionCallsignsCallback(hook(sb));
    Channel ch(alpha, bravo);
    check(alpha.connect("VK2XYZ"), "ALPHA calls");
    ch.run(10);
    check(alpha.isConnected() && bravo.isConnected(), "connected");
    check(sa.calls == 1 && sa.local == "VE2ABC" && sa.local_hash == v2::hashCallsign("VE2ABC") &&
              sa.peer == "VK2XYZ" && sa.peer_hash == v2::hashCallsign("VK2XYZ"),
          "the initiator: its own callsign, the peer's as its CONNECT_ACK named it");
    check(sb.calls == 1 && sb.local == "VK2XYZ" && sb.peer == "VE2ABC" &&
              sb.peer_hash == v2::hashCallsign("VE2ABC"),
          "the responder: its own callsign, the peer's as its CONNECT named it");
    check(book->size() == 2 && book->nameFor(v2::hashCallsign("VE2ABC")) == "VE2ABC" &&
              book->nameFor(v2::hashCallsign("VK2XYZ")) == "VK2XYZ",
          "both learned");
}

}  // namespace

int main() {
    testLearn();
    testAmbiguous();
    testLongCallsigns();
    testHostileFile();
    testRoundTrip();
    testEviction();
    testWriter();
    testUtc();
    testSessionCallsigns();
    std::printf("\n%s: %d failure(s)\n", failures == 0 ? "PASS" : "FAIL", failures);
    return failures == 0 ? 0 : 1;
}
