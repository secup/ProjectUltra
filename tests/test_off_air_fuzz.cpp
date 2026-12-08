// CTest OffAirFileFuzz (INV-OFFAIR-001, 2026-12-07): the station's receive (FileTransferController,
// GUI and TNC alike) and the monitor's interception (MonitorTraffic) under hostile FILE_START /
// FILE_DATA payloads - anyone on the frequency can send them. Deterministic (fixed seeds): the
// directed cases (a truncated FILE_START, sizes 0 / past 16 MiB / 0xFFFFFFFF, FILE_DATA before any
// FILE_START, offsets out of range, overlapping and huge, a final chunk past the size, a deflate
// bomb, a corrupt deflate stream) then random streams. Asserted: no crash (ASan / UBSan in CI: this
// test is not labelled slow), memory bounded by the declared size (the station) and by the
// monitor's stated bounds, nothing inflated past its declared size, every file written under a safe
// name inside the receive directory.

#include "gui/modem/monitor_traffic.hpp"
#include "protocol/compression.hpp"
#include "protocol/file_transfer.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/off_air_file.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/logging.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <string>
#include <system_error>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
using protocol::FileTransferController;
using protocol::PayloadType;
namespace v2 = ultra::protocol::v2;

namespace {

int failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", displaySafe(what).c_str());
    if (!ok) ++failures;
}

struct Rng {
    uint64_t s;
    uint32_t next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<uint32_t>(s >> 33);
    }
    uint32_t below(uint32_t n) { return n == 0 ? 0 : next() % n; }
};

void be32(Bytes& b, uint32_t v) {
    b.push_back(static_cast<uint8_t>(v >> 24));
    b.push_back(static_cast<uint8_t>(v >> 16));
    b.push_back(static_cast<uint8_t>(v >> 8));
    b.push_back(static_cast<uint8_t>(v));
}

Bytes fileStart(uint8_t id, uint32_t size, uint32_t crc, bool compressed, const std::string& name) {
    Bytes p{static_cast<uint8_t>(PayloadType::FILE_START),
            static_cast<uint8_t>(compressed ? protocol::FileFlags::COMPRESSED : 0)};
    be32(p, id != 0 ? (static_cast<uint32_t>(id) << 24) | (size & 0xFFFFFFu) : size);
    be32(p, crc);
    p.insert(p.end(), name.begin(), name.end());
    return p;
}

Bytes fileData(uint8_t id, uint32_t offset, const Bytes& data) {
    Bytes p{static_cast<uint8_t>(PayloadType::FILE_DATA)};
    be32(p, id != 0 ? (static_cast<uint32_t>(id) << 24) | (offset & 0xFFFFFFu) : offset);
    p.insert(p.end(), data.begin(), data.end());
    return p;
}

Bytes randomBytes(Rng& r, size_t n) {
    Bytes b(n);
    for (auto& x : b) x = static_cast<uint8_t>(r.next());
    return b;
}

std::string hostileName(Rng& r) {
    static const char* const kNames[] = {
        "../../../../etc/passwd", "..\\..\\boot.ini", "/tmp/x", "CON.txt", "invoice\xE2\x80\xAEtxt.exe",
        "a\nb\r\x1B[2J.txt", ".bashrc", "-rf", "", "\xFF\xFE\xFD", "x:y", "trail. ",
    };
    if (r.below(3) == 0) {
        std::string s;
        const uint32_t len = r.below(300);
        for (uint32_t i = 0; i < len; ++i) s.push_back(static_cast<char>(r.next()));
        return s;
    }
    return kNames[r.below(sizeof(kNames) / sizeof(kNames[0]))];
}

bool safeName(const std::string& n) {
    if (n.empty() || n[0] == '.' || n[0] == '-' || n[0] == ' ' || n.back() == ' ' ||
        n.size() > protocol::kMaxOffAirFileNameBytes + 8) {
        return false;
    }
    return std::all_of(n.begin(), n.end(), [](char c) {
        const auto u = static_cast<unsigned char>(c);
        return (u >= 'a' && u <= 'z') || (u >= 'A' && u <= 'Z') || (u >= '0' && u <= '9') || c == '.' ||
               c == '-' || c == '_' || c == ' ';
    });
}

// The station's receive holds at most its declared size twice over (assembled + ahead of a gap)
// plus the staging slack; before a FILE_START, the staging bound alone.
bool stationBounded(const FileTransferController& rx) {
    const size_t held = rx.rxHeldBytes();
    const size_t slack = FileTransferController::MAX_PRESTART_STAGE_BYTES;
    if (rx.getState() == protocol::FileTransferState::RECEIVING) {
        const size_t size = rx.getProgress().total_bytes;
        return size <= protocol::kFileTransferMaxBytes && held <= 2 * size + slack;
    }
    return held <= slack;
}

// ---------------------------------------------------------------- the station

struct Station {
    std::filesystem::path dir;
    FileTransferController rx;
    int received_ok = 0;
    int received_fail = 0;
    std::vector<std::string> paths;

    explicit Station(const std::filesystem::path& d) : dir(d) {
        rx.setReceiveDirectory(dir.string());
        rx.setReceivedCallback([this](const std::string& path, bool ok, const std::string&) {
            if (ok) {
                ++received_ok;
                paths.push_back(path);
            } else {
                ++received_fail;
            }
        });
    }
    void feed(const Bytes& p, bool more) {
        rx.processPayload(p, more);
        if (!stationBounded(rx)) bounded = false;
    }
    bool bounded = true;
};

void testStationDirected(const std::filesystem::path& base) {
    // A truncated FILE_START; a size field of 0xFFFFFFFF (the most the field can say: transfer 255,
    // 16 MiB - 1, kFileTransferMaxBytes - the 24-bit field cannot declare more); size 0.
    {
        Station s(base / "directed1");
        s.feed(Bytes{static_cast<uint8_t>(PayloadType::FILE_START), 0, 0}, true);
        check(s.rx.getState() != protocol::FileTransferState::RECEIVING, "station: a truncated FILE_START opens nothing");
        s.feed(fileStart(0, 0xFFFFFFFFu, 0, false, "huge.bin"), true);
        check(s.rx.getState() == protocol::FileTransferState::RECEIVING &&
                  s.rx.getProgress().total_bytes == protocol::kFileTransferMaxBytes && s.bounded,
              "station: a size field of 0xFFFFFFFF declares 16 MiB - 1, held bounded (" +
                  std::to_string(s.rx.rxHeldBytes()) + " bytes)");
        Rng r{3};
        for (int i = 0; i < 300; ++i) {
            s.feed(fileData(255, r.below(0x1000000), randomBytes(r, 1 + r.below(400))), true);
        }
        check(s.bounded, "station: random chunks of a 16 MiB transfer stay bounded");
        Station e(base / "directed1e");
        e.feed(fileStart(7, 0, protocol::fileCrc32(Bytes{}), false, "empty.txt"), false);
        check(e.received_ok == 1, "station: a 0-byte file completes at its FILE_START");
    }
    // FILE_DATA before any FILE_START, out of range, overlapping, past the size.
    {
        Station s(base / "directed2");
        Rng r{11};
        for (int i = 0; i < 400; ++i) s.feed(fileData(9, r.below(0xFFFFFF), randomBytes(r, 1 + r.below(200))), true);
        check(s.bounded && s.rx.rxHeldBytes() <= FileTransferController::MAX_PRESTART_STAGE_BYTES,
              "station: chunks before FILE_START stay within the staging bound (" +
                  std::to_string(s.rx.rxHeldBytes()) + " bytes)");
        const Bytes file = randomBytes(r, 3000);
        s.feed(fileStart(10, 3000, protocol::fileCrc32(file), false, "f.bin"), true);
        // Overlapping chunks ahead of a gap, many times over: never more than the size + slack.
        for (int i = 0; i < 2000; ++i) {
            const uint32_t off = 100 + r.below(2900);
            s.feed(fileData(10, off, Bytes(file.begin() + off, file.begin() + std::min<uint32_t>(3000, off + 1 + r.below(64)))), true);
            s.feed(fileData(10, 3000 + r.below(5000), randomBytes(r, 64)), true);  // past the size
        }
        check(s.bounded && s.rx.rxHeldBytes() <= 2 * 3000 + FileTransferController::MAX_PRESTART_STAGE_BYTES,
              "station: overlapping and out-of-range chunks stay bounded (" +
                  std::to_string(s.rx.rxHeldBytes()) + " bytes)");
        s.feed(fileData(10, 0, Bytes(file.begin(), file.begin() + 100)), true);
        check(s.received_ok == 1 && s.paths.size() == 1 && s.paths[0].find("f.bin") != std::string::npos,
              "station: the file still completes once its gap fills");
        // A final chunk that runs past the size: its tail is not the file's.
        const Bytes small{'h', 'e', 'l', 'l', 'o'};
        s.feed(fileStart(11, 5, protocol::fileCrc32(small), false, "small.txt"), true);
        Bytes longer = small;
        longer.insert(longer.end(), 10000, 'X');
        s.feed(fileData(11, 0, longer), false);
        check(s.received_ok == 2, "station: a final chunk past the size is cut to it, the file intact");
    }
    // A deflate bomb: 8 MiB of zeros compress to ~8 KiB; FILE_START says 20000 bytes (more than the
    // stream, so the stream is received whole and it is the inflate cap that stops it).
    {
        Station s(base / "bomb");
        const Bytes zeros(size_t{8} << 20, 0);
        const auto bomb = protocol::Compression::compress(zeros);
        check(bomb.has_value() && bomb->size() < 20000, "the bomb compresses to a few KiB");
        if (bomb) {
            s.feed(fileStart(12, 20000, 0, true, "bomb.bin"), true);
            s.feed(fileData(12, 0, *bomb), false);
            check(s.received_ok == 0 && s.received_fail == 1 && s.bounded,
                  "station: a deflate bomb fails at its declared size (never inflated past it)");
            // Declared at the most a transfer can be: inflated to that and no further.
            Station t(base / "bomb2");
            const Bytes zeros32(size_t{32} << 20, 0);
            const auto bomb32 = protocol::Compression::compress(zeros32);
            if (bomb32) {
                t.feed(fileStart(13, protocol::kFileTransferMaxBytes, 0, true, "bomb.bin"), true);
                t.feed(fileData(13, 0, *bomb32), false);
                check(t.received_fail == 1 && t.received_ok == 0, "station: a 32 MiB bomb declared 16 MiB fails");
            }
        }
        // A corrupt deflate stream.
        Station c(base / "corrupt");
        Rng r{5};
        c.feed(fileStart(14, 5000, 0, true, "c.bin"), true);
        c.feed(fileData(14, 0, randomBytes(r, 800)), false);
        check(c.received_fail == 1 && c.received_ok == 0, "station: corrupt deflate fails cleanly");
    }
}

void testStationRandom(const std::filesystem::path& base) {
    Station s(base / "random");
    Rng r{20261207};
    for (int n = 0; n < 20000; ++n) {
        const uint8_t id = static_cast<uint8_t>(r.below(6));
        switch (r.below(10)) {
            case 9:
                if (r.below(8) == 0) {
                    // A session ends (the controller is told, as Connection tells it), then a whole
                    // valid file arrives under a hostile name: it is written, safely named.
                    s.rx.cancel();
                    s.rx.beginSession();
                    const Bytes file = randomBytes(r, 1 + r.below(200));
                    s.feed(fileStart(0, static_cast<uint32_t>(file.size()), protocol::fileCrc32(file), false,
                                     hostileName(r) + "x"),
                           true);
                    s.feed(fileData(0, 0, file), false);
                    break;
                }
                [[fallthrough]];
            case 0: {
                uint32_t size = r.below(4) == 0 ? r.next() : r.below(4096);
                s.feed(fileStart(id, size, r.next(), r.below(2) == 0, hostileName(r)), true);
                break;
            }
            case 1:
                s.feed(randomBytes(r, r.below(40)), r.below(2) == 0);
                break;
            case 2: {
                Bytes p = randomBytes(r, 1 + r.below(40));
                p[0] = static_cast<uint8_t>(PayloadType::FILE_START);
                s.feed(p, true);
                break;
            }
            default:
                s.feed(fileData(id, r.below(5) == 0 ? r.next() : r.below(5000), randomBytes(r, r.below(300))),
                       r.below(8) != 0);
                break;
        }
        if (!s.bounded) break;
    }
    check(s.bounded, "station: 20000 random payloads, memory bounded throughout");
    bool names_ok = true;
    std::error_code ec;
    for (const auto& e : std::filesystem::directory_iterator(s.dir, ec)) {
        names_ok = names_ok && safeName(e.path().filename().string());
    }
    for (const auto& p : s.paths) {
        names_ok = names_ok && std::filesystem::path(p).parent_path() == s.dir;
#if defined(__APPLE__) || defined(_WIN32)
        names_ok = names_ok && protocol::hasQuarantineMark(p);  // every one marked as downloaded
#endif
    }
    check(names_ok && s.received_ok >= 50,
          "station: " + std::to_string(s.received_ok) +
              " files written, every one under a safe name in the receive directory");
}

// ---------------------------------------------------------------- the monitor

MonitorEvent heard(uint16_t seq, const Bytes& payload, uint8_t flags, const std::string& src,
                   const std::string& dst, int64_t t_ms) {
    auto df = v2::DataFrame::makeData(src, dst, seq, payload);
    df.flags = static_cast<uint8_t>(df.flags | flags);
    MonitorEvent ev;
    ev.kind = MonitorEvent::Kind::Frame;
    ev.t_ms = t_ms;
    ev.has_frame_type = true;
    ev.frame_type = v2::FrameType::DATA;
    ev.seq = seq;
    ev.from_hash = v2::hashCallsign(src);
    ev.to_hash = v2::hashCallsign(dst);
    ev.from = src;
    ev.to = dst;
    ev.frame = df.serialize();
    return ev;
}

MonitorEvent sessionEvent(MonitorEvent::Kind kind, const std::string& src, const std::string& dst) {
    MonitorEvent ev;
    ev.kind = kind;
    ev.from_hash = v2::hashCallsign(src);
    ev.to_hash = v2::hashCallsign(dst);
    ev.from = src;
    ev.to = dst;
    return ev;
}

void testMonitorRandom() {
    constexpr size_t kHeldBound = size_t{4} << 20;  // small, so the eviction path runs
    MonitorTraffic t(kHeldBound);
    Rng r{73};
    const char* const calls[] = {"ALPHA", "BRAVO", "CHARLIE"};
    bool bounded = true;
    bool inflated_ok = true;
    bool summaries_safe = true;
    size_t events = 0;
    auto take = [&](std::vector<MonitorEvent> evs) {
        for (const auto& e : evs) {
            ++events;
            if (e.file_data && (e.file_data->size() != e.file_size ||
                                e.file_data->size() > protocol::kFileTransferMaxBytes)) {
                inflated_ok = false;
            }
            if (displaySafe(e.summary) != e.summary) summaries_safe = false;
        }
    };
    uint16_t seq[3] = {0, 0, 0};
    int64_t now = 0;
    for (int n = 0; n < 30000; ++n) {
        now += 10;
        const int a = static_cast<int>(r.below(3));
        const int b = (a + 1 + static_cast<int>(r.below(2))) % 3;
        const uint8_t id = static_cast<uint8_t>(1 + r.below(5));
        Bytes payload;
        switch (r.below(12)) {
            case 0:
                take(t.onEvent(sessionEvent(MonitorEvent::Kind::SessionStart, calls[a], calls[b])));
                seq[a] = 0;
                continue;
            case 1:
                if (r.below(10) == 0) {
                    take(t.onEvent(sessionEvent(MonitorEvent::Kind::SessionEnd, calls[a], calls[b])));
                    continue;
                }
                payload = fileStart(id, r.below(4) == 0 ? r.next() : r.below(1 << 20), r.next(),
                                    r.below(2) == 0, hostileName(r));
                break;
            case 2:
                payload = randomBytes(r, 1 + r.below(64));
                break;
            default:
                payload = fileData(id, r.below(6) == 0 ? r.next() : r.below(1 << 20),
                                   randomBytes(r, 1 + r.below(400)));
                break;
        }
        const uint8_t flags = r.below(6) != 0 ? v2::Flags::MORE_FRAG : 0;
        const uint16_t s = r.below(8) == 0 ? static_cast<uint16_t>(r.next()) : seq[a]++;
        take(t.onEvent(heard(s, payload, flags, calls[a], calls[b], now)));
        if (n % 16 == 0) take(t.flushProgress(now));
        if (t.heldFileBytes() > kHeldBound + (size_t{1} << 20)) bounded = false;
    }
    take(t.closeAll(now, "end of the test"));
    check(bounded, "monitor: 30000 random frames, held file bytes within its bound throughout");
    check(t.heldFileBytes() == 0 && t.directions() == 0, "monitor: everything released at the end");
    check(inflated_ok, "monitor: no file reported past its declared size (" + std::to_string(events) +
                           " events)");
    check(summaries_safe, "monitor: every summary line is display-safe");
}

void testMonitorBomb() {
    MonitorTraffic t;
    t.onEvent(sessionEvent(MonitorEvent::Kind::SessionStart, "ALPHA", "BRAVO"));
    const Bytes zeros(size_t{8} << 20, 0);
    const auto bomb = protocol::Compression::compress(zeros);
    if (!bomb) {
        check(false, "the bomb compresses");
        return;
    }
    std::vector<MonitorEvent> evs;
    auto add = [&](std::vector<MonitorEvent> more) {
        for (auto& e : more) evs.push_back(std::move(e));
    };
    add(t.onEvent(heard(0, fileStart(3, 20000, 0, true, "bomb.bin"), v2::Flags::MORE_FRAG | v2::Flags::EPOCH_REBASE,
                        "ALPHA", "BRAVO", 0)));
    add(t.onEvent(heard(1, fileData(3, 0, *bomb), 0, "ALPHA", "BRAVO", 10)));
    add(t.flushProgress(20));
    bool failed = false;
    for (const auto& e : evs) {
        if (e.kind == MonitorEvent::Kind::FileProgress && e.file_state == MonitorEvent::FileState::Failed &&
            !e.file_data) {
            failed = true;
        }
    }
    check(failed, "monitor: a deflate bomb fails at its declared size");
    // A compressed stream whose last chunk ends past the size it declared: failed, nothing kept.
    MonitorTraffic u;
    std::vector<MonitorEvent> evs2;
    for (auto& e : u.onEvent(sessionEvent(MonitorEvent::Kind::SessionStart, "ALPHA", "BRAVO"))) evs2.push_back(e);
    for (auto& e : u.onEvent(heard(0, fileStart(4, 100, 0, true, "c.bin"), v2::Flags::MORE_FRAG | v2::Flags::EPOCH_REBASE,
                                   "ALPHA", "BRAVO", 0))) evs2.push_back(e);
    for (auto& e : u.onEvent(heard(1, fileData(4, 0, Bytes(500, 7)), 0, "ALPHA", "BRAVO", 10))) evs2.push_back(e);
    for (auto& e : u.flushProgress(20)) evs2.push_back(e);
    bool overrun = false;
    for (const auto& e : evs2) {
        if (e.kind == MonitorEvent::Kind::FileProgress && e.file_state == MonitorEvent::FileState::Failed) overrun = true;
    }
    check(overrun && u.heldFileBytes() == 0, "monitor: a compressed stream past its declared size fails");
}

}  // namespace

int main() {
    namespace fs = std::filesystem;
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const fs::path base = fs::temp_directory_path() / ("ultra_off_air_fuzz_" + std::to_string(stamp));
    // The receive paths log every dropped chunk: thousands of lines here, none of them the test's.
    setLogLevel(LogLevel::ERROR);
    testStationDirected(base);
    testStationRandom(base);
    testMonitorRandom();
    testMonitorBomb();
    std::error_code ec;
    fs::remove_all(base, ec);
    std::printf("\n%s: %d failure(s)\n", failures == 0 ? "PASS" : "FAIL", failures);
    return failures == 0 ? 0 : 1;
}
