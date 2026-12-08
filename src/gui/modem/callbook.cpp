// callbook.cpp - remembered callsigns (callbook.hpp).

#include "gui/modem/callbook.hpp"

#include "gui/modem/monitor_utc.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/logging.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <system_error>

namespace ultra {
namespace gui {

namespace fs = std::filesystem;

namespace {

int64_t daysFromCivil(int64_t y, int64_t m, int64_t d) {
    y -= m <= 2 ? 1 : 0;
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const int64_t yoe = y - era * 400;
    const int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

bool digits(std::string_view s, size_t at, size_t n, int& out) {
    out = 0;
    for (size_t i = at; i < at + n; ++i) {
        if (s[i] < '0' || s[i] > '9') return false;
        out = out * 10 + (s[i] - '0');
    }
    return true;
}

// Reads at most Callbook::kMaxFileBytes of `path`, cut after its last whole line. A missing file is
// empty text; anything but a regular file (a directory, a FIFO that would block, a device) is an error.
bool readBounded(const std::string& path, std::string& text, bool& truncated, bool& exists) {
    text.clear();
    truncated = false;
    exists = false;
    std::error_code ec;
    const fs::file_status st = fs::status(path, ec);
    if (ec || !fs::exists(st)) return true;
    exists = true;
    if (!fs::is_regular_file(st)) return false;
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    text.resize(Callbook::kMaxFileBytes + 1);
    in.read(text.data(), static_cast<std::streamsize>(text.size()));
    text.resize(static_cast<size_t>(in.gcount()));
    if (text.size() > Callbook::kMaxFileBytes) {
        truncated = true;
        text.resize(Callbook::kMaxFileBytes);
        const size_t last_nl = text.rfind('\n');
        text.resize(last_nl == std::string::npos ? 0 : last_nl + 1);
    }
    return true;
}

}  // namespace

std::string Callbook::normalize(std::string_view call) {
    if (call.size() < kMinCallsignChars || call.size() > kMaxCallsignChars) return {};
    std::string out;
    out.reserve(call.size());
    for (char c : call) {
        const auto u = static_cast<unsigned char>(c);
        if (u >= 'a' && u <= 'z') {
            out += static_cast<char>(u - 'a' + 'A');
        } else if ((u >= 'A' && u <= 'Z') || (u >= '0' && u <= '9') || u == '/' || u == '-') {
            out += c;
        } else {
            return {};  // a control, a space, a bidi or any other byte: not a callsign
        }
    }
    return out;
}

bool Callbook::learn(std::string_view call, uint32_t hash, int64_t utc_ms) {
    const std::string c = normalize(call);
    if (c.empty() || protocol::v2::hashCallsign(c) != (hash & 0xFFFFFFu)) return false;
    // What the file's four-digit year can hold (a clock set wildly wrong is still a time).
    constexpr int64_t kLastFormattableMs = 253402300799000;  // 9999-12-31T23:59:59Z
    const int64_t t = std::clamp<int64_t>(utc_ms, 0, kLastFormattableMs);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!putLocked(c, t)) return false;
    dirty_ = true;
    return true;
}

bool Callbook::putLocked(const std::string& call, int64_t utc_ms) {
    auto it = entries_.find(call);
    if (it != entries_.end()) {
        if (utc_ms <= it->second.last_utc_ms) return false;
        by_age_.erase({it->second.last_utc_ms, call});
        it->second.last_utc_ms = utc_ms;
        by_age_.insert({utc_ms, call});
        return true;
    }
    if (entries_.size() >= kMaxEntries) {
        // The least recently heard goes ((time, callsign) order: the kept set never depends on the
        // order entries arrived in); one heard longer ago than every entry kept is not kept.
        const auto oldest = *by_age_.begin();
        if (std::make_pair(utc_ms, call) < oldest) return false;
        eraseLocked(oldest.second);
    }
    const uint32_t hash = protocol::v2::hashCallsign(call);
    entries_[call] = Entry{utc_ms, hash};
    by_age_.insert({utc_ms, call});
    by_hash_[hash].push_back(call);
    return true;
}

void Callbook::eraseLocked(const std::string& call) {
    auto it = entries_.find(call);
    if (it == entries_.end()) return;
    by_age_.erase({it->second.last_utc_ms, call});
    auto h = by_hash_.find(it->second.hash);
    if (h != by_hash_.end()) {
        h->second.erase(std::remove(h->second.begin(), h->second.end(), call), h->second.end());
        if (h->second.empty()) by_hash_.erase(h);
    }
    entries_.erase(it);
}

std::string Callbook::nameFor(uint32_t hash) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = by_hash_.find(hash & 0xFFFFFFu);
    if (it == by_hash_.end() || it->second.size() != 1) return {};
    return it->second.front();
}

size_t Callbook::size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return entries_.size();
}

bool Callbook::dirty() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dirty_;
}

std::string Callbook::formatUtc(int64_t utc_ms) {
    const UtcFields f = utcFields(std::max<int64_t>(0, utc_ms));
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ", f.year, f.month, f.day,
                  f.hour, f.minute, f.second);
    return buf;
}

bool Callbook::parseUtc(std::string_view s, int64_t& utc_ms) {
    // YYYY-MM-DDTHH:MM:SSZ, nothing else.
    if (s.size() != 20 || s[4] != '-' || s[7] != '-' || s[10] != 'T' || s[13] != ':' ||
        s[16] != ':' || s[19] != 'Z') {
        return false;
    }
    int y = 0, mo = 0, d = 0, h = 0, mi = 0, se = 0;
    if (!digits(s, 0, 4, y) || !digits(s, 5, 2, mo) || !digits(s, 8, 2, d) || !digits(s, 11, 2, h) ||
        !digits(s, 14, 2, mi) || !digits(s, 17, 2, se)) {
        return false;
    }
    if (y < 1970 || mo < 1 || mo > 12 || d < 1 || h > 23 || mi > 59 || se > 59) return false;
    static constexpr int kDays[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    const bool leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    if (d > kDays[mo - 1] + (mo == 2 && leap ? 1 : 0)) return false;
    utc_ms = ((daysFromCivil(y, mo, d) * 24 + h) * 60 + mi) * 60000 + int64_t{se} * 1000;
    return true;
}

std::string Callbook::text() const {
    std::vector<std::pair<int64_t, std::string>> rows;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        rows.assign(by_age_.rbegin(), by_age_.rend());
    }
    std::string out =
        "# ProjectUltra callbook: callsigns this station heard name themselves (a CONNECT or\n"
        "# CONNECT_ACK whose callsign hashes to the address it came from). One per line:\n"
        "# CALLSIGN LAST-HEARD-UTC. Kept on this computer only; lines in any other form are ignored.\n";
    out.reserve(out.size() + rows.size() * 32);
    for (const auto& [t, call] : rows) out += call + " " + formatUtc(t) + "\n";
    return out;
}

Callbook::LoadStats Callbook::mergeText(std::string_view text) {
    LoadStats st;
    std::lock_guard<std::mutex> lock(mutex_);
    size_t pos = 0;
    while (pos < text.size()) {
        const size_t nl = text.find('\n', pos);
        std::string_view line =
            text.substr(pos, nl == std::string_view::npos ? std::string_view::npos : nl - pos);
        pos = nl == std::string_view::npos ? text.size() : nl + 1;
        if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
        if (line.empty() || line.front() == '#') continue;
        // CALLSIGN, one space, the time: every other line is not an entry.
        const size_t sp = line.find(' ');
        int64_t t = 0;
        if (line.size() > kMaxLineBytes || sp == std::string_view::npos ||
            normalize(line.substr(0, sp)) != line.substr(0, sp) || !parseUtc(line.substr(sp + 1), t)) {
            ++st.rejected;
            continue;
        }
        ++st.accepted;
        putLocked(std::string(line.substr(0, sp)), t);
    }
    return st;
}

Callbook::LoadStats Callbook::load(const std::string& path) {
    std::string text;
    bool truncated = false, exists = false;
    if (!readBounded(path, text, truncated, exists)) {
        LoadStats st;
        st.ok = false;
        return st;
    }
    LoadStats st = mergeText(text);
    st.truncated = truncated;
    return st;
}

bool Callbook::save(const std::string& path, std::string* error) {
    auto fail = [&](const std::string& why) {
        std::lock_guard<std::mutex> lock(mutex_);
        dirty_ = true;  // written next time
        if (error) *error = why;
        return false;
    };
    if (path.empty()) return fail("no path");
    // What another station process on this computer wrote meanwhile is kept (merged in first).
    load(path);
    {
        // Cleared before the snapshot: a callsign learned from here on is in this write, the next, or
        // both - never in neither.
        std::lock_guard<std::mutex> lock(mutex_);
        dirty_ = false;
    }
    const std::string body = text();
    std::error_code ec;
    const fs::path target(path);
    if (target.has_parent_path()) fs::create_directories(target.parent_path(), ec);
    // A name of its own: two processes saving at once never write into one temporary file.
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const size_t tid = std::hash<std::thread::id>{}(std::this_thread::get_id());
    const fs::path tmp = target.string() + ".tmp" + std::to_string(stamp & 0xFFFFFF) + "-" +
                         std::to_string(tid & 0xFFFF);
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) return fail("cannot create the temporary file");
        out.write(body.data(), static_cast<std::streamsize>(body.size()));
        out.flush();
        if (!out.good()) {
            out.close();
            fs::remove(tmp, ec);
            return fail("write failed");
        }
    }
    fs::rename(tmp, target, ec);  // atomic replace (POSIX rename; MoveFileEx REPLACE_EXISTING)
    if (ec) {
        std::error_code ec2;
        fs::remove(tmp, ec2);
        return fail("rename failed: " + ec.message());
    }
    return true;
}

std::string Callbook::pathBeside(const std::string& settings_path) {
    const fs::path p(settings_path);
    return (p.has_parent_path() ? p.parent_path() / "callbook.txt" : fs::path("callbook.txt")).string();
}

std::string Callbook::defaultTncPath() {
    auto nonEmpty = [](const char* v) { return v != nullptr && v[0] != '\0'; };
#ifdef _WIN32
    if (const char* appdata = std::getenv("APPDATA"); nonEmpty(appdata)) {
        return (fs::path(appdata) / "ultra_tnc" / "callbook.txt").string();
    }
#endif
    if (const char* xdg = std::getenv("XDG_CONFIG_HOME"); nonEmpty(xdg)) {
        return (fs::path(xdg) / "ultra_tnc" / "callbook.txt").string();
    }
    if (const char* home = std::getenv("HOME"); nonEmpty(home)) {
        return (fs::path(home) / ".config" / "ultra_tnc" / "callbook.txt").string();
    }
    if (const char* profile = std::getenv("USERPROFILE"); nonEmpty(profile)) {
        return (fs::path(profile) / ".config" / "ultra_tnc" / "callbook.txt").string();
    }
    return {};  // no home: nothing is remembered
}

// ============================================================================
// CallbookWriter
// ============================================================================

CallbookWriter::~CallbookWriter() {
    if (thread_.joinable()) thread_.join();
}

void CallbookWriter::attach(std::shared_ptr<Callbook> book, std::string path) {
    if (thread_.joinable()) thread_.join();
    busy_.store(false, std::memory_order_release);
    book_ = std::move(book);
    path_ = path == "none" ? std::string() : std::move(path);
}

void CallbookWriter::saveIfDirty() {
    if (!book_ || path_.empty() || busy_.load(std::memory_order_acquire) || !book_->dirty()) return;
    if (thread_.joinable()) thread_.join();  // the last write has finished (not busy): at once
    busy_.store(true, std::memory_order_release);
    thread_ = std::thread([this, book = book_, path = path_] {
        std::string error;
        if (!book->save(path, &error)) {
            LOG_MODEM(WARN, "Callbook: not saved (%s)", error.c_str());
        }
        busy_.store(false, std::memory_order_release);
    });
}

void CallbookWriter::flush() {
    if (thread_.joinable()) thread_.join();
    busy_.store(false, std::memory_order_release);
    if (!book_ || path_.empty() || !book_->dirty()) return;
    std::string error;
    if (!book_->save(path_, &error)) LOG_MODEM(WARN, "Callbook: not saved (%s)", error.c_str());
}

}  // namespace gui
}  // namespace ultra
