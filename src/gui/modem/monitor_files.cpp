// monitor_files.cpp - intercepted files on disk (monitor_files.hpp).

#include "gui/modem/monitor_files.hpp"

#include "gui/modem/monitor_utc.hpp"

#include "protocol/off_air_file.hpp"
#include "ultra/display_safe.hpp"

#include <algorithm>
#include <utility>

namespace ultra {
namespace gui {

std::string interceptedStationToken(const std::string& station) {
    std::string s = (!station.empty() && station[0] == '#') ? "0x" + station.substr(1) : station;
    for (char& c : s) {
        const auto u = static_cast<unsigned char>(c);
        const bool keep = (u >= 'a' && u <= 'z') || (u >= 'A' && u <= 'Z') || (u >= '0' && u <= '9') ||
                          c == '-';
        if (!keep) c = '_';
    }
    if (s.size() > 16) s.resize(16);
    return s.empty() ? std::string("unknown") : s;
}

std::string interceptedFileName(int64_t utc_ms, const std::string& from, const std::string& to,
                                const std::string& raw_name) {
    return utcFileStamp(utc_ms) + "_" + interceptedStationToken(from) + "-" +
           interceptedStationToken(to) + "_" + protocol::sanitizeOffAirFileName(raw_name);
}

bool looksLikeText(const Bytes& b) {
    if (b.empty()) return false;
    const size_t n = std::min(b.size(), kTextProbeBytes);
    size_t i = 0;
    while (i < n) {
        const uint8_t c = b[i];
        if (c < 0x80) {
            if ((c < 0x20 && c != '\t' && c != '\n' && c != '\r' && c != '\f') || c == 0x7F) {
                return false;
            }
            ++i;
            continue;
        }
        size_t len = 0;
        uint32_t cp = 0;
        uint32_t min = 0;
        if ((c & 0xE0) == 0xC0) {
            len = 2, cp = c & 0x1Fu, min = 0x80;
        } else if ((c & 0xF0) == 0xE0) {
            len = 3, cp = c & 0x0Fu, min = 0x800;
        } else if ((c & 0xF8) == 0xF0) {
            len = 4, cp = c & 0x07u, min = 0x10000;
        } else {
            return false;  // a continuation byte, or 0xF8-0xFF
        }
        if (i + len > b.size()) return false;  // the file ends inside a character
        if (i + len > n) break;                 // the probe ends inside one: fine
        for (size_t k = 1; k < len; ++k) {
            if ((b[i + k] & 0xC0) != 0x80) return false;
            cp = (cp << 6) | (b[i + k] & 0x3Fu);
        }
        if (cp < min || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) return false;
        if (cp <= 0x9F) return false;  // C1 control characters
        i += len;
    }
    return true;
}

std::string textPreview(const Bytes& b, size_t max_bytes) {
    size_t n = std::min(b.size(), max_bytes);
    while (n > 0 && n < b.size() && (b[n] & 0xC0) == 0x80) --n;  // not inside a character
    const std::string safe =
        displaySafeText(std::string_view(reinterpret_cast<const char*>(b.data()), n));
    std::string out;
    out.reserve(safe.size());
    size_t line_start = 0;
    while (line_start <= safe.size()) {
        size_t eol = safe.find('\n', line_start);
        if (eol == std::string::npos) eol = safe.size();
        size_t len = eol - line_start;
        if (len > kTextPreviewLineBytes) {
            size_t cut = kTextPreviewLineBytes;
            while (cut > 0 && (static_cast<unsigned char>(safe[line_start + cut]) & 0xC0) == 0x80) --cut;
            out.append(safe, line_start, cut);
            out += " [line cut: " + std::to_string(len - cut) + " more bytes]";
        } else {
            out.append(safe, line_start, len);
        }
        if (eol == safe.size()) break;
        out += '\n';
        line_start = eol + 1;
    }
    return out;
}

InterceptedSave writeInterceptedFile(const std::string& dir, const std::string& name,
                                     const Bytes& bytes) {
    const protocol::OffAirFileWrite w = protocol::writeOffAirFile(dir, name, bytes);
    InterceptedSave r;
    r.ok = w.ok;
    r.path = w.path;
    r.error = w.error;
    r.quarantined = w.quarantined;
    return r;
}

MonitorFileSaver::~MonitorFileSaver() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    wake_.notify_all();
    if (thread_.joinable()) thread_.join();
}

void MonitorFileSaver::save(std::string dir, std::string name, std::shared_ptr<const Bytes> bytes,
                            uint64_t tag) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        jobs_.push_back(Job{std::move(dir), std::move(name), std::move(bytes), tag});
        if (!thread_.joinable()) thread_ = std::thread(&MonitorFileSaver::run, this);
    }
    wake_.notify_one();
}

std::vector<InterceptedSave> MonitorFileSaver::poll() {
    std::vector<InterceptedSave> out;
    std::lock_guard<std::mutex> lock(mutex_);
    out.swap(done_);
    return out;
}

size_t MonitorFileSaver::pending() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return jobs_.size() + writing_;
}

void MonitorFileSaver::run() {
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;) {
        wake_.wait(lock, [this] { return stop_ || !jobs_.empty(); });
        if (jobs_.empty()) return;  // stopping, nothing left to write
        Job job = std::move(jobs_.front());
        jobs_.pop_front();
        ++writing_;
        lock.unlock();
        InterceptedSave r;
        if (job.bytes) {
            r = writeInterceptedFile(job.dir, job.name, *job.bytes);
        } else {
            r.path = job.name;
            r.error = "no bytes to write";
        }
        r.tag = job.tag;
        job.bytes.reset();
        lock.lock();
        --writing_;
        done_.push_back(std::move(r));
    }
}

}  // namespace gui
}  // namespace ultra
