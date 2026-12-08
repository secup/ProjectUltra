// off_air_file.cpp - a file received off the air, kept safe (off_air_file.hpp).

#include "protocol/off_air_file.hpp"

#include "ultra/display_safe.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <system_error>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#include <share.h>
#include <sys/stat.h>
#else
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#endif
#ifdef __APPLE__
#include <sys/xattr.h>
#endif

namespace ultra {
namespace protocol {

namespace {

// A space is kept (inside the name: "photo test.jpg" is its sender's name; a space is no path, device,
// hidden file or control), the rest of the allowlist is ASCII letters, digits and . - _.
bool safeNameChar(char c) {
    const auto u = static_cast<unsigned char>(c);
    return (u >= 'a' && u <= 'z') || (u >= 'A' && u <= 'Z') || (u >= '0' && u <= '9') || c == '.' ||
           c == '-' || c == '_' || c == ' ';
}

char upperAscii(char c) { return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c; }
char lowerAscii(char c) { return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c; }

// A Windows device name: the part before the first dot is CON, PRN, AUX, NUL, COM0-9 or LPT0-9
// (any case; Windows opens the device whatever the extension).
bool windowsDeviceName(const std::string& name) {
    std::string stem = name.substr(0, name.find('.'));
    while (!stem.empty() && stem.back() == ' ') stem.pop_back();  // Windows ignores them: "CON .txt"
    std::transform(stem.begin(), stem.end(), stem.begin(), upperAscii);
    if (stem == "CON" || stem == "PRN" || stem == "AUX" || stem == "NUL") return true;
    return stem.size() == 4 && (stem.compare(0, 3, "COM") == 0 || stem.compare(0, 3, "LPT") == 0) &&
           stem[3] >= '0' && stem[3] <= '9';
}

// Allowlisted ASCII kept; every other character (a whole UTF-8 sequence, or one byte that is not
// UTF-8) one '_'; runs of '.' made one, runs of ' ' made one (spaces cannot push a real extension
// out of sight: "invoice.txt<80 spaces>.exe").
std::string allowlisted(std::string_view in) {
    std::string out;
    out.reserve(in.size());
    for (size_t i = 0; i < in.size();) {
        uint32_t cp = 0;
        const size_t len = display_safe_detail::decodeUtf8(in, i, cp);
        const char k = (len == 1 && safeNameChar(in[i])) ? in[i] : '_';
        i += len == 0 ? 1 : len;
        if ((k == '.' || k == ' ') && !out.empty() && out.back() == k) continue;
        out.push_back(k);
    }
    return out;
}

// The platform's untrusted-download mark on the file just created (fd still open on POSIX).
bool markQuarantined(int fd, const std::filesystem::path& path) {
#if defined(__APPLE__)
    (void)path;
    // flags;time;agent;event-id: 0081 = downloaded (0x0001) + the flag browsers set with it; the
    // empty event id is accepted (the warning then names no origin).
    char value[64];
    std::snprintf(value, sizeof(value), "0081;%08llx;ProjectUltra;",
                  static_cast<unsigned long long>(std::time(nullptr)));
    return fsetxattr(fd, "com.apple.quarantine", value, std::strlen(value), 0, 0) == 0;
#elif defined(_WIN32)
    (void)fd;
    const std::wstring stream = path.wstring() + L":Zone.Identifier";
    FILE* f = nullptr;
    if (_wfopen_s(&f, stream.c_str(), L"wb") != 0 || f == nullptr) return false;
    static const char kZone[] = "[ZoneTransfer]\r\nZoneId=3\r\n";
    const bool wrote = std::fwrite(kZone, 1, sizeof(kZone) - 1, f) == sizeof(kZone) - 1;
    return std::fclose(f) == 0 && wrote;
#else
    (void)fd;
    (void)path;
    return false;  // no such mark on this platform: mode 0644 keeps it from running
#endif
}

// Creates `path` only if nothing is there, mode 0644, writes `data`, marks it: 0 or an errno
// (EEXIST: taken). A failed write removes the file it created.
int createExclusive(const std::filesystem::path& path, const uint8_t* data, size_t size,
                    bool& quarantined) {
    constexpr size_t kChunk = size_t{1} << 20;
    int err = 0;
    quarantined = false;
#ifdef _WIN32
    int fd = -1;
    const errno_t open_err = _wsopen_s(&fd, path.c_str(), _O_WRONLY | _O_CREAT | _O_EXCL | _O_BINARY,
                                       _SH_DENYWR, _S_IREAD | _S_IWRITE);
    if (open_err != 0) return open_err;
    for (size_t off = 0; off < size;) {
        const auto n = static_cast<unsigned>(std::min(kChunk, size - off));
        const int w = _write(fd, data + off, n);
        if (w <= 0) {
            err = errno != 0 ? errno : EIO;
            break;
        }
        off += static_cast<size_t>(w);
    }
    if (_close(fd) != 0 && err == 0) err = errno != 0 ? errno : EIO;
    if (err == 0) {
        quarantined = markQuarantined(-1, path);
    } else {
        _wunlink(path.c_str());
    }
#else
    const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
    if (fd < 0) return errno;
    for (size_t off = 0; off < size;) {
        const ssize_t w = ::write(fd, data + off, std::min(kChunk, size - off));
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) {
            err = w < 0 ? errno : EIO;
            break;
        }
        off += static_cast<size_t>(w);
    }
    if (err == 0) quarantined = markQuarantined(fd, path);
    if (::close(fd) != 0 && err == 0) err = errno;
    if (err != 0) {
        quarantined = false;
        ::unlink(path.c_str());
    }
#endif
    return err;
}

std::string errnoText(int err) {
    char buf[128] = {0};
#ifdef _WIN32
    strerror_s(buf, sizeof(buf), err);
    return buf;
#else
    return std::strerror(err);
#endif
}

}  // namespace

std::string sanitizeOffAirFileName(std::string_view raw) {
    // The basename: what follows the last path separator.
    const size_t cut = raw.find_last_of("/\\");
    std::string name = allowlisted(cut == std::string_view::npos ? raw : raw.substr(cut + 1));
    const size_t lead = name.find_first_not_of(".- ");
    name = lead == std::string::npos ? std::string() : name.substr(lead);
    if (windowsDeviceName(name)) name = "_" + name;
    if (name.size() > kMaxOffAirFileNameBytes) {
        // Keep a short extension (what the operator opens it with); cut the stem.
        const size_t dot = name.find_last_of('.');
        const size_t ext_len = dot == std::string::npos ? 0 : name.size() - dot;
        if (dot != std::string::npos && dot > 0 && ext_len <= 16) {
            name = name.substr(0, kMaxOffAirFileNameBytes - ext_len) + name.substr(dot);
        } else {
            name.resize(kMaxOffAirFileNameBytes);
        }
        name = allowlisted(name);  // the cut may have put two dots side by side
    }
    // Windows drops trailing dots and spaces (two names, one file).
    while (!name.empty() && (name.back() == '.' || name.back() == ' ')) name.pop_back();
    return name.empty() ? std::string("file") : name;
}

std::string executableFileType(std::string_view name) {
    static const char* const kTypes[] = {
        // Windows executables, installers, shortcuts, scripts and script hosts
        "exe", "scr", "com", "pif", "bat", "cmd", "ps1", "psm1", "psd1", "ps1xml", "vbs", "vbe",
        "vb", "js", "jse", "wsf", "wsh", "ws", "hta", "msi", "msp", "mst", "msc", "cpl", "dll",
        "sys", "drv", "ocx", "lnk", "url", "reg", "inf", "ins", "isp", "chm", "gadget",
        "application", "appref-ms", "xbap", "appx", "msix", "appinstaller", "library-ms",
        "settingcontent-ms", "scf", "diagcab",
        // macOS
        "app", "pkg", "mpkg", "dmg", "command", "tool", "scpt", "scptd", "applescript", "workflow",
        "action", "terminal", "dylib", "kext", "prefpane", "webloc", "inetloc", "fileloc",
        // Unix, scripts in every interpreter a desktop may run
        "sh", "bash", "zsh", "csh", "ksh", "fish", "run", "desktop", "appimage", "so", "ko", "deb",
        "rpm", "snap", "flatpakref", "py", "pyw", "pyc", "pl", "rb", "php", "lua", "tcl", "awk",
        // Java, Android, cross-platform
        "jar", "jnlp", "class", "apk", "xapk", "aab", "elf", "wasm",
        // Active content: what a browser or office suite executes on open
        "html", "htm", "xhtml", "shtml", "mht", "mhtml", "svg", "svgz", "pdf",
        "docm", "dotm", "xlsm", "xltm", "xlam", "pptm", "potm", "ppam", "sldm", "iso", "img",
        "vhd", "vhdx",
    };
    const size_t dot = name.find_last_of('.');
    if (dot == std::string_view::npos || dot + 1 >= name.size()) return {};
    std::string ext(name.substr(dot + 1));
    std::transform(ext.begin(), ext.end(), ext.begin(), lowerAscii);
    for (const char* t : kTypes) {
        if (ext == t) return "." + ext;
    }
    return {};
}

OffAirFileWrite writeOffAirFile(const std::string& dir, const std::string& name, const uint8_t* data,
                                size_t size) {
    namespace fs = std::filesystem;
    OffAirFileWrite r;
    if (name.empty() || name[0] == '.' || name.find_first_of(std::string("/\\:\0", 4)) != std::string::npos) {
        r.error = "not a safe file name";
        r.path = name;
        return r;
    }
    const fs::path folder = dir.empty() ? fs::path(".") : fs::path(dir);
    std::error_code ec;
    fs::create_directories(folder, ec);
    if (ec) {
        r.path = folder.string();
        r.error = "cannot create the directory: " + ec.message();
        return r;
    }
    const fs::path base(name);
    const std::string stem = base.stem().string();
    const std::string ext = base.extension().string();
    for (int n = 0; n <= 1000; ++n) {
        const fs::path path = folder / (n == 0 ? name : stem + "_" + std::to_string(n) + ext);
        bool quarantined = false;
        const int err = createExclusive(path, data, size, quarantined);
        r.path = path.string();
        if (err == 0) {
            r.ok = true;
            r.quarantined = quarantined;
            return r;
        }
        if (err != EEXIST) {
            r.error = errnoText(err);
            return r;
        }
    }
    r.error = "1000 files of that name are there already";
    return r;
}

bool hasQuarantineMark(const std::string& path) {
#if defined(__APPLE__)
    return getxattr(path.c_str(), "com.apple.quarantine", nullptr, 0, 0, 0) > 0;
#elif defined(_WIN32)
    const std::wstring stream = std::filesystem::path(path).wstring() + L":Zone.Identifier";
    FILE* f = nullptr;
    if (_wfopen_s(&f, stream.c_str(), L"rb") != 0 || f == nullptr) return false;
    char buf[64] = {0};
    const size_t n = std::fread(buf, 1, sizeof(buf) - 1, f);
    std::fclose(f);
    return std::string(buf, n).find("ZoneId=3") != std::string::npos;
#else
    (void)path;
    return false;
#endif
}

void OffAirSaveBudget::expire(int64_t now_ms) {
    constexpr int64_t kHourMs = 3600 * 1000;
    while (!spent_.empty() && now_ms - spent_.front().first >= kHourMs) {
        used_ -= std::min(used_, spent_.front().second);
        spent_.pop_front();
    }
}

bool OffAirSaveBudget::take(uint64_t bytes, int64_t now_ms) {
    expire(now_ms);
    if (bytes > cap_ || used_ > cap_ - bytes) return false;
    used_ += bytes;
    spent_.emplace_back(now_ms, bytes);
    return true;
}

uint64_t OffAirSaveBudget::usedInLastHour(int64_t now_ms) {
    expire(now_ms);
    return used_;
}

}  // namespace protocol
}  // namespace ultra
