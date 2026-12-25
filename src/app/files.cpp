#include "app/files.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <fstream>
#include <random>
#include <string_view>
#include <system_error>

#include "app/shown_text.hpp"
#include "wire/data_frame.hpp"

#if defined(_WIN32)
#include <windows.h>
// After windows.h, whose types they use.
#include <io.h>
#include <objbase.h>
#include <shlobj.h>
#else
#include <pwd.h>
#include <unistd.h>
#endif

namespace ultra::app {

namespace {

#if defined(_WIN32)
std::filesystem::path knownFolder(const KNOWNFOLDERID& id) {
    PWSTR text = nullptr;
    std::filesystem::path folder;
    if (SHGetKnownFolderPath(id, KF_FLAG_DEFAULT, nullptr, &text) == S_OK) folder = text;
    CoTaskMemFree(text);
    return folder;
}

// Never one that is there already, even one made this instant.
std::FILE* openNew(const std::filesystem::path& file) {
    std::FILE* opened = nullptr;
    return _wfopen_s(&opened, file.c_str(), L"wbx") == 0 ? opened : nullptr;
}

bool onDisk(std::FILE* file) {
    return std::fflush(file) == 0 && _commit(_fileno(file)) == 0;
}
#else
// Never one that is there already, even one made this instant.
std::FILE* openNew(const std::filesystem::path& file) {
    return std::fopen(file.c_str(), "wbx");
}

bool onDisk(std::FILE* file) {
    return std::fflush(file) == 0 && fsync(fileno(file)) == 0;
}
#endif

// A name in `file`'s folder that no other save uses.
std::filesystem::path unusedBeside(const std::filesystem::path& file) {
    std::random_device chance;
    return file.parent_path() /
           (".ultra-" + std::to_string(chance()) + "-" + std::to_string(chance()) + ".part");
}

// The names Windows keeps for devices, whatever follows a dot and with spaces before it.
bool isDeviceName(std::string stem) {
    stem = stem.substr(0, stem.find('.'));
    stem.erase(stem.find_last_not_of(' ') + 1);
    std::ranges::transform(stem, stem.begin(), [](char c) {
        return c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
    });
    constexpr std::array<std::string_view, 7> kDevices{"CON",    "PRN",     "AUX",   "NUL",
                                                       "CONIN$", "CONOUT$", "CLOCK$"};
    if (std::ranges::find(kDevices, stem) != kDevices.end()) return true;
    if (!stem.starts_with("COM") && !stem.starts_with("LPT")) return false;
    // A port's number, also as the raised digits of Latin-1.
    constexpr std::array<std::string_view, 3> kRaised{"\xC2\xB9", "\xC2\xB2", "\xC2\xB3"};
    const std::string number = stem.substr(3);
    return (number.size() == 1 && number[0] >= '0' && number[0] <= '9') ||
           std::ranges::find(kRaised, number) != kRaised.end();
}

// The longest file name the usual systems take, in bytes; Windows counts no more than those.
constexpr std::size_t kLongestName = 255;

// `name` with `tail` in front of its ending, cut there to what a system takes. An ending that
// leaves no room for more is cut like the rest.
std::string withTail(const std::string& name, const std::string& tail) {
    const std::size_t dot = name.find_last_of('.');
    std::string ending = dot == std::string::npos || dot == 0 ? "" : name.substr(dot);
    if (ending.size() + tail.size() >= kLongestName) ending.clear();
    const std::string stem = name.substr(0, name.size() - ending.size());
    const std::size_t room = kLongestName - ending.size() - tail.size();
    return stem.substr(0, cutAt(bytesOf(stem), room)) + tail + ending;
}

// What Windows, macOS and Linux desktops start, install or mount, run a script or a macro from, or
// follow elsewhere, when it is opened. Office's own old formats can hold macros too.
constexpr std::array kProgramEndings = std::to_array<std::string_view>(
    {"accda",        "accdb",       "accde",      "accdr",       "action",
     "ade",          "adp",         "apk",        "app",         "appimage",
     "appinstaller", "application", "appref-ms",  "appx",        "appxbundle",
     "bash",         "bat",         "cdxml",      "chm",         "cmd",
     "com",          "command",     "cpl",        "csh",         "deb",
     "desktop",      "diagcab",     "dll",        "dmg",         "doc",
     "docm",         "dot",         "dotm",       "exe",         "fileloc",
     "fish",         "flatpak",     "flatpakref", "flatpakrepo", "gadget",
     "hlp",          "hta",         "img",        "inetloc",     "inf",
     "ins",          "iqy",         "iso",        "isp",         "jar",
     "jnlp",         "js",          "jse",        "ksh",         "library-ms",
     "lnk",          "mda",         "mdb",        "mde",         "mobileconfig",
     "mpkg",         "msc",         "msh",        "msi",         "msix",
     "msixbundle",   "msp",         "mst",        "msu",         "ocx",
     "out",          "pif",         "pkg",        "pl",          "pot",
     "potm",         "ppa",         "ppam",       "pps",         "ppsm",
     "ppt",          "pptm",        "ps1",        "ps1xml",      "psc1",
     "psd1",         "psm1",        "py",         "pyc",         "pyw",
     "pyz",          "pyzw",        "rb",         "rdp",         "reg",
     "rpm",          "run",         "scf",        "scpt",        "scptd",
     "scr",          "sct",         "search-ms",  "service",     "settingcontent-ms",
     "sh",           "shb",         "shs",        "sldm",        "slk",
     "snap",         "sys",         "terminal",   "theme",       "themepack",
     "tool",         "url",         "vb",         "vbe",         "vbs",
     "vhd",          "vhdx",        "webloc",     "website",     "workflow",
     "ws",           "wsc",         "wsf",        "wsh",         "xbap",
     "xla",          "xlam",        "xll",        "xls",         "xlsb",
     "xlsm",         "xlt",         "xltm",       "zsh"});
static_assert(std::ranges::is_sorted(kProgramEndings));

}  // namespace

std::filesystem::path pathOf(const std::string& utf8) {
    return {std::u8string(utf8.begin(), utf8.end())};
}

std::string pathText(const std::filesystem::path& path) {
    const std::u8string text = path.u8string();
    return {text.begin(), text.end()};
}

std::filesystem::path homeFolder() {
#if defined(_WIN32)
    return knownFolder(FOLDERID_Profile);
#else
    const passwd* const user = getpwuid(getuid());
    return user != nullptr && user->pw_dir != nullptr ? user->pw_dir : "";
#endif
}

std::filesystem::path settingsFolder() {
#if defined(_WIN32)
    const std::filesystem::path base = knownFolder(FOLDERID_RoamingAppData);
#elif defined(__APPLE__)
    const std::filesystem::path base = homeFolder() / "Library" / "Application Support";
#else
    const std::filesystem::path base = homeFolder() / ".config";
#endif
    return base.is_absolute() ? base / "ProjectUltra" : std::filesystem::path{};
}

std::optional<std::vector<std::uint8_t>> readToSend(const std::filesystem::path& file,
                                                    std::string& error) {
    std::error_code refused;
    if (!std::filesystem::is_regular_file(file, refused)) {
        error = "file not found: \"" + pathText(file) + "\"";
        return std::nullopt;
    }
    const std::uintmax_t size = std::filesystem::file_size(file, refused);
    if (!refused && size > wire::kStreamLimit) {
        error = "too large to send";
        return std::nullopt;
    }
    std::ifstream in(file, std::ios::binary);
    std::vector<std::uint8_t> bytes(refused ? 0 : static_cast<std::size_t>(size));
    in.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (refused || !in || in.gcount() != static_cast<std::streamsize>(bytes.size())) {
        error = "cannot read \"" + pathText(file) + "\"";
        return std::nullopt;
    }
    return bytes;
}

std::string safeFileName(const std::string& name) {
    const std::size_t folder = name.find_last_of("/\\");
    const std::string last = folder == std::string::npos ? name : name.substr(folder + 1);
    std::string safe;
    for (std::size_t at = 0; at < last.size();) {
        const Character next = firstCharacter(bytesOf(last).subspan(at));
        const bool refused = !next.plain() || static_cast<unsigned char>(last[at]) < 0x20U ||
                             std::string_view(":*?\"<>|").find(last[at]) != std::string_view::npos;
        safe += refused ? "_" : last.substr(at, next.bytes);
        at += next.bytes;
    }
    // A leading dot hides the file, and Windows drops dots and spaces at the end.
    safe.erase(0, std::min(safe.find_first_not_of(". "), safe.size()));
    safe.erase(safe.find_last_not_of(". ") + 1);
    if (safe.empty()) return "received";
    return withTail(isDeviceName(safe) ? "_" + safe : safe, "");
}

bool namesProgram(const std::string& name) {
    const std::string safe = safeFileName(name);  // as it would be saved
    const std::size_t dot = safe.find_last_of('.');
    if (dot == std::string::npos) return false;
    std::string ending = safe.substr(dot + 1);
    std::ranges::transform(ending, ending.begin(), [](char c) {
        return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
    });
    return std::ranges::binary_search(kProgramEndings, std::string_view(ending));
}

std::filesystem::path numberedPath(const std::filesystem::path& file, std::size_t number) {
    if (number == 1) return file;
    const std::string tail = " (" + std::to_string(number) + ")";
    return file.parent_path() / pathOf(withTail(pathText(file.filename()), tail));
}

std::optional<std::filesystem::path> keepAside(const std::filesystem::path& file,
                                               std::string& error) {
    std::error_code refused;
    std::size_t number = 2;
    while (std::filesystem::exists(numberedPath(file, number), refused))
        ++number;
    std::filesystem::path aside = numberedPath(file, number);
    if (!refused) std::filesystem::rename(file, aside, refused);
    if (!refused) return aside;
    error = "cannot rename \"" + pathText(file) + "\"";
    return std::nullopt;
}

Saved saveWhole(const std::filesystem::path& file, std::span<const std::uint8_t> bytes,
                Existing existing, std::string& error) {
    const bool replace = existing == Existing::Replace;
    const std::filesystem::path written = replace ? unusedBeside(file) : file;
    std::FILE* const out = openNew(written);
    if (out == nullptr) {
        std::error_code ignored;
        const bool there = !replace && std::filesystem::exists(file, ignored);
        error = "\"" + pathText(file) + "\" " + (there ? "already exists" : "cannot be written");
        return there ? Saved::Exists : Saved::Failed;
    }
    bool whole = std::fwrite(bytes.data(), 1, bytes.size(), out) == bytes.size() && onDisk(out);
    whole = std::fclose(out) == 0 && whole;
    std::error_code refused;
    if (whole && replace) std::filesystem::rename(written, file, refused);
    if (whole && !refused) return Saved::Yes;
    error =
        "\"" + pathText(file) + "\" " + (whole ? "cannot be replaced" : "was not written whole");
    std::filesystem::remove(written, refused);
    return Saved::Failed;
}

}  // namespace ultra::app
