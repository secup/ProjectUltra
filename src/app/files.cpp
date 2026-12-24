#include "app/files.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <fstream>
#include <string_view>
#include <system_error>

#include "wire/data_frame.hpp"

#if defined(_WIN32)
#include <windows.h>
// After windows.h, whose types it uses.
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

std::FILE* openToWrite(const std::filesystem::path& file, bool replace) {
    std::FILE* opened = nullptr;
    return _wfopen_s(&opened, file.c_str(), replace ? L"wb" : L"wbx") == 0 ? opened : nullptr;
}
#else
std::FILE* openToWrite(const std::filesystem::path& file, bool replace) {
    return std::fopen(file.c_str(), replace ? "wb" : "wbx");
}
#endif

// The names Windows keeps for devices, whatever follows a dot.
bool isDeviceName(std::string stem) {
    stem = stem.substr(0, stem.find('.'));
    std::ranges::transform(stem, stem.begin(), [](char c) {
        return c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
    });
    constexpr std::array<std::string_view, 4> kDevices{"CON", "PRN", "AUX", "NUL"};
    if (std::ranges::find(kDevices, stem) != kDevices.end()) return true;
    return stem.size() == 4 && (stem.starts_with("COM") || stem.starts_with("LPT")) &&
           stem[3] >= '0' && stem[3] <= '9';
}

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
        error = "there is no file at \"" + pathText(file) + "\"";
        return std::nullopt;
    }
    const std::uintmax_t size = std::filesystem::file_size(file, refused);
    if (!refused && size > wire::kStreamLimit) {
        error = "it is too large to send";
        return std::nullopt;
    }
    std::ifstream in(file, std::ios::binary);
    std::vector<std::uint8_t> bytes(refused ? 0 : static_cast<std::size_t>(size));
    in.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (refused || !in || in.gcount() != static_cast<std::streamsize>(bytes.size())) {
        error = "\"" + pathText(file) + "\" cannot be read";
        return std::nullopt;
    }
    return bytes;
}

std::string safeFileName(const std::string& name) {
    const std::size_t folder = name.find_last_of("/\\");
    std::string safe = folder == std::string::npos ? name : name.substr(folder + 1);
    std::ranges::replace_if(
        safe,
        [](char c) {
            return static_cast<unsigned char>(c) < 0x20U || c == 0x7F ||
                   std::string_view(":*?\"<>|").find(c) != std::string_view::npos;
        },
        '_');
    // A leading dot hides the file, and Windows drops dots and spaces at the end.
    safe.erase(0, std::min(safe.find_first_not_of(". "), safe.size()));
    safe.erase(safe.find_last_not_of(". ") + 1);
    if (safe.empty()) return "received";
    return isDeviceName(safe) ? "_" + safe : safe;
}

Saved saveReceived(const std::filesystem::path& file, std::span<const std::uint8_t> bytes,
                   Existing existing, std::string& error) {
    std::FILE* const out = openToWrite(file, existing == Existing::Replace);
    if (out == nullptr) {
        std::error_code ignored;
        const bool there = std::filesystem::exists(file, ignored);
        error = "\"" + pathText(file) + "\" " + (there ? "already exists" : "cannot be written");
        return there && existing == Existing::Refuse ? Saved::Exists : Saved::Failed;
    }
    const bool written = std::fwrite(bytes.data(), 1, bytes.size(), out) == bytes.size();
    if (std::fclose(out) == 0 && written) return Saved::Yes;
    error = "\"" + pathText(file) + "\" was not written whole";
    return Saved::Failed;
}

}  // namespace ultra::app
