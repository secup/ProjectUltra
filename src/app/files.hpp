#pragma once

// The operator's files, for every frontend: what is read to be sent, where what was received goes,
// and where the settings live. A path in text is UTF-8 on every system.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace ultra::app {

std::filesystem::path pathOf(const std::string& utf8);
std::string pathText(const std::filesystem::path& path);

// The operator's own folder, and the settings' within the system's usual place for them; empty
// when the system names none. Neither is created here.
std::filesystem::path homeFolder();
std::filesystem::path settingsFolder();

// A file's bytes, to be sent; none, and `error`, when it cannot be read or is larger than any call
// carries (it is then not read at all).
std::optional<std::vector<std::uint8_t>> readToSend(const std::filesystem::path& file,
                                                    std::string& error);

// A name the other station gave, as one safe to save under here: no folder, no character a system
// refuses or that deceives (Character::plain), no longer than a system takes, never empty.
std::string safeFileName(const std::string& name);

// Whether a system may run a file of this name, or what is in it, when somebody opens it.
bool namesProgram(const std::string& name);

// The `number`th file of one name, side by side: "photo.jpg", "photo (2).jpg". A name too long for
// it loses its stem's end.
std::filesystem::path numberedPath(const std::filesystem::path& file, std::size_t number);
// Names a file anew beside itself, with the first number that is free. Its new path; else `error`.
std::optional<std::filesystem::path> keepAside(const std::filesystem::path& file,
                                               std::string& error);

enum class Existing : std::uint8_t { Refuse, Replace };
enum class Saved : std::uint8_t { Yes, Exists, Failed };
// Writes a file whole or not at all: a failure leaves nothing of it. One already there is left as
// it is (Exists), also one made at the same moment, unless it may be replaced; it then stays until
// the new one is on the disk. `error` says why it was not saved.
Saved saveWhole(const std::filesystem::path& file, std::span<const std::uint8_t> bytes,
                Existing existing, std::string& error);

}  // namespace ultra::app
