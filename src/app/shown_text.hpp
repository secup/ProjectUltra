#pragma once

// Content others sent, as text that is safe to show: nothing in it can move a cursor, turn the
// direction of what follows or pass for another character.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace ultra::app {

// What a window or a file shows of one item at most.
inline constexpr std::size_t kMostShownBytes = std::size_t{64} << 10U;

// What `text`, not empty, starts with: a UTF-8 character, or a byte that is none.
struct Character {
    std::size_t bytes = 1;
    std::optional<char32_t> code{};  // none: no UTF-8
    // It stands for itself where it is shown: no control character but a tab and a line feed, and
    // none that turns the writing's direction.
    bool plain() const;
};
Character firstCharacter(std::span<const std::uint8_t> text);

// The most bytes of `text` up to `limit` that split no character and no line end.
std::size_t cutAt(std::span<const std::uint8_t> text, std::size_t limit);

std::span<const std::uint8_t> bytesOf(std::string_view text);

// Whether it is text: UTF-8 with no control character but tabs and line ends.
bool isText(std::span<const std::uint8_t> bytes);

// Its characters, tabs and line ends; any other control character, one that turns the writing's
// direction and any byte that is no UTF-8 stand as "\x1B" or "\u202E".
std::string writtenOut(std::span<const std::uint8_t> bytes);
// The same of `limit` bytes at most; where it is cut, a line says of how many.
std::string shownText(std::span<const std::uint8_t> bytes, std::size_t limit = kMostShownBytes);

}  // namespace ultra::app
