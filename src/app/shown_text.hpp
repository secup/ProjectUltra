#pragma once

// Content others sent, as text that is safe to show: nothing in it can move a cursor, turn the
// direction of what follows or pass for another character.

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

namespace ultra::app {

// What a window or a file shows of one item at most.
inline constexpr std::size_t kMostShownBytes = std::size_t{64} << 10U;

// Whether it is text: UTF-8 with no control character but tabs and line ends.
bool isText(std::span<const std::uint8_t> bytes);

// Its characters, tabs and line ends; any other control character, one that turns the writing's
// direction and any byte that is no UTF-8 stand as "\x1B" or "\u202E". Cut after `limit` bytes, and
// then a line says of how many.
std::string shownText(std::span<const std::uint8_t> bytes, std::size_t limit = kMostShownBytes);

}  // namespace ultra::app
