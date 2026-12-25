#include "app/shown_text.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <optional>

#include "app/words.hpp"

namespace ultra::app {

namespace {

bool endsLine(std::span<const std::uint8_t> text) {
    return text.size() > 1 && text[0] == '\r' && text[1] == '\n';
}

std::string escaped(const char* format, unsigned value) {
    std::array<char, 16> text{};
    static_cast<void>(std::snprintf(text.data(), text.size(), format, value));
    return text.data();
}

}  // namespace

// An overlong form, a surrogate and a code past Unicode's last are no UTF-8.
Character firstCharacter(std::span<const std::uint8_t> text) {
    const std::uint8_t first = text.front();
    if (first < 0x80U) return {.bytes = 1, .code = first};
    std::size_t bytes = 0;
    if (first >= 0xC2U && first <= 0xDFU) bytes = 2;
    if (first >= 0xE0U && first <= 0xEFU) bytes = 3;
    if (first >= 0xF0U && first <= 0xF4U) bytes = 4;
    if (bytes == 0 || text.size() < bytes) return {};
    char32_t code = first & (0x7FU >> bytes);
    for (const std::uint8_t next : text.subspan(1, bytes - 1)) {
        if ((next & 0xC0U) != 0x80U) return {};
        code = (code << 6U) | (next & 0x3FU);
    }
    constexpr std::array<char32_t, 5> kFirstOfLength{0, 0, 0x80, 0x800, 0x10000};
    if (code < kFirstOfLength.at(bytes) || code > 0x10FFFF || (code >= 0xD800 && code <= 0xDFFF))
        return {};
    return {.bytes = bytes, .code = code};
}

bool Character::plain() const {
    if (!code) return false;
    if (*code == U'\t' || *code == U'\n') return true;
    if (*code < 0x20 || (*code >= 0x7F && *code < 0xA0)) return false;
    const bool turns = *code == 0x061C || *code == 0x200E || *code == 0x200F ||
                       (*code >= 0x202A && *code <= 0x202E) || (*code >= 0x2066 && *code <= 0x2069);
    return !turns;
}

std::span<const std::uint8_t> bytesOf(std::string_view text) {
    return {reinterpret_cast<const std::uint8_t*>(text.data()), text.size()};
}

std::size_t cutAt(std::span<const std::uint8_t> text, std::size_t limit) {
    if (text.size() <= limit) return text.size();
    // A character is four bytes at the most: past three that follow a first one it is none.
    for (std::size_t start = limit; start != 0 && limit - start < 3;) {
        --start;
        const std::size_t end = start + firstCharacter(text.subspan(start)).bytes;
        if (end > limit || (end == limit && endsLine(text.subspan(start)))) return start;
    }
    return limit;
}

bool isText(std::span<const std::uint8_t> bytes) {
    while (!bytes.empty()) {
        const Character next = firstCharacter(bytes);
        if (!next.plain() && !endsLine(bytes)) return false;
        bytes = bytes.subspan(next.bytes);
    }
    return true;
}

std::string writtenOut(std::span<const std::uint8_t> bytes) {
    std::string shown;
    while (!bytes.empty()) {
        const Character next = firstCharacter(bytes);
        if (next.plain())
            shown.append(bytes.begin(), bytes.begin() + static_cast<std::ptrdiff_t>(next.bytes));
        else if (!endsLine(bytes))  // its line feed follows
            shown += escaped(next.code.value_or(0) < 0x100 ? "\\x%02X" : "\\u%04X",
                             static_cast<unsigned>(next.code.value_or(bytes.front())));
        bytes = bytes.subspan(next.bytes);
    }
    return shown;
}

std::string shownText(std::span<const std::uint8_t> bytes, std::size_t limit) {
    const std::size_t taken = cutAt(bytes, limit);
    std::string shown = writtenOut(bytes.first(taken));
    if (taken < bytes.size())
        shown += "\n... first " + sizeText(taken) + " of " + sizeText(bytes.size()) + " shown";
    return shown;
}

}  // namespace ultra::app
