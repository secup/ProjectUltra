#include "app/shown_text.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <optional>

#include "app/words.hpp"

namespace ultra::app {

namespace {

struct Character {
    char32_t code;
    std::size_t bytes;
};

// The UTF-8 character `text` starts with; none where it starts with something else. An overlong
// form, a surrogate and a code past Unicode's last are something else.
std::optional<Character> firstOf(std::span<const std::uint8_t> text) {
    const std::uint8_t first = text.front();
    if (first < 0x80U) return Character{.code = first, .bytes = 1};
    std::size_t bytes = 0;
    if (first >= 0xC2U && first <= 0xDFU) bytes = 2;
    if (first >= 0xE0U && first <= 0xEFU) bytes = 3;
    if (first >= 0xF0U && first <= 0xF4U) bytes = 4;
    if (bytes == 0 || text.size() < bytes) return std::nullopt;
    char32_t code = first & (0x7FU >> bytes);
    for (const std::uint8_t next : text.subspan(1, bytes - 1)) {
        if ((next & 0xC0U) != 0x80U) return std::nullopt;
        code = (code << 6U) | (next & 0x3FU);
    }
    constexpr std::array<char32_t, 5> kFirstOfLength{0, 0, 0x80, 0x800, 0x10000};
    if (code < kFirstOfLength.at(bytes) || code > 0x10FFFF || (code >= 0xD800 && code <= 0xDFFF))
        return std::nullopt;
    return Character{.code = code, .bytes = bytes};
}

bool isPlain(char32_t code) {
    if (code == U'\t' || code == U'\n') return true;
    if (code < 0x20 || (code >= 0x7F && code < 0xA0)) return false;
    const bool turns = code == 0x061C || code == 0x200E || code == 0x200F ||
                       (code >= 0x202A && code <= 0x202E) || (code >= 0x2066 && code <= 0x2069);
    return !turns;
}

bool endsLine(std::span<const std::uint8_t> text) {
    return text.size() > 1 && text[0] == '\r' && text[1] == '\n';
}

std::string escaped(const char* format, unsigned value) {
    std::array<char, 16> text{};
    static_cast<void>(std::snprintf(text.data(), text.size(), format, value));
    return text.data();
}

}  // namespace

bool isText(std::span<const std::uint8_t> bytes) {
    while (!bytes.empty()) {
        const std::optional<Character> next = firstOf(bytes);
        if (!next || (!isPlain(next->code) && !endsLine(bytes))) return false;
        bytes = bytes.subspan(next->bytes);
    }
    return true;
}

std::string shownText(std::span<const std::uint8_t> bytes, std::size_t limit) {
    const std::size_t whole = bytes.size();
    std::string shown;
    std::size_t taken = 0;
    while (taken < whole) {
        const std::span<const std::uint8_t> rest = bytes.subspan(taken);
        const std::optional<Character> next = firstOf(rest);
        const std::size_t size = next ? next->bytes : 1;
        if (taken + size > limit) break;
        taken += size;
        if (!next)
            shown += escaped("\\x%02X", rest.front());
        else if (isPlain(next->code))
            shown.append(rest.begin(), rest.begin() + static_cast<std::ptrdiff_t>(size));
        else if (!endsLine(rest))  // its line feed follows
            shown += escaped(next->code < 0x100 ? "\\x%02X" : "\\u%04X",
                             static_cast<unsigned>(next->code));
    }
    if (taken < whole)
        shown += "\n... the first " + sizeText(taken) + " of " + sizeText(whole) + " are shown";
    return shown;
}

}  // namespace ultra::app
