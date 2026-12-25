#pragma once

// An operator's number, from a command line or a settings file: the text parses whole, or not at
// all.

#include <cctype>
#include <cmath>
#include <locale>
#include <optional>
#include <sstream>
#include <string>

namespace ultra {

// The whole text as a finite number; none otherwise. A stream in the classic locale, not
// from_chars (Apple's libc++ has none for floating point) nor strtod (it follows the process's
// locale, which a window library may set: "0.5" must not read as 0).
inline std::optional<double> parseNumber(const std::string& text) {
    if (text.empty() || std::isspace(static_cast<unsigned char>(text.front())) != 0)
        return std::nullopt;
    std::istringstream stream(text);
    stream.imbue(std::locale::classic());
    double value = 0.0;
    stream >> value;
    if (stream.fail() || stream.peek() != std::istringstream::traits_type::eof() ||
        !std::isfinite(value))
        return std::nullopt;
    return value;
}

}  // namespace ultra
