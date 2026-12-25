#include "app/frequency.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <vector>

namespace ultra::app {

namespace {

constexpr std::int64_t kLowest = 30'000;
constexpr std::int64_t kHighest = 30'000'000'000;

bool isDigit(char c) {
    return c >= '0' && c <= '9';
}

// The digits between points or commas; none when anything else is there.
std::optional<std::vector<std::string>> groupsOf(std::string_view text) {
    std::vector<std::string> groups(1);
    for (const char c : text) {
        if (isDigit(c))
            groups.back() += c;
        else if (c == '.' || c == ',')
            groups.emplace_back();
        else if (c != ' ')
            return std::nullopt;
    }
    const bool whole = std::ranges::none_of(groups, &std::string::empty);
    return whole ? std::optional(groups) : std::nullopt;
}

// `digits` in `unit` Hz, `after` those past the point. None past eleven digits, which no radio has.
std::optional<std::int64_t> valueOf(const std::string& digits, const std::string& after,
                                    std::int64_t unit) {
    if (digits.size() + after.size() > 11) return std::nullopt;
    const double value = std::stod(digits + "." + after + "0");
    return static_cast<std::int64_t>(std::llround(value * static_cast<double>(unit)));
}

std::optional<std::int64_t> hertzOf(const std::vector<std::string>& groups) {
    constexpr std::int64_t kMega = 1'000'000;
    constexpr std::int64_t kKilo = 1'000;
    const std::string& first = groups.front();
    // More than three digits are too many for MHz here, and more than six for kHz.
    const std::int64_t unit = first.size() <= 3 ? kMega : first.size() <= 6 ? kKilo : 1;
    if (groups.size() == 1) return valueOf(first, {}, unit);
    if (groups.size() == 2) return valueOf(first, groups[1], unit);
    std::string digits;
    for (const std::string& group : groups) {
        if (&group != &first && group.size() != 3) return std::nullopt;
        digits += group;
    }
    return groups.size() == 3 ? valueOf(digits, {}, 1) : std::nullopt;
}

}  // namespace

std::string frequencyText(std::int64_t hz) {
    std::array<char, 40> text{};
    static_cast<void>(std::snprintf(
        text.data(), text.size(), "%lld.%03lld.%03lld", static_cast<long long>(hz / 1'000'000),
        static_cast<long long>(hz / 1'000 % 1'000), static_cast<long long>(hz % 1'000)));
    return text.data();
}

std::optional<std::int64_t> frequencyOf(std::string_view text) {
    const std::optional<std::vector<std::string>> groups = groupsOf(text);
    if (!groups) return std::nullopt;
    const std::optional<std::int64_t> hz = hertzOf(*groups);
    return hz && *hz >= kLowest && *hz <= kHighest ? hz : std::nullopt;
}

std::string modeText(const std::string& mode) {
    if (mode.starts_with("PKT") && mode.size() > 3) return mode.substr(3) + " Data";
    if (mode.starts_with("USBD") || mode.starts_with("LSBD")) return mode.substr(0, 3) + " Data";
    return mode;
}

bool isUpperSideband(const std::string& mode) {
    return mode.empty() || mode == "USB" || mode == "PKTUSB" || mode.starts_with("USBD");
}

}  // namespace ultra::app
