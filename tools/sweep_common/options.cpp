#include "sweep_common/options.hpp"

#include <cctype>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <sstream>
#include <system_error>
#include <utility>

namespace ultra::sweep {

std::optional<Options> parseOptions(std::span<const std::string> args,
                                    const std::set<std::string>& known) {
    if (args.size() % 2 != 0) return std::nullopt;
    Options options;
    for (std::size_t i = 0; i < args.size(); i += 2) {
        if (args[i].rfind("--", 0) != 0) return std::nullopt;
        const std::string key = args[i].substr(2);
        if (!known.contains(key) || !options.emplace(key, args[i + 1]).second) return std::nullopt;
    }
    return options;
}

// strtod, not from_chars: Apple's libc++ has no floating-point from_chars. The tools never set a
// locale, so the decimal point is '.'.
std::optional<double> parseNumber(const std::string& text) {
    if (text.empty() || std::isspace(static_cast<unsigned char>(text.front())) != 0)
        return std::nullopt;
    char* end = nullptr;
    errno = 0;
    const double value = std::strtod(text.c_str(), &end);
    if (errno != 0 || end != text.c_str() + text.size() || !std::isfinite(value))
        return std::nullopt;
    return value;
}

std::optional<std::uint64_t> parseCount(const std::string& text) {
    std::uint64_t value = 0;
    const char* end = text.data() + text.size();
    const auto [ptr, error] = std::from_chars(text.data(), end, value);
    if (text.empty() || error != std::errc{} || ptr != end) return std::nullopt;
    return value;
}

std::optional<std::vector<std::string>> parseList(const std::string& list) {
    std::vector<std::string> items;
    std::stringstream stream(list);
    std::string item;
    while (std::getline(stream, item, ',')) {
        if (item.empty()) return std::nullopt;
        items.push_back(item);
    }
    // getline drops a trailing empty item: "1," would read as "1".
    if (items.empty() || list.back() == ',') return std::nullopt;
    return items;
}

std::optional<std::vector<double>> parseNumbers(const std::string& list) {
    const auto items = parseList(list);
    if (!items) return std::nullopt;
    std::vector<double> values;
    for (const std::string& item : *items) {
        const std::optional<double> value = parseNumber(item);
        if (!value) return std::nullopt;
        values.push_back(*value);
    }
    return values;
}

std::optional<sim::LevelProfile> parseLevelScript(const std::string& script) {
    const auto items = parseList(script);
    if (!items) return std::nullopt;
    std::vector<sim::LevelPoint> points;
    for (const std::string& item : *items) {
        const std::size_t colon = item.find(':');
        if (colon == std::string::npos) return std::nullopt;
        const std::optional<double> t_s = parseNumber(item.substr(0, colon));
        const std::optional<double> db = parseNumber(item.substr(colon + 1));
        if (!t_s || !db || *t_s < 0.0 || (!points.empty() && *t_s <= points.back().t_s))
            return std::nullopt;
        points.push_back({.t_s = *t_s, .db = *db});
    }
    return sim::LevelProfile(std::move(points));
}

}  // namespace ultra::sweep
