#include "connect_sweep/row.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <set>
#include <sstream>
#include <system_error>

namespace ultra::sweep {

double airSeconds(SampleTime at, double clock_ppm) {
    return static_cast<double>(at) / (48000.0 * (1.0 + clock_ppm * 1e-6));
}

bool passed(const RunResult& run, double timeout_s) {
    return run.connected && run.a_connects == 1 && run.b_connects == 1 &&
           run.connect_s <= timeout_s;
}

bool covered(const RunResult& run, double timeout_s) {
    const std::array<int, 2> found{run.a_found, run.b_found};
    for (std::size_t end = 0; end < found.size(); ++end) {
        if (run.readings[end].size() != static_cast<std::size_t>(found[end])) return false;
        if (passed(run, timeout_s) && found[end] == 0) return false;
    }
    return true;
}

RowSummary summarize(std::span<const RunResult> runs, std::span<const std::uint64_t> seeds,
                     double timeout_s, const TruthBounds& bounds) {
    RowSummary row;
    std::vector<TruthReading> readings;
    for (const RunResult& run : runs) {
        for (const std::vector<TruthReading>& heard : run.readings)
            readings.insert(readings.end(), heard.begin(), heard.end());
    }
    row.truth = judgeTruth(readings, bounds);
    row.runs = static_cast<int>(runs.size());
    row.every_seed = !runs.empty() && runs.size() == seeds.size();
    int attempts = 0;
    for (std::size_t i = 0; i < std::min(runs.size(), seeds.size()); ++i) {
        if (!covered(runs[i], timeout_s)) row.uncovered_seeds.push_back(seeds[i]);
        attempts += runs[i].attempts;
        row.attempts_max = std::max(row.attempts_max, runs[i].attempts);
        if (!passed(runs[i], timeout_s)) {
            row.failed_seeds.push_back(seeds[i]);
            continue;
        }
        ++row.passed;
        row.connect_s.push_back(runs[i].connect_s);
    }
    std::sort(row.connect_s.begin(), row.connect_s.end());
    if (!runs.empty()) row.attempts_mean = attempts / static_cast<double>(runs.size());
    return row;
}

bool meets(const RowSummary& row, const Gate& gate) {
    return static_cast<std::uint64_t>(row.passed) >= gate.required && row.every_seed &&
           row.uncovered_seeds.empty() && row.truth.within &&
           (row.truth.snr_judged || !gate.snr_judged);
}

std::optional<Options> parseOptions(std::span<const std::string> args) {
    static const std::set<std::string> known{"snr-db",  "fading",        "dial-hz", "clock-ppm",
                                             "vox",     "seeds",         "seed",    "timeout-s",
                                             "require", "require-judged"};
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

std::optional<std::vector<double>> parseNumbers(const std::string& list) {
    std::vector<double> values;
    std::stringstream stream(list);
    std::string item;
    while (std::getline(stream, item, ',')) {
        const std::optional<double> value = parseNumber(item);
        if (!value) return std::nullopt;
        values.push_back(*value);
    }
    if (values.empty() || (!list.empty() && list.back() == ',')) return std::nullopt;
    return values;
}

}  // namespace ultra::sweep
