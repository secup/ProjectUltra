#pragma once

// The sweeps' strict command line (docs/design/tools.md): every value parses whole, or there is
// no plan.

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <vector>

#include "base/parse_number.hpp"
#include "sim/level_profile.hpp"

namespace ultra::sweep {

using Options = std::map<std::string, std::string>;

// `--key value` pairs, each key one of `known`, at most once; none if anything else.
std::optional<Options> parseOptions(std::span<const std::string> args,
                                    const std::set<std::string>& known);
using ultra::parseNumber;  // the whole text as a finite number; none otherwise
// The whole text as an unsigned integer; none otherwise.
std::optional<std::uint64_t> parseCount(const std::string& text);
// The items of a comma list, at least one and none empty; none otherwise.
std::optional<std::vector<std::string>> parseList(const std::string& list);
// A comma list of numbers, at least one; none if any item does not parse.
std::optional<std::vector<double>> parseNumbers(const std::string& list);
// A level script, `T:DB[,T:DB...]`: DB dB at T seconds of air time, linear between its points and
// held past its ends (sim::LevelProfile). Times from 0, strictly increasing; none if any item
// does not parse whole.
std::optional<sim::LevelProfile> parseLevelScript(const std::string& script);

// The option `key` read by `parse`, `absent` when the command line does not give it; none when
// it gives a value that does not parse.
template <typename T, typename Parse>
std::optional<T> parseOption(const Options& options, const std::string& key, T absent,
                             const Parse& parse) {
    const auto found = options.find(key);
    if (found == options.end()) return absent;
    return parse(found->second);
}

}  // namespace ultra::sweep
