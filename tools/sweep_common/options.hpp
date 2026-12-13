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

namespace ultra::sweep {

using Options = std::map<std::string, std::string>;

// `--key value` pairs, each key one of `known`, at most once; none if anything else.
std::optional<Options> parseOptions(std::span<const std::string> args,
                                    const std::set<std::string>& known);
// The whole text as a finite number, or an unsigned integer; none otherwise.
std::optional<double> parseNumber(const std::string& text);
std::optional<std::uint64_t> parseCount(const std::string& text);
// A comma list of numbers, at least one; none if any item does not parse.
std::optional<std::vector<double>> parseNumbers(const std::string& list);

}  // namespace ultra::sweep
