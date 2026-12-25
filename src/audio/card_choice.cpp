#include "audio/card_choice.hpp"

namespace ultra::audio {

namespace {

// The devices `matches` names: one, or the choice is the operator's to make.
std::optional<std::size_t> onlyMatch(std::span<const std::string> names,
                                     const std::vector<std::size_t>& matches,
                                     const std::string& wanted, std::string& error) {
    if (matches.size() == 1) return matches.front();
    error = matches.empty() ? "no sound device matches \"" + wanted + "\" (list them with --list)"
                            : "\"" + wanted + "\" matches several sound devices:";
    for (const std::size_t i : matches)
        error += "\n  " + names[i];
    return std::nullopt;
}

std::vector<std::size_t> namesEqual(std::span<const std::string> names, const std::string& name) {
    std::vector<std::size_t> matches;
    for (std::size_t i = 0; i < names.size(); ++i)
        if (names[i] == name) matches.push_back(i);
    return matches;
}

}  // namespace

std::optional<std::size_t> cardDeviceNamed(std::span<const std::string> names,
                                           const std::string& name, std::string& error) {
    return onlyMatch(names, namesEqual(names, name), name, error);
}

std::optional<std::size_t> pickCardDevice(std::span<const std::string> names,
                                          const std::string& wanted, std::string& error) {
    std::vector<std::size_t> matches = namesEqual(names, wanted);
    if (matches.empty())
        for (std::size_t i = 0; i < names.size(); ++i)
            if (names[i].find(wanted) != std::string::npos) matches.push_back(i);
    return onlyMatch(names, matches, wanted, error);
}

DefaultOpen defaultOpen(bool resolved_id, bool lone_flag, bool null_follows_default) {
    if (resolved_id || lone_flag) return DefaultOpen::ById;
    return null_follows_default ? DefaultOpen::Refused : DefaultOpen::BackendDefault;
}

std::optional<std::size_t> soleDefault(const std::vector<bool>& flagged,
                                       const ResolvedDefault& resolved) {
    if (resolved.named) return resolved.at;  // unlisted: unresolved, never a stale flag
    if (!resolved.flags_trusted) return std::nullopt;
    std::optional<std::size_t> at;
    for (std::size_t i = 0; i < flagged.size(); ++i) {
        if (!flagged[i]) continue;
        if (at) return std::nullopt;  // ambiguous: the backend picks at open
        at = i;
    }
    return at;
}

}  // namespace ultra::audio
