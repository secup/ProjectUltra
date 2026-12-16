#include "transfer_sweep/scene.hpp"

#include <array>
#include <cstddef>
#include <utility>

namespace ultra::sweep {

namespace {

constexpr std::array<std::pair<Contention, const char*>, 5> kNames{{
    {Contention::None, "none"},
    {Contention::Crossed, "crossed"},
    {Contention::TwoCallers, "two_callers"},
    {Contention::TwoCalls, "two_calls"},
    {Contention::SharedHash, "shared_hash"},
}};

}  // namespace

std::optional<Contention> contentionOf(std::string_view name) {
    for (const auto& [contention, text] : kNames)
        if (name == text) return contention;
    return std::nullopt;
}

const char* contentionName(Contention contention) {
    for (const auto& [value, text] : kNames)
        if (value == contention) return text;
    return "none";
}

Scene sceneOf(Contention contention, std::size_t sender) {
    const auto first = [](std::size_t count) {
        return std::vector<const char*>(
            kSceneCallsigns.begin(), kSceneCallsigns.begin() + static_cast<std::ptrdiff_t>(count));
    };
    switch (contention) {
        case Contention::Crossed:
            return {.callsigns = first(2), .calls = {{0, 1}, {1, 0}}};
        case Contention::TwoCallers:
            return {.callsigns = first(3), .calls = {{0, 1}, {2, 1}}};
        case Contention::TwoCalls:
            return {.callsigns = first(4), .calls = {{0, 1}, {2, 3}}};
        case Contention::SharedHash:
            return {.callsigns = {kSceneCallsigns[0], kSceneCallsigns[1], kSceneCallsigns[2],
                                  kSharedHashCallsign},
                    .calls = {{0, 1}, {2, 3}}};
        case Contention::None:
            break;
    }
    return {.callsigns = first(2), .calls = {{sender, 1 - sender}}};
}

}  // namespace ultra::sweep
