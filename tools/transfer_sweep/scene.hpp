#pragma once

// Who is on the air in a transfer_sweep cell and who calls whom (docs/design/tools.md,
// transfer_sweep): two stations and one call, or one of the short call study's contention scenes
// (docs/study/short_call). Stations A and C send on the cell's A-to-B path, B and D on its B-to-A
// path; every station hears every other.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

namespace ultra::sweep {

enum class Contention : std::uint8_t {
    None,        // the cell's sender calls the other station
    Crossed,     // A and B call each other at once
    TwoCallers,  // A and C both call B at once
    TwoCalls,    // A calls B while C calls D
    SharedHash,  // A calls B, and C, a third station, has B's 24-bit hash
};

// As --contention spells them: none, crossed, two_callers, two_calls, shared_hash.
std::optional<Contention> contentionOf(std::string_view name);
const char* contentionName(Contention contention);

// The stations' names in the records, A to D, and their callsigns. The shared-hash scene's C
// has B's hash (found by search, pinned by test); the other scenes' C does not.
inline constexpr std::array<char, 4> kSceneNames{'A', 'B', 'C', 'D'};
inline constexpr std::array<const char*, 4> kSceneCallsigns{"VE2ABC", "W1AW", "K1TTT", "K7RA"};
inline constexpr const char* kSharedHashCallsign = "N15TJZU";

struct SceneCall {
    std::size_t caller;
    std::size_t callee;
};

struct Scene {
    std::vector<const char*> callsigns;  // station i's: A, B, ... in order
    std::vector<SceneCall> calls;        // each caller queues one file and calls at the air's start
};

// The scene of `contention`; `sender` (0: A, 1: B) is the caller of the plain cell's one call.
Scene sceneOf(Contention contention, std::size_t sender);

// The side a station sends on: 0 (A, C) uses the cell's A-to-B path, 1 (B, D) its B-to-A path.
constexpr std::size_t sideOf(std::size_t station) {
    return station % 2;
}

}  // namespace ultra::sweep
