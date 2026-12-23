#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include "base/rung.hpp"
#include "station_costs.hpp"
#include "transfer_sweep/run.hpp"
#include "verdict.hpp"

namespace ultra::parity {

struct Case {
    sweep::TransferCell cell;
    std::uint64_t seed;
    const CostProfile* costs = &kCostProfiles.front();
    std::string_view if_filter = "none";  // the plan's text for cell.radios.if_filter
    bool file;
    std::vector<std::uint8_t> payload;
    std::filesystem::path directory;
};

struct V2Evidence {
    std::string_view policy{};
    std::string_view costs{};  // the profile both stations ran at
    // The caller's connection by the cutoff: burst, short, full, fallback, burst-short (frame 4
    // after a first burst nobody answered), or burst-fallback (a full Connect after one).
    std::string_view setup = "none";
    bool fallback = false;  // sent a full Connect after a call signature, even if unanswered
    RungCode picked_rung = kNoRung;
    RungCode first_sent_rung = kNoRung;
    SampleTime first_data = -1;  // the first completed DATA key-down's start
    // Completed DATA key-downs per rung code, including retries. No in-flight burst.
    std::array<std::uint32_t, kMaxRungCode + 1> bursts{};
    std::array<std::uint32_t, kMaxRungCode + 1> members{};
    // Selected stream length, including metadata and the caller's callsign item.
    // Zero until connected. This is neither delivered bytes nor a saturated announcement.
    std::uint32_t stream_bytes = 0;
};

// At zero ppm all four stations use the same units. Compare the later verdict
// with the timeout, and retain each stamp so setup and payload can be separated.
struct Result {
    End sender;
    End receiver;
    bool matches = false;
    SampleTime outside_a = 0;
    SampleTime outside_b = 0;
    Verdict verdict{};
    std::optional<V2Evidence> v2{};
};

inline constexpr SampleTime kObserve = 4800;

inline bool update(Result& result, SampleTime observed, SampleTime limit) {
    result.verdict =
        decide(result.sender, result.receiver, limit, result.matches, observed >= limit);
    return observed >= result.verdict.elapsed;
}

Result runV1(const Case& scenario);
Result runV2(const Case& scenario);

}  // namespace ultra::parity
