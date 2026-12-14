#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace ultra::synccost {

// A sweep has increasing SNRs and the same seeds in the same order at every point.
struct Pair {
    bool acquired;
    bool handed;
};
struct Point {
    double snr_db;
    std::vector<Pair> seeds;
};

// A 50% plateau can have width. A sweep which ends before crossing gives an infinite end.
struct Interval {
    double low;
    double high;
};

struct Estimate {
    Interval acquired;
    Interval handed;
    Interval shift;
    double lower95;
    double upper95;
    Interval acquired_grid;
    Interval handed_grid;
    Interval budget_bounds;
    std::size_t unbracketed;
    Interval low_fer_snr;                  // handed 10% FER
    std::optional<Interval> acquired_fer;  // over that SNR range if bracketed
};

// One bootstrap percentile every 0.01 percentage point. The upper 5% contains 500 draws.
inline constexpr std::size_t kResamples = 10000;
Estimate estimate(std::span<const Point> sweep);

enum class Verdict : std::uint8_t { Pass, Fail, Refine, ReportOnly };
Verdict verdict(const Estimate& result, std::string_view channel, std::size_t frames);

// Predeclared PEP level and sample size per chirp order. The 2% limit bounds
// goodput lost solely to acquisition when every handed frame decodes.
inline constexpr double kFloorSnrDb = 48.0;
inline constexpr std::size_t kFloorFrames = 400;
inline constexpr double kFloorBudget = 0.02;

struct Floor {
    std::size_t frames;
    std::size_t handed_errors;
    std::size_t handed_only;
    double upper95;
};

// Use the raw pairs in seed order, independent of the fitted crossing.
std::optional<Floor> acquisitionFloor(std::span<const Point> sweep);
Verdict floorVerdict(const Floor& result, std::string_view channel, std::uint8_t rung, bool wide);

}  // namespace ultra::synccost
