#include "robust_fer/plan.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <limits>
#include <set>
#include <string>

#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "robust_fer/frame.hpp"
#include "sweep_common/if_filter.hpp"
#include "sweep_common/options.hpp"
#include "sweep_common/stations.hpp"

namespace ultra::robustfer {

namespace {

// The SNR range a row may ask for: ofdm_fer's.
constexpr double kMinSnrDb = -60.0;
constexpr double kMaxSnrDb = 120.0;
// The chirp's acquisition range (SPEC, Sync: +-100 Hz).
constexpr double kMaxDialHz = 100.0;
constexpr std::uint64_t kMaxJobs = 64;
// A read budget's samples: at most an hour at 48 kHz, past any frame's air, so a frame's sums of
// them stay far inside 64 bits.
constexpr std::uint64_t kMaxBudgetSamples = 48000ULL * 3600ULL;

// Robust data rungs, each given once.
std::optional<std::vector<RungCode>> rungsOf(const std::string& list) {
    const std::optional<std::vector<double>> values = sweep::parseNumbers(list);
    if (!values) return std::nullopt;
    std::vector<RungCode> rungs;
    for (const double value : *values) {
        if (value != std::floor(value) || value < 1.0 || value > kMaxRungCode) return std::nullopt;
        const RungCode code{static_cast<std::uint8_t>(value)};
        const Rung* rung = rungOfCode(code);
        if (rung == nullptr || rung->waveform == Waveform::Ofdm) return std::nullopt;
        if (std::ranges::find(rungs, code) != rungs.end()) return std::nullopt;
        rungs.push_back(code);
    }
    return rungs;
}

// Channel SNRs inside the range, each point given once (0 and -0, 10 and 10.0 are one point).
std::optional<std::vector<double>> snrsOf(const std::string& list) {
    std::optional<std::vector<double>> values = sweep::parseNumbers(list);
    if (!values) return std::nullopt;
    std::set<double> seen;
    for (double& value : *values) {
        value += 0.0;  // -0 reads as 0
        if (value < kMinSnrDb || value > kMaxSnrDb || !seen.insert(value).second)
            return std::nullopt;
    }
    return values;
}

// The counts: at least one frame, seed + frames - 1 within 64 bits, 1 to kMaxJobs jobs.
bool readCounts(const sweep::Options& options, Plan& plan) {
    const auto count = [&options](const char* key, std::uint64_t& out) {
        const auto found = options.find(key);
        if (found == options.end()) return true;
        const std::optional<std::uint64_t> value = sweep::parseCount(found->second);
        if (value) out = *value;
        return value.has_value();
    };
    if (!count("frames", plan.frames) || !count("seed", plan.seed) || !count("jobs", plan.jobs))
        return false;
    return plan.frames >= 1 &&
           plan.frames - 1 <= std::numeric_limits<std::uint64_t>::max() - plan.seed &&
           plan.jobs >= 1 && plan.jobs <= kMaxJobs;
}

// The channel: its fading, the dials' and the cards' differences.
bool readChannel(const sweep::Options& options, Plan& plan) {
    if (const auto found = options.find("fading"); found != options.end()) {
        const auto profile = sweep::fadingOf(found->second);
        if (!profile) return false;
        plan.fading = found->second;
        plan.profile = *profile;
    }
    const auto number = [&options](const char* key, double& out) {
        const auto found = options.find(key);
        if (found == options.end()) return true;
        const std::optional<double> value = sweep::parseNumber(found->second);
        if (value) out = *value + 0.0;
        return value.has_value();
    };
    if (!number("dial-hz", plan.dial_hz) || !number("clock-ppm", plan.clock_ppm) ||
        !number("require-fer", plan.require_fer))
        return false;
    return std::abs(plan.dial_hz) <= kMaxDialHz && sweep::clockFits(plan.clock_ppm) &&
           plan.require_fer > 0.0;
}

// The modem --modem names, if given: every rung's block on it must be a code fec builds.
bool readModem(const sweep::Options& options, Plan& plan) {
    const auto found = options.find("modem");
    if (found == options.end()) return true;
    const auto named = std::ranges::find_if(
        kModemNames, [&found](const ModemName& name) { return found->second == name.option; });
    if (named == kModemNames.end()) return false;
    plan.modem = named->modulation;
    return std::ranges::all_of(plan.rungs, [&plan](RungCode rung) {
        return fec::isValid(dataShapeOn(rung, *plan.modem).code);
    });
}

// --read-budget BOUND:READ:PASS, if given: three whole sample counts, none past kMaxBudgetSamples.
bool readBudget(const sweep::Options& options, Plan& plan) {
    const auto found = options.find("read-budget");
    if (found == options.end()) return true;
    const std::string& text = found->second;
    std::array<SampleTime, 3> values{};
    std::size_t begin = 0;
    for (std::size_t field = 0; field < values.size(); ++field) {
        const std::size_t end = field + 1 < values.size() ? text.find(':', begin) : text.size();
        if (end == std::string::npos) return false;
        const std::optional<std::uint64_t> value =
            sweep::parseCount(text.substr(begin, end - begin));
        if (!value || *value > kMaxBudgetSamples) return false;
        values[field] = static_cast<SampleTime>(*value);
        begin = end + 1;
    }
    plan.read_budget =
        rx::ReadBudget{.decode_bound = values[0],
                       .robust = rx::sameForEveryModem({.read = values[1], .pass = values[2]})};
    return true;
}

}  // namespace

std::optional<Plan> planOf(std::span<const std::string> args) {
    const std::optional<sweep::Options> options = sweep::parseOptions(
        args, {"rung", "modem", "snr-db", "fading", "dial-hz", "clock-ppm", "frames", "seed",
               "jobs", "require-fer", "outcomes", "tx-label", "read-budget", "if-filter"});
    if (!options || !options->contains("rung") || !options->contains("snr-db")) return std::nullopt;
    Plan plan;
    const std::optional<std::vector<RungCode>> rungs = rungsOf(options->at("rung"));
    const std::optional<std::vector<double>> snrs = snrsOf(options->at("snr-db"));
    if (!rungs || !snrs) return std::nullopt;
    plan.rungs = *rungs;
    plan.snrs = *snrs;
    if (!readCounts(*options, plan) || !readChannel(*options, plan) || !readModem(*options, plan) ||
        !readBudget(*options, plan))
        return std::nullopt;
    if (const auto found = options->find("if-filter"); found != options->end()) {
        plan.if_filter = sweep::parseIfFilter(found->second);
        if (!plan.if_filter) return std::nullopt;
    }
    if (const auto found = options->find("outcomes"); found != options->end())
        plan.outcomes = found->second;
    if (const auto found = options->find("tx-label"); found != options->end()) {
        // A CSV field and a paired_outcomes arm: letters, digits and dots, never empty.
        const bool plain = !found->second.empty() && std::ranges::all_of(found->second, [](char c) {
            return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '.';
        });
        if (!plain || plan.outcomes.empty()) return std::nullopt;
        plan.tx_label = found->second;
    }
    return plan;
}

}  // namespace ultra::robustfer
