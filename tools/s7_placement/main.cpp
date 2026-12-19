#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>

#include "s7_placement/placement.hpp"
#include "sweep_common/options.hpp"
#include "sync_cost/cpu.hpp"

namespace ultra::placement {
namespace {

struct Plan {
    Cell cell;
    std::uint64_t seed;
    std::uint64_t histories;
    std::string file;
};

std::optional<Plan> parse(std::span<const std::string> args) {
    const std::set<std::string> keys{"geometry",       "order",     "tx-clip",       "members",
                                     "rung",           "snr-db",    "dial-hz",       "clock-ppm",
                                     "prior-error-hz", "tap-set",   "window-starts", "end-offsets",
                                     "seed",           "histories", "outcomes"};
    const auto parsed = sweep::parseOptions(args, keys);
    if (!parsed || parsed->size() != keys.size()) return std::nullopt;
    const auto& options = *parsed;
    const auto ends = sweep::parseNumbers(options.at("end-offsets"));
    if (options.at("geometry") != "wide" || options.at("order") != "down-up" ||
        options.at("tx-clip") != "station" || options.at("members") != std::to_string(kMembers) ||
        sweep::parseNumber(options.at("dial-hz")) != kDialHz ||
        sweep::parseNumber(options.at("clock-ppm")) != 0.0 ||
        options.at("window-starts") != std::to_string(kWidth) || !ends ||
        !std::ranges::equal(*ends, kEnds,
                            [](double x, SampleTime t) { return x == static_cast<double>(t); }))
        return std::nullopt;
    const auto rung = sweep::parseCount(options.at("rung"));
    const auto snr = sweep::parseNumber(options.at("snr-db"));
    const auto error = sweep::parseNumber(options.at("prior-error-hz"));
    const auto seed = sweep::parseCount(options.at("seed"));
    const auto count = sweep::parseCount(options.at("histories"));
    const auto& tap = options.at("tap-set");
    // The registered rungs and priors. Use sync_cost's SNR domain for synthetic checks.
    if (!rung || (*rung != 4 && *rung != 7 && *rung != 13) || !snr || *snr < -60 || *snr > 120 ||
        !error || (*error != 0 && *error != 4) || !seed || !count || *count == 0 ||
        *count - 1 > std::numeric_limits<std::uint64_t>::max() - *seed ||
        (tap != "single" && tap != "resolved" && tap != "weak") || options.at("outcomes").empty())
        return std::nullopt;
    const Taps taps =
        tap == "single" ? Taps{tap, 1, 0} : Taps{tap, tap == "weak" ? 0.19 : 0.45, 0.636};
    return Plan{{{static_cast<std::uint8_t>(*rung)}, *snr, *error, taps},
                *seed,
                *count,
                options.at("outcomes")};
}

void run(const Plan& plan) {
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(plan.file);
    const double start = synccost::cpuSeconds();
    double receiver = 0;
    writeHeader(out);
    for (std::uint64_t i = 0; i < plan.histories; ++i) {
        const auto recording = record(plan.cell, plan.seed + i);
        for (const auto offset : kEnds) {
            const auto pass = receive(plan.cell, recording, offset);
            receiver += pass.cpu_s;
            writeRow(out, plan.cell, recording, pass);
        }
    }
    out.close();
    const double passes = static_cast<double>(plan.histories) * kEnds.size();
    std::cout << "W2 passes " << passes << ", receiver CPU s/pass " << receiver / passes
              << ", total CPU s/pass " << (synccost::cpuSeconds() - start) / passes << '\n';
}

}  // namespace
}  // namespace ultra::placement

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        if (args.size() == 1 && args.front() == "--self-test") {
            ultra::placement::selfTest();
            std::cout << "self-test passed\n";
            return 0;
        }
        const auto plan = ultra::placement::parse(args);
        if (!plan) {
            std::cerr
                << "usage: s7_placement --geometry wide --order down-up --tx-clip station "
                   "--members 2 --rung 4|7|13 --snr-db S --dial-hz 7.3 --clock-ppm 0 "
                   "--prior-error-hz 0|4 --tap-set single|resolved|weak --window-starts 72961 "
                   "--end-offsets 0,24,25,48,72,96,36480,-115 --seed N --histories N "
                   "--outcomes FILE or --self-test\n";
            return 2;
        }
        ultra::placement::run(*plan);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "s7_placement: %s\n", error.what());
        return 1;
    } catch (...) {
        std::fputs("s7_placement: unknown failure\n", stderr);
        return 1;
    }
    return 0;
}
