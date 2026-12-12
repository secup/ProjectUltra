// connect_sweep: the M2 gate (docs/SPEC.md). Two whole stations over the simulated air, A calling
// B, for every SNR given and every seed; a call counts only when both ends are Connected.
//
//   connect_sweep --snr-db -12[,-10,...] [--fading awgn|good|moderate|poor] [--dial-hz 7.3]
//                 [--clock-ppm 100] [--vox 0|1] [--seeds 5] [--seed 1] [--timeout-s 300]
//                 [--require N]
//
// One markdown table row per SNR. --require N exits 3 when a row connected fewer than N seeds.

#include <algorithm>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "connect_sweep/run.hpp"

namespace ultra::sweep {

namespace {

using Options = std::map<std::string, std::string>;

std::optional<Options> parseOptions(int argc, char** argv) {
    Options options;
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string key = argv[i];
        if (key.rfind("--", 0) != 0) return std::nullopt;
        options[key.substr(2)] = argv[i + 1];
    }
    if (argc % 2 == 0) return std::nullopt;
    return options;
}

double number(const Options& options, const std::string& key, double fallback) {
    const auto found = options.find(key);
    return found == options.end() ? fallback : std::stod(found->second);
}

std::vector<double> numbers(const std::string& list) {
    std::vector<double> values;
    std::stringstream stream(list);
    std::string item;
    while (std::getline(stream, item, ','))
        values.push_back(std::stod(item));
    return values;
}

std::optional<std::optional<sim::FadingProfile>> fadingOf(const std::string& name) {
    if (name == "awgn") return std::optional<sim::FadingProfile>{};
    if (name == "good") return std::optional<sim::FadingProfile>{sim::kItuGood};
    if (name == "moderate") return std::optional<sim::FadingProfile>{sim::kItuModerate};
    if (name == "poor") return std::optional<sim::FadingProfile>{sim::kItuPoor};
    return std::nullopt;
}

struct Row {
    std::vector<RunResult> runs;
    std::vector<std::uint64_t> failed_seeds;
};

int successes(const Row& row) {
    return static_cast<int>(std::count_if(row.runs.begin(), row.runs.end(),
                                          [](const RunResult& r) { return r.connected; }));
}

// The connected runs' connect times, sorted.
std::vector<double> connectTimes(const Row& row) {
    std::vector<double> times;
    for (const RunResult& run : row.runs)
        if (run.connected) times.push_back(run.connect_s);
    std::sort(times.begin(), times.end());
    return times;
}

void printHeader() {
    std::cout
        << "| SNR dB | channel | dial Hz | ppm | keying | connected | connect s (median / max) "
           "| attempts (mean / max) | failed seeds |\n"
        << "| ---: | --- | ---: | ---: | --- | ---: | ---: | ---: | --- |\n";
}

void printRow(double snr, const Options& options, const Row& row) {
    const std::vector<double> times = connectTimes(row);
    int attempts_max = 0;
    int attempts_sum = 0;
    for (const RunResult& run : row.runs) {
        attempts_max = std::max(attempts_max, run.attempts);
        attempts_sum += run.attempts;
    }
    std::ostringstream line;
    line << std::fixed << std::setprecision(1) << "| " << snr << " | " << options.at("fading")
         << " | " << number(options, "dial-hz", 0.0) << " | " << number(options, "clock-ppm", 0.0)
         << " | " << (number(options, "vox", 0.0) != 0.0 ? "VOX 500 ms" : "PTT") << " | "
         << successes(row) << "/" << row.runs.size() << " | ";
    if (times.empty()) line << "- | ";
    if (!times.empty()) line << times[times.size() / 2] << " / " << times.back() << " | ";
    line << static_cast<double>(attempts_sum) / static_cast<double>(row.runs.size()) << " / "
         << attempts_max << " | ";
    for (const std::uint64_t seed : row.failed_seeds)
        line << seed << " ";
    std::cout << line.str() << "|" << std::endl;  // a long sweep shows each row as it ends
}

// Every seed's run for one SNR; a failure's details go to stderr, for the bug report.
Row runRow(const Cell& cell, std::uint64_t first_seed, int seeds) {
    Row row;
    for (int i = 0; i < seeds; ++i) {
        const std::uint64_t seed = first_seed + static_cast<std::uint64_t>(i);
        const RunResult run = runConnect(cell, seed);
        row.runs.push_back(run);
        if (run.connected && run.a_connects == 1 && run.b_connects == 1) continue;
        row.failed_seeds.push_back(seed);
        std::cerr << "seed " << seed << " at " << cell.snr_db << " dB: connected " << run.connected
                  << ", connects A " << run.a_connects << " B " << run.b_connects << ", attempts "
                  << run.attempts << ", A found/decoded " << run.a_found << "/" << run.a_decoded
                  << ", B " << run.b_found << "/" << run.b_decoded << ", A gave up "
                  << run.call_failed << "\n";
    }
    return row;
}

int sweep(Options& options) {
    if (!options.contains("snr-db")) return 2;
    options.try_emplace("fading", "awgn");
    const auto fading = fadingOf(options.at("fading"));
    if (!fading) return 2;
    Cell cell;
    cell.fading = *fading;
    cell.dial_hz = number(options, "dial-hz", 0.0);
    cell.clock_ppm = number(options, "clock-ppm", 0.0);
    cell.vox = number(options, "vox", 0.0) != 0.0;
    cell.timeout_s = number(options, "timeout-s", 300.0);
    const auto seeds = static_cast<int>(number(options, "seeds", 5.0));
    const auto first_seed = static_cast<std::uint64_t>(number(options, "seed", 1.0));
    const auto required = static_cast<int>(number(options, "require", 0.0));
    printHeader();
    bool short_of_required = false;
    for (const double snr : numbers(options.at("snr-db"))) {
        cell.snr_db = snr;
        const Row row = runRow(cell, first_seed, seeds);
        printRow(snr, options, row);
        short_of_required = short_of_required || successes(row) < required;
    }
    return short_of_required ? 3 : 0;
}

}  // namespace

}  // namespace ultra::sweep

int main(int argc, char** argv) {
    try {
        std::optional<ultra::sweep::Options> options = ultra::sweep::parseOptions(argc, argv);
        const int status = options ? ultra::sweep::sweep(*options) : 2;
        if (status == 2)
            std::cerr << "usage: connect_sweep --snr-db S[,S...] [options] (see the source)\n";
        return status;
    } catch (const std::exception& error) {  // a number that does not parse, a failed allocation
        std::cerr << "connect_sweep: " << error.what() << "\n";
        return 2;
    }
}
