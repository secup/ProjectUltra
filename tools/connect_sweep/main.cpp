// connect_sweep: the M2 gate (docs/SPEC.md). Two whole stations over the simulated air, A calling
// B, for every SNR given and every seed; a call counts only when both ends are Connected, each
// once, by the timeout.
//
//   connect_sweep --snr-db -12[,-10,...] [--fading awgn|good|moderate|poor] [--dial-hz 7.3]
//                 [--clock-ppm 100] [--vox 0|1] [--seeds 5] [--seed 1] [--timeout-s 300]
//                 [--require N] [--require-judged 0|1]
//   connect_sweep --self-test
//
// One markdown table row per SNR, with the truth of every frame heard (its SNR and CFO readings
// against the air's). A row short of its gate exits 3: fewer than --require N seeds passed, its
// truth short, invalid or outside its bounds, or (--require-judged 1, the sign-off) its SNR
// unjudged. A malformed command line exits 2.

#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "connect_sweep/row.hpp"
#include "connect_sweep/run.hpp"

namespace ultra::sweep {

namespace {

std::optional<std::optional<sim::FadingProfile>> fadingOf(const std::string& name) {
    if (name == "awgn") return std::optional<sim::FadingProfile>{};
    if (name == "good") return std::optional<sim::FadingProfile>{sim::kItuGood};
    if (name == "moderate") return std::optional<sim::FadingProfile>{sim::kItuModerate};
    if (name == "poor") return std::optional<sim::FadingProfile>{sim::kItuPoor};
    return std::nullopt;
}

// The command line, read strictly: every value parses whole, or there is no plan.
struct Plan {
    Cell cell;
    std::vector<double> snrs;
    std::string fading_name = "awgn";
    std::uint64_t seeds = 5;
    std::uint64_t first_seed = 1;
    Gate gate;
};

std::optional<Plan> planOf(const Options& options) {
    Plan plan;
    const auto value = [&options](const char* key) -> const std::string* {
        const auto found = options.find(key);
        return found == options.end() ? nullptr : &found->second;
    };
    const std::string* snrs = value("snr-db");
    if (snrs == nullptr) return std::nullopt;
    const auto list = parseNumbers(*snrs);
    if (!list) return std::nullopt;
    plan.snrs = *list;
    if (const std::string* f = value("fading")) plan.fading_name = *f;
    const auto fading = fadingOf(plan.fading_name);
    if (!fading) return std::nullopt;
    plan.cell.fading = *fading;
    bool ok = true;
    const auto real = [&](const char* key, double& out) {
        if (const std::string* text = value(key)) {
            const auto parsed = parseNumber(*text);
            ok = ok && parsed.has_value();
            out = parsed.value_or(out);
        }
    };
    const auto count = [&](const char* key, std::uint64_t& out) {
        if (const std::string* text = value(key)) {
            const auto parsed = parseCount(*text);
            ok = ok && parsed.has_value();
            out = parsed.value_or(out);
        }
    };
    std::uint64_t vox = 0;     // 0 or 1
    std::uint64_t judged = 0;  // 0 or 1
    real("dial-hz", plan.cell.dial_hz);
    real("clock-ppm", plan.cell.clock_ppm);
    count("vox", vox);
    real("timeout-s", plan.cell.timeout_s);
    count("seeds", plan.seeds);
    count("seed", plan.first_seed);
    count("require", plan.gate.required);
    count("require-judged", judged);
    plan.cell.vox = vox == 1;
    plan.gate.snr_judged = judged == 1;
    if (!ok || vox > 1 || judged > 1 || plan.seeds == 0 || plan.cell.timeout_s <= 0.0 ||
        !clockFits(plan.cell.clock_ppm))
        return std::nullopt;
    return plan;
}

void printHeader() {
    std::cout
        << "| SNR dB | channel | dial Hz | ppm | keying | connected | connect s (median / max) "
           "| attempts (mean / max) | failed seeds | frames | SNR (worst sigmas; mean dB +- se) "
           "| CFO err Hz (worst) | truth |\n"
        << "| ---: | --- | ---: | ---: | --- | ---: | ---: | ---: | --- | ---: | ---: | ---: | --- "
           "|\n";
}

// The row's truth cells; the verdict names what kept it from the gate.
void printTruth(const RowSummary& row, std::ostringstream& line) {
    const TruthSummary& truth = row.truth;
    line << "| " << truth.frames << " | " << std::setprecision(2) << truth.snr_worst_sigmas << "; "
         << truth.snr_mean_db << " +- " << truth.snr_mean_se_db << " | " << truth.cfo_worst_hz
         << " | " << (truth.within ? "within" : "OUTSIDE");
    if (!truth.snr_judged) line << " (SNR not judged)";
    if (truth.invalid > 0) line << " (" << truth.invalid << " invalid readings)";
    if (!row.uncovered_seeds.empty()) line << " (uncovered seeds:";
    for (const std::uint64_t seed : row.uncovered_seeds)
        line << " " << seed;
    if (!row.uncovered_seeds.empty()) line << ")";
    line << " ";
}

void printRow(double snr, const Plan& plan, const RowSummary& row) {
    std::ostringstream line;
    line << std::fixed << std::setprecision(1) << "| " << snr << " | " << plan.fading_name << " | "
         << plan.cell.dial_hz << " | " << plan.cell.clock_ppm << " | "
         << (plan.cell.vox ? "VOX 500 ms" : "PTT") << " | " << row.passed << "/" << row.runs
         << " | ";
    if (row.connect_s.empty()) line << "- | ";
    if (!row.connect_s.empty())
        line << row.connect_s[row.connect_s.size() / 2] << " / " << row.connect_s.back() << " | ";
    line << row.attempts_mean << " / " << row.attempts_max << " | ";
    for (const std::uint64_t seed : row.failed_seeds)
        line << seed << " ";
    printTruth(row, line);
    std::cout << line.str() << "|\n" << std::flush;  // a long sweep shows each row as it ends
}

// Every seed's run for one SNR; a failure's details go to stderr, for the bug report.
RowSummary runRow(const Cell& cell, const Plan& plan) {
    std::vector<RunResult> runs;
    std::vector<std::uint64_t> seeds;
    for (std::uint64_t i = 0; i < plan.seeds; ++i) {
        const std::uint64_t seed = plan.first_seed + i;
        const RunResult run = runConnect(cell, seed);
        runs.push_back(run);
        seeds.push_back(seed);
        if (passed(run, cell.timeout_s)) continue;
        std::cerr << "seed " << seed << " at " << cell.snr_db << " dB: connected " << run.connected
                  << " at " << run.connect_s << " s, connects A " << run.a_connects << " B "
                  << run.b_connects << ", attempts " << run.attempts << ", A found/decoded "
                  << run.a_found << "/" << run.a_decoded << ", B " << run.b_found << "/"
                  << run.b_decoded << ", A gave up " << run.call_failed << "\n";
    }
    return summarize(runs, seeds, cell.timeout_s, truthBounds(cell.fading));
}

int sweep(const Plan& plan) {
    printHeader();
    bool short_of_required = false;
    Cell cell = plan.cell;
    for (const double snr : plan.snrs) {
        cell.snr_db = snr;
        const RowSummary row = runRow(cell, plan);
        printRow(snr, plan, row);
        short_of_required = short_of_required || !meets(row, plan.gate);
    }
    return short_of_required ? 3 : 0;
}

int run(const std::vector<std::string>& args) {
    if (args.size() == 1 && args[0] == "--self-test") return selfTest() == 0 ? 0 : 1;
    const std::optional<Options> options = parseOptions(args);
    const std::optional<Plan> plan = options ? planOf(*options) : std::nullopt;
    if (!plan) {
        std::cerr << "usage: connect_sweep --snr-db S[,S...] [options] (see the source)\n";
        return 2;
    }
    return sweep(*plan);
}

}  // namespace

}  // namespace ultra::sweep

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        return ultra::sweep::run(args);
    } catch (const std::exception& error) {  // a failed allocation
        std::cerr << "connect_sweep: " << error.what() << "\n";
        return 2;
    }
}
