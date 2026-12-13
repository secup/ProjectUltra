// transfer_sweep: the M3 gate (docs/SPEC.md). Two whole stations over the simulated air, A sending
// B a file, for every SNR given and every seed; a run counts only when B took the file whole and
// A had it acknowledged, with no TransferFailed at either end, by the timeout.
//
//   transfer_sweep --snr-db -10[,-8,...] [--fading awgn|good|moderate|poor] [--dial-hz 7.3]
//                  [--clock-ppm 100] [--vox 0|1] [--file-bytes 1024] [--seeds 5] [--seed 1]
//                  [--timeout-s 1800] [--jobs 1] [--require N]
//
// One markdown table row per SNR. A row short of --require N delivered seeds exits 3; a malformed
// command line exits 2.

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "sweep_common/options.hpp"
#include "sweep_common/stations.hpp"
#include "transfer_sweep/run.hpp"

namespace ultra::sweep {

namespace {

struct Plan {
    TransferCell cell;
    std::vector<double> snrs;
    std::string fading_name = "awgn";
    std::uint64_t seeds = 5;
    std::uint64_t first_seed = 1;
    std::uint64_t jobs = 1;
    std::uint64_t required = 0;
};

constexpr std::uint64_t kMaxJobs = 64;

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
    std::uint64_t vox = 0;  // 0 or 1
    std::uint64_t bytes = plan.cell.file_bytes;
    real("dial-hz", plan.cell.radios.dial_hz);
    real("clock-ppm", plan.cell.radios.clock_ppm);
    count("vox", vox);
    count("file-bytes", bytes);
    real("timeout-s", plan.cell.timeout_s);
    count("seeds", plan.seeds);
    count("seed", plan.first_seed);
    count("jobs", plan.jobs);
    count("require", plan.required);
    plan.cell.radios.vox = vox == 1;
    plan.cell.file_bytes = bytes;
    if (!ok || vox > 1 || bytes == 0 || plan.seeds == 0 || plan.jobs == 0 || plan.jobs > kMaxJobs ||
        plan.cell.timeout_s <= 0.0 || !clockFits(plan.cell.radios.clock_ppm))
        return std::nullopt;
    return plan;
}

// Each seed's run, `jobs` at a time; runs[i] is seed first_seed + i.
std::vector<TransferResult> runAll(const TransferCell& cell, const Plan& plan) {
    std::vector<TransferResult> runs(plan.seeds);
    std::atomic<std::uint64_t> next{0};
    const auto work = [&] {
        for (std::uint64_t i = next++; i < plan.seeds; i = next++)
            runs[i] = runTransfer(cell, plan.first_seed + i);
    };
    std::vector<std::thread> threads;
    const std::uint64_t workers = std::min(plan.jobs, plan.seeds);
    threads.reserve(workers);
    for (std::uint64_t j = 0; j < workers; ++j)
        threads.emplace_back(work);
    for (std::thread& thread : threads)
        thread.join();
    return runs;
}

double median(std::vector<double> values) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    return values[values.size() / 2];
}

void printHeader() {
    std::cout << "| SNR dB | channel | dial Hz | ppm | keying | bytes | delivered | goodput bps "
                 "(median / min / max) | transfer s (median / max) | connect s (median) "
                 "| A key-downs (mean) | B 16-FSK / DQPSK / DBPSK decoded of found "
                 "| failed seeds |\n"
              << "| ---: | --- | ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | "
                 "---: | --- |\n";
}

// One row; each failed seed's details go to stderr, for the bug report. Returns the delivered.
std::uint64_t printRow(const Plan& plan, double snr, const std::vector<TransferResult>& runs) {
    std::vector<double> goodput;
    std::vector<double> transfer;
    std::vector<double> connect;
    double keydowns = 0.0;
    std::array<int, 6> b_frames{};
    std::ostringstream failed;
    for (std::size_t i = 0; i < runs.size(); ++i) {
        const TransferResult& run = runs[i];
        keydowns += run.a_keydowns;
        b_frames[0] += run.b_fsk_decoded;
        b_frames[1] += run.b_fsk_found;
        b_frames[2] += run.b_dqpsk_decoded;
        b_frames[3] += run.b_dqpsk_found;
        b_frames[4] += run.b_dbpsk_decoded;
        b_frames[5] += run.b_dbpsk_found;
        const std::uint64_t seed = plan.first_seed + i;
        if (run.delivered) {
            goodput.push_back(goodputBps(run, plan.cell.file_bytes));
            transfer.push_back(run.sent_s - run.connected_s);
            connect.push_back(run.connected_s);
            continue;
        }
        failed << seed << " ";
        std::cerr << "seed " << seed << " at " << snr << " dB: A sent " << run.a_sent << " failed "
                  << run.a_failed << ", B received " << run.b_received << " failed " << run.b_failed
                  << ", file matches " << run.file_matches << ", connected at " << run.connected_s
                  << " s, A key-downs " << run.a_keydowns << ", B decoded/found "
                  << "16-FSK " << run.b_fsk_decoded << "/" << run.b_fsk_found << " DQPSK "
                  << run.b_dqpsk_decoded << "/" << run.b_dqpsk_found << "\n";
    }
    std::ostringstream line;
    line << std::fixed << std::setprecision(1) << "| " << snr << " | " << plan.fading_name << " | "
         << plan.cell.radios.dial_hz << " | " << plan.cell.radios.clock_ppm << " | "
         << (plan.cell.radios.vox ? "VOX 500 ms" : "PTT") << " | " << plan.cell.file_bytes << " | "
         << goodput.size() << "/" << runs.size() << " | ";
    if (goodput.empty()) {
        line << "- | - | - | ";
    } else {
        const auto [low, high] = std::minmax_element(goodput.begin(), goodput.end());
        line << median(goodput) << " / " << *low << " / " << *high << " | " << median(transfer)
             << " / " << *std::max_element(transfer.begin(), transfer.end()) << " | "
             << median(connect) << " | ";
    }
    line << keydowns / static_cast<double>(runs.size()) << " | " << b_frames[0] << "/"
         << b_frames[1] << " / " << b_frames[2] << "/" << b_frames[3] << " / " << b_frames[4] << "/"
         << b_frames[5] << " | " << failed.str() << "|\n";
    std::cout << line.str() << std::flush;  // a long sweep shows each row as it ends
    return goodput.size();
}

int sweep(const Plan& plan) {
    printHeader();
    bool short_of_required = false;
    TransferCell cell = plan.cell;
    for (const double snr : plan.snrs) {
        cell.snr_db = snr;
        const std::uint64_t delivered = printRow(plan, snr, runAll(cell, plan));
        short_of_required = short_of_required || delivered < plan.required;
    }
    return short_of_required ? 3 : 0;
}

int run(const std::vector<std::string>& args) {
    static const std::set<std::string> known{"snr-db", "fading",     "dial-hz", "clock-ppm",
                                             "vox",    "file-bytes", "seeds",   "seed",
                                             "jobs",   "timeout-s",  "require"};
    const std::optional<Options> options = parseOptions(args, known);
    const std::optional<Plan> plan = options ? planOf(*options) : std::nullopt;
    if (!plan) {
        std::cerr << "usage: transfer_sweep --snr-db S[,S...] [options] (see the source)\n";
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
    } catch (const std::exception& error) {  // a failed allocation, or a thread refused
        std::cerr << "transfer_sweep: " << error.what() << "\n";
        return 2;
    }
}
