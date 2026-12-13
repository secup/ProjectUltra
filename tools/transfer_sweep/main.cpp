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
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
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
    // link's file stream carries the length in 32 bits.
    if (!ok || vox > 1 || bytes == 0 || bytes > std::numeric_limits<std::uint32_t>::max() ||
        plan.seeds == 0 || plan.jobs == 0 || plan.jobs > kMaxJobs || plan.cell.timeout_s <= 0.0 ||
        !clockFits(plan.cell.radios.clock_ppm))
        return std::nullopt;
    return plan;
}

// Each seed's run, `jobs` at a time; runs[i] is seed first_seed + i.
std::vector<TransferResult> runAll(const TransferCell& cell, const Plan& plan) {
    std::vector<TransferResult> runs(plan.seeds);
    std::atomic<std::uint64_t> next{0};
    // A worker's exception (a failed allocation) ends its work and is rethrown here after the
    // join, so main reports it and returns 2 instead of the thread terminating the process.
    std::mutex failure_mutex;
    std::exception_ptr failure;
    const auto work = [&] {
        try {
            for (std::uint64_t i = next++; i < plan.seeds; i = next++)
                runs[i] = runTransfer(cell, plan.first_seed + i);
        } catch (...) {
            next = plan.seeds;  // the others stop at their next seed
            const std::scoped_lock lock(failure_mutex);
            if (!failure) failure = std::current_exception();
        }
    };
    std::vector<std::thread> threads;
    const std::uint64_t workers = std::min(plan.jobs, plan.seeds);
    threads.reserve(workers);
    for (std::uint64_t j = 0; j < workers; ++j)
        threads.emplace_back(work);
    for (std::thread& thread : threads)
        thread.join();
    if (failure) std::rethrow_exception(failure);
    return runs;
}

const char* nameOf(engine::TransferEnd end) {
    switch (end) {
        case engine::TransferEnd::SendsSpent:
            return "sends spent";
        case engine::TransferEnd::NoProgress:
            return "no progress";
        case engine::TransferEnd::LinkLost:
            return "link lost";
        case engine::TransferEnd::FileCorrupt:
            return "file corrupt";
        case engine::TransferEnd::PeerClosed:
            return "peer closed";
        case engine::TransferEnd::None:
            break;
    }
    return "none";
}

// A failed run's cause: the handshake, the end that failed first's TransferEnd (A's if both, as
// the sender's verdict ends the transfer), or the timeout.
std::string causeOf(const TransferResult& run) {
    if (run.a_call_failed) return "handshake";
    if (run.a_failed) return std::string("A: ") + nameOf(run.a_end);
    if (run.b_failed) return std::string("B: ") + nameOf(run.b_end);
    return run.delivered ? "none" : "timeout";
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
                 "| B TransferFailed | A ACKs answered / decoded / windows | unanswered windows % "
                 "| ACK faults | failed seeds |\n"
              << "| ---: | --- | ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | "
                 "---: | ---: | ---: | ---: | ---: | --- |\n";
}

// One row; each failed seed's details go to stderr, for the bug report. Returns the delivered.
// A failed seed's details, for the bug report.
void reportFailure(std::uint64_t seed, double snr, const TransferResult& run) {
    std::cerr << "seed " << seed << " at " << snr << " dB: " << causeOf(run) << "; A sent "
              << run.a_sent << " failed at " << run.a_failed_s << " s (last decoded "
              << run.a_last_decoded_s << " s), B received " << run.b_received << " failed at "
              << run.b_failed_s << " s (last decoded " << run.b_last_decoded_s
              << " s), file matches " << run.file_matches << ", connected at " << run.connected_s
              << " s, A key-downs " << run.a_keydowns << ", B decoded/found 16-FSK "
              << run.b_fsk_decoded << "/" << run.b_fsk_found << " DQPSK " << run.b_dqpsk_decoded
              << "/" << run.b_dqpsk_found << ", A ACKs answered/decoded/windows "
              << run.a_ack_answered << "/" << run.a_ack_decoded << "/" << run.a_ack_windows
              << " (last answered " << run.a_last_answered_s << " s, key-downs since "
              << run.a_keydowns_since_answered << ")\n";
}

// Every ACK fault in a run, delivered or not: a decoded word that answered nothing, or a window
// set too late to search. Each is a bug report for the engine.
void reportAckFaults(std::uint64_t seed, double snr, const TransferResult& run) {
    for (const double start_s : run.a_unanswered_s)
        std::cerr << "ACK FAULT seed " << seed << " at " << snr
                  << " dB: a decoded word answered nothing, window start " << start_s << " s\n";
    if (run.a_ack_late > 0)
        std::cerr << "ACK FAULT seed " << seed << " at " << snr << " dB: " << run.a_ack_late
                  << " windows set too late to search\n";
}

// One row's runs, tallied: the delivered runs' times, every run's key-downs and frames.
struct Tally {
    std::vector<double> goodput;
    std::vector<double> transfer;
    std::vector<double> connect;
    double keydowns = 0.0;
    std::array<int, 6> b_frames{};  // 16-FSK, DQPSK, DBPSK: decoded, found
    int b_failures = 0;
    std::array<int, 4> acks{};  // A's ACK windows: answered, decoded, all, faults
    std::ostringstream failed;

    void add(const Plan& plan, double snr, std::uint64_t seed, const TransferResult& run) {
        keydowns += run.a_keydowns;
        acks[0] += run.a_ack_answered;
        acks[1] += run.a_ack_decoded;
        acks[2] += run.a_ack_windows;
        acks[3] += run.a_ack_late + static_cast<int>(run.a_unanswered_s.size());
        reportAckFaults(seed, snr, run);
        const std::array<int, 6> frames{run.b_fsk_decoded, run.b_fsk_found,     run.b_dqpsk_decoded,
                                        run.b_dqpsk_found, run.b_dbpsk_decoded, run.b_dbpsk_found};
        for (std::size_t k = 0; k < frames.size(); ++k)
            b_frames.at(k) += frames.at(k);
        if (run.delivered) {
            goodput.push_back(goodputBps(run, plan.cell.file_bytes));
            transfer.push_back(run.sent_s - run.connected_s);
            connect.push_back(run.connected_s);
            return;
        }
        failed << seed << " ";
        b_failures += run.b_failed ? 1 : 0;
        reportFailure(seed, snr, run);
    }
};

// One row; returns the delivered seeds.
std::uint64_t printRow(const Plan& plan, double snr, const std::vector<TransferResult>& runs) {
    Tally tally;
    for (std::size_t i = 0; i < runs.size(); ++i)
        tally.add(plan, snr, plan.first_seed + i, runs[i]);
    std::ostringstream line;
    line << std::fixed << std::setprecision(1) << "| " << snr << " | " << plan.fading_name << " | "
         << plan.cell.radios.dial_hz << " | " << plan.cell.radios.clock_ppm << " | "
         << (plan.cell.radios.vox ? "VOX 500 ms" : "PTT") << " | " << plan.cell.file_bytes << " | "
         << tally.goodput.size() << "/" << runs.size() << " | ";
    if (tally.goodput.empty()) {
        line << "- | - | - | ";
    } else {
        const auto [low, high] = std::minmax_element(tally.goodput.begin(), tally.goodput.end());
        line << median(tally.goodput) << " / " << *low << " / " << *high << " | "
             << median(tally.transfer) << " / "
             << *std::max_element(tally.transfer.begin(), tally.transfer.end()) << " | "
             << median(tally.connect) << " | ";
    }
    const std::array<int, 6>& f = tally.b_frames;
    line << tally.keydowns / static_cast<double>(runs.size()) << " | " << f[0] << "/" << f[1]
         << " / " << f[2] << "/" << f[3] << " / " << f[4] << "/" << f[5] << " | "
         << tally.b_failures << " | ";
    const std::array<int, 4>& a = tally.acks;
    const double unanswered = a[2] > 0 ? 100.0 * (1.0 - static_cast<double>(a[0]) / a[2]) : 0.0;
    line << a[0] << "/" << a[1] << "/" << a[2] << " | " << unanswered << " | " << a[3] << " | "
         << tally.failed.str() << "|\n";
    std::cout << line.str() << std::flush;  // a long sweep shows each row as it ends
    return tally.goodput.size();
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
        std::fprintf(stderr, "transfer_sweep: %s\n", error.what());
        return 2;
    } catch (...) {  // the handlers print with fprintf, which throws nothing
        std::fputs("transfer_sweep: an unknown exception\n", stderr);
        return 2;
    }
}
