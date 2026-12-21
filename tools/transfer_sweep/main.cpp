// transfer_sweep: the robust gate and whole wideband calls. Two stations over simulated air,
// one file for each SNR and seed. A run counts only when the receiver took the whole file
// and the sender had it acknowledged by the timeout, with no TransferFailed on either side.
//
//   transfer_sweep --snr-db -10[,-8,...] [--fading awgn|good|moderate|poor] [--dial-hz 0]
//                  [--clock-ppm 0] [--vox 0|1] [--file-bytes 1024] [--seeds 5] [--seed 1]
//                  [--timeout-s 1800] [--jobs 1] [--require N]
//   The short call study (docs/study/short_call) adds [--short-attempts C,R] (the short calls a
//   caller and a station that only answers try; default 0,0), [--contention none|crossed|
//   two_callers|two_calls|shared_hash] (scene.hpp), [--cell NAME] and [--outcomes FILE] (one CSV
//   line per call per seed, study.hpp; exit 4 when it cannot be written), and
//   [--frame3-chirp full|short] [--frame4-chirp full|short] (that frame behind that chirp: the
//   callee names frame 3's, the caller frame 4's; a paired measurement's arm, --contention none
//   only; default: rate names it).
//   For whole calls add --arm hold|commands --rung N|auto --out DIRECTORY [--geometry wide].
//   Whole calls accept --short-attempts C,R and require --contention none.
//   [--slow-fade SIGMA_DB:TAU_S] instead of level scripts, [--wish BURST:RUNG[,...]] at
//   the receiver (hold only), [--timeline 1] (each call's records too, <row>-<seed>.csv; by
//   default only summary.csv and calls.csv, the climbs in calls.csv). The commands arm runs the
//   provisional controller. Whole calls default to seeds 1001-1005 and half the logical cores.
//   Reserve 54201-55400 (rate.md). Whole calls also take [--snr-ba-db S[,S...]] (B to A;
//   default each cell's --snr-db),
//   [--direction ab|ba[,...]] (who sends the file, default ab), and [--level T:DB[,T:DB...]]
//   [--level-ba T:DB[,...]] (dB added over air time, both ways unless --level-ba).
//
// The radios' offsets and keying go to stderr first: unset, both offsets are 0, which no pair of
// radios has. Then one markdown table row per SNR. A row short of --require N delivered seeds exits
// 3; a malformed command line exits 2, naming what it refuses.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <set>
#include <span>
#include <sstream>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "phy/robust_family.hpp"
#include "sweep_common/options.hpp"
#include "sweep_common/robust_names.hpp"
#include "sweep_common/stations.hpp"
#include "transfer_sweep/calls.hpp"
#include "transfer_sweep/cells.hpp"
#include "transfer_sweep/jobs.hpp"
#include "transfer_sweep/run.hpp"
#include "transfer_sweep/scene.hpp"
#include "transfer_sweep/study.hpp"

namespace ultra::sweep {

namespace {

// --frame3-chirp and --frame4-chirp into the cell; false for a value other than full or short.
bool readNamedChirps(Plan& plan, const Options& options) {
    bool ok = true;
    const auto read = [&](const char* key, std::optional<sync::ChirpLength>& out) {
        const auto found = options.find(key);
        if (found == options.end()) return;
        ok = ok && (found->second == "full" || found->second == "short");
        out = found->second == "short" ? sync::ChirpLength::Short : sync::ChirpLength::Full;
    };
    read("frame3-chirp", plan.cell.frame3_chirp);
    read("frame4-chirp", plan.cell.frame4_chirp);
    return ok;
}

// The radios, the channel and the run's counts; false when a value does not parse or is out of
// range.
bool readSettings(Plan& plan, const Options& options) {
    bool ok = true;
    const auto read = [&](const char* key, auto& out, const auto& parse) {
        const auto parsed = parseOption(options, key, out, parse);
        ok = ok && parsed.has_value();
        out = parsed.value_or(out);
    };
    std::uint64_t vox = 0;  // 0 or 1
    std::uint64_t bytes = plan.cell.file_bytes;
    read("dial-hz", plan.cell.radios.dial_hz, parseNumber);
    read("clock-ppm", plan.cell.radios.clock_ppm, parseNumber);
    read("vox", vox, parseCount);
    read("file-bytes", bytes, parseCount);
    read("timeout-s", plan.cell.timeout_s, parseNumber);
    read("seeds", plan.seeds, parseCount);
    read("seed", plan.first_seed, parseCount);
    read("jobs", plan.jobs, parseCount);
    read("require", plan.required, parseCount);
    plan.cell.radios.vox = vox == 1;
    if (!std::in_range<std::size_t>(bytes)) return false;
    plan.cell.file_bytes = static_cast<std::size_t>(bytes);
    if (const auto found = options.find("short-attempts"); found != options.end()) {
        const auto roles = parseList(found->second);
        ok = ok && roles && roles->size() == 2;
        for (std::size_t role = 0; ok && role < 2; ++role) {
            const auto attempts = parseCount(roles->at(role));
            ok = attempts && *attempts <= std::numeric_limits<int>::max();
            plan.cell.short_attempts.at(role) = static_cast<int>(attempts.value_or(0));
        }
    }
    if (const auto found = options.find("contention"); found != options.end()) {
        const auto contention = contentionOf(found->second);
        ok = ok && contention.has_value();
        plan.cell.contention = contention.value_or(Contention::None);
    }
    if (const auto found = options.find("cell"); found != options.end()) plan.label = found->second;
    if (const auto found = options.find("outcomes"); found != options.end())
        plan.outcomes = found->second;
    return ok && vox <= 1 && bytes > 0 && plan.seeds > 0 && plan.jobs > 0 &&
           plan.jobs <= kMaxJobs && plan.cell.timeout_s > 0.0 &&
           clockFits(plan.cell.radios.clock_ppm);
}

std::variant<Plan, Refusal> planOf(const Options& options) {
    Plan plan;
    if (const auto found = options.find("fading"); found != options.end())
        plan.fading_name = found->second;
    const auto fading = fadingOf(plan.fading_name);
    if (!fading) return Refusal{"--fading awgn|good|moderate|poor"};
    plan.cell.fading = *fading;
    if (!readSettings(plan, options))
        return Refusal{"a number that does not parse whole, or out of its range (see the source)"};
    if (!readNamedChirps(plan, options))
        return Refusal{"--frame3-chirp and --frame4-chirp full|short"};
    if ((plan.cell.frame3_chirp || plan.cell.frame4_chirp) &&
        (options.contains("arm") || plan.cell.contention != Contention::None))
        return Refusal{
            "--frame3-chirp and --frame4-chirp measure a short call's frames: "
            "--contention none, no --arm"};
    if (auto refusal = configureCalls(plan, options)) return *refusal;
    if (auto refusal = configureCells(plan, options)) return *refusal;
    if (plan.arm.empty()) return plan;
    if (auto refusal = callCellsRefusal(plan.cells)) return *refusal;
    return plan;
}

// Each seed's run, `jobs` at a time; runs[i] is seed first_seed + i.
std::vector<TransferResult> runAll(const TransferCell& cell, const Plan& plan) {
    std::vector<TransferResult> runs(plan.seeds);
    runSeeds(runs.size(), plan.jobs,
             [&](std::size_t i) { runs[i] = runTransfer(cell, plan.first_seed + i); });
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
        case engine::TransferEnd::PeerUnidentified:
            return "peer unidentified";
        case engine::TransferEnd::None:
            break;
    }
    return "none";
}

// The M3 report, its table and its stderr lines, names the stations: its calls are A to B, A the
// sender and B the receiver (whole calls alone swap them).

// A failed run's cause: the handshake, the end that failed first's TransferEnd (A's if both, as
// the sender's verdict ends the transfer), or the timeout.
std::string causeOf(const TransferResult& run) {
    if (run.sender_call_failed) return "handshake";
    if (run.sender_failed) return std::string("A: ") + nameOf(run.sender_end);
    if (run.receiver_failed) return std::string("B: ") + nameOf(run.receiver_end);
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
                 "| A key-downs (mean) | B DQPSK / spread decoded of found "
                 "| B TransferFailed | A ACKs answered / decoded / windows | unanswered windows % "
                 "| ACK faults | failed seeds |\n"
              << "| ---: | --- | ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | "
                 "---: | ---: | ---: | ---: | ---: | --- |\n";
}

// Each robust modem's frames as decoded/found, in the table's order, `separator` before each but
// the first (`named`: each with its modem's name, " DQPSK 3/4 spread 0/0").
std::string framesText(std::span<const FrameCount> frames, const char* separator, bool named) {
    std::ostringstream text;
    for (std::size_t row = 0; row < frames.size(); ++row) {
        if (named || row > 0) text << separator;
        if (named) text << sweep::kRobustModemNames.at(row) << " ";
        text << frames[row].decoded << "/" << frames[row].found;
    }
    return text.str();
}

// One row; each failed seed's details go to stderr, for the bug report. Returns the delivered.
// A failed seed's details, for the bug report.
void reportFailure(std::uint64_t seed, double snr, const TransferResult& run) {
    std::cerr << "seed " << seed << " at " << snr << " dB: " << causeOf(run) << "; A sent "
              << run.sender_sent << " failed at " << run.sender_failed_s << " s (last decoded "
              << run.sender_last_decoded_s << " s), B received " << run.receiver_received
              << " failed at " << run.receiver_failed_s << " s (last decoded "
              << run.receiver_last_decoded_s << " s), file matches " << run.file_matches
              << ", connected at " << run.connected_s << " s, A key-downs " << run.sender_keydowns
              << ", B decoded/found" << framesText(run.receiver_frames, " ", true)
              << ", A ACKs answered/decoded/windows " << run.sender_ack_answered << "/"
              << run.sender_ack_decoded << "/" << run.sender_ack_windows << " (last answered "
              << run.sender_last_answered_s << " s, key-downs since "
              << run.sender_keydowns_since_answered << ")\n";
}

// Every ACK fault in a run, delivered or not: a decoded word that answered nothing, or a window
// set too late to search. Each is a bug report for the engine.
void reportAckFaults(std::uint64_t seed, double snr, const TransferResult& run) {
    for (const double start_s : run.sender_unanswered_s)
        std::cerr << "ACK FAULT seed " << seed << " at " << snr
                  << " dB: a decoded word answered nothing, window start " << start_s << " s\n";
    if (run.sender_ack_late > 0)
        std::cerr << "ACK FAULT seed " << seed << " at " << snr << " dB: " << run.sender_ack_late
                  << " windows set too late to search\n";
}

// One row's runs, tallied: the delivered runs' times, every run's key-downs and frames.
struct Tally {
    std::vector<double> goodput;
    std::vector<double> transfer;
    std::vector<double> connect;
    double keydowns = 0.0;
    std::array<FrameCount, phy::kRobustModulations.size()> receiver_frames{};  // every run's
    int receiver_failures = 0;
    std::array<int, 4> acks{};  // the sender's ACK windows: answered, decoded, all, faults
    std::ostringstream failed;

    void add(const Plan& plan, double snr, std::uint64_t seed, const TransferResult& run) {
        keydowns += run.sender_keydowns;
        acks[0] += run.sender_ack_answered;
        acks[1] += run.sender_ack_decoded;
        acks[2] += run.sender_ack_windows;
        acks[3] += run.sender_ack_late + static_cast<int>(run.sender_unanswered_s.size());
        reportAckFaults(seed, snr, run);
        for (std::size_t row = 0; row < receiver_frames.size(); ++row) {
            receiver_frames.at(row).found += run.receiver_frames.at(row).found;
            receiver_frames.at(row).decoded += run.receiver_frames.at(row).decoded;
        }
        if (run.delivered) {
            goodput.push_back(goodputBps(run, plan.cell.file_bytes));
            transfer.push_back(run.sent_s - run.connected_s);
            connect.push_back(run.connected_s);
            return;
        }
        failed << seed << " ";
        receiver_failures += run.receiver_failed ? 1 : 0;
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
    line << tally.keydowns / static_cast<double>(runs.size()) << " | "
         << framesText(tally.receiver_frames, " / ", false) << " | " << tally.receiver_failures
         << " | ";
    const std::array<int, 4>& acks = tally.acks;
    const double unanswered =
        acks[2] > 0 ? 100.0 * (1.0 - static_cast<double>(acks[0]) / acks[2]) : 0.0;
    line << acks[0] << "/" << acks[1] << "/" << acks[2] << " | " << unanswered << " | " << acks[3]
         << " | " << tally.failed.str() << "|\n";
    std::cout << line.str() << std::flush;  // a long sweep shows each row as it ends
    return tally.goodput.size();
}

// A forced chirp's column: full or short; empty, rate names it.
std::string chirpName(const std::optional<sync::ChirpLength>& chirp) {
    if (!chirp) return "";
    return *chirp == sync::ChirpLength::Short ? "short" : "full";
}

// The study's columns for a cell, every input as the command line gave it.
StudyCell studyCellOf(const Plan& plan, const TransferCell& cell) {
    const auto text = [](double value) {
        std::ostringstream out;
        out << value;
        return out.str();
    };
    return {.file_bytes = cell.file_bytes,
            .cell = plan.label,
            .channel = plan.fading_name,
            .snr_db = text(cell.paths[0].snr_db),
            .dial_hz = text(cell.radios.dial_hz),
            .clock_ppm = text(cell.radios.clock_ppm),
            .vox = cell.radios.vox,
            .caller_short = cell.short_attempts[0],
            .callee_short = cell.short_attempts[1],
            .contention = cell.contention,
            .frame3_chirp = chirpName(cell.frame3_chirp),
            .frame4_chirp = chirpName(cell.frame4_chirp)};
}

int sweep(const Plan& plan) {
    StudyFile outcomes(plan.outcomes);
    if (!outcomes.ok()) {
        std::cerr << "transfer_sweep: --outcomes " << plan.outcomes << " cannot be appended\n";
        return 4;
    }
    printHeader();
    bool short_of_required = false;
    // The markdown rows' cells are A to B at one SNR both ways (configureCalls).
    for (const TransferCell& cell : plan.cells) {
        const double snr = cell.paths[0].snr_db;
        const std::vector<TransferResult> runs = runAll(cell, plan);
        const std::uint64_t delivered = printRow(plan, snr, runs);
        short_of_required = short_of_required || delivered < plan.required;
        for (std::size_t i = 0; i < runs.size(); ++i)
            outcomes.write(studyCellOf(plan, cell), plan.first_seed + i, runs[i].calls);
    }
    outcomes.close();
    if (!outcomes.ok()) {
        std::cerr << "transfer_sweep: --outcomes " << plan.outcomes << " was not written whole\n";
        return 4;
    }
    return short_of_required ? 3 : 0;
}

int run(const std::vector<std::string>& args) {
    static const std::set<std::string> known{
        "snr-db",   "fading",         "dial-hz",      "clock-ppm",   "vox",       "file-bytes",
        "seeds",    "seed",           "jobs",         "timeout-s",   "require",   "arm",
        "rung",     "geometry",       "out",          "snr-ba-db",   "direction", "level",
        "level-ba", "short-attempts", "contention",   "cell",        "outcomes",  "slow-fade",
        "wish",     "timeline",       "frame3-chirp", "frame4-chirp"};
    const std::optional<Options> options = parseOptions(args, known);
    const std::variant<Plan, Refusal> plan =
        options ? planOf(*options)
                : Refusal{"an unknown or repeated option, or an option without its value"};
    if (const auto* refusal = std::get_if<Refusal>(&plan)) {
        std::cerr << "transfer_sweep: " << refusal->reason
                  << "\nusage: transfer_sweep --snr-db S[,S...] [options] (see the source)\n";
        return 2;
    }
    const Plan& accepted = std::get<Plan>(plan);
    const Radios& radios = accepted.cell.radios;
    std::cerr << "transfer_sweep: dial " << radios.dial_hz << " Hz, clocks " << radios.clock_ppm
              << " ppm apart, keying " << (radios.vox ? "vox" : "ptt") << '\n';
    return accepted.arm.empty() ? sweep(accepted) : measureCalls(accepted);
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
