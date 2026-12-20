#include "robust_fer/control_sweep.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "robust_fer/chirp_row.hpp"
#include "robust_fer/control.hpp"
#include "robust_fer/measure_frames.hpp"
#include "robust_fer/plan.hpp"
#include "sweep_common/if_filter.hpp"
#include "sweep_common/options.hpp"
#include "sweep_common/outcomes.hpp"
#include "sweep_common/robust_names.hpp"
#include "sweep_common/statistics.hpp"
#include "tx/control_tx.hpp"

namespace ultra::robustfer {

namespace {

struct ControlPlan {
    Plan sweep;
    std::string name;
    CallCase kind;
};

// The paired study reserves disjoint streams for frames and independent one-minute windows.
bool validPanel(const Plan& plan, bool noise) {
    constexpr std::uint64_t kFirstFrame = 72001;
    constexpr std::uint64_t kFirstWindow = kFirstFrame + 500;
    constexpr std::uint64_t kEnd = kFirstWindow + 1500;
    const auto first = noise ? kFirstWindow : kFirstFrame;
    const auto end = noise ? kEnd : kFirstWindow;
    return plan.seed >= first && plan.seed < end && plan.frames <= end - plan.seed;
}

std::optional<ControlPlan> controlPlan(std::span<const std::string> args) {
    const std::map<std::string, CallCase> cases{{"connect", CallCase::Connect},
                                                {"answer", CallCase::Answer},
                                                {"disconnect", CallCase::Disconnect},
                                                {"listen", CallCase::Listen},
                                                {"peer", CallCase::Peer}};
    const auto options =
        sweep::parseOptions(args, {"control", "modem", "snr-db", "frames", "seed", "jobs", "fading",
                                   "dial-hz", "clock-ppm", "if-filter", "outcomes"});
    if (!options || !options->contains("control") || !options->contains("modem") ||
        !options->contains("seed") || !options->contains("frames"))
        return std::nullopt;
    const auto which = cases.find(options->at("control"));
    const auto label = sweep::robustModemName(tx::kControlModulation);
    if (which == cases.end() || !label || *label != options->at("modem")) return std::nullopt;
    const bool noise = listening(which->second);
    Plan plan;
    if (!readSweep(*options, plan) || !validPanel(plan, noise)) return std::nullopt;
    if (noise) {
        for (const auto* key :
             {"snr-db", "fading", "dial-hz", "clock-ppm", "if-filter", "outcomes"})
            if (options->contains(key)) return std::nullopt;
    } else if (plan.snrs.empty() || (options->contains("outcomes") && plan.outcomes.empty())) {
        return std::nullopt;
    }
    plan.tx_label = *label;
    return ControlPlan{plan, which->first, which->second};
}

// Keep call kind and clock in the pairing key. Rung zero means no DATA rung.
void writePoint(const ControlPlan& control, const std::string& snr,
                std::span<const ControlResult> rows, sweep::OutcomeFile& outcomes) {
    const Plan& plan = control.sweep;
    const std::string geometry = "control/" + control.name + "/ppm" + sweep::exact(plan.clock_ppm);
    const std::string filter = sweep::ifFilterText(plan.if_filter);
    const std::string dial = sweep::exact(plan.dial_hz);
    const std::string zero = "0";
    std::vector<std::uint8_t> bits;
    bits.reserve(rows.size());
    for (const auto& row : rows)
        bits.push_back(row.decoded ? sweep::kFrameDecoded : 0);
    outcomes.write({.rung = kNoRung.value,
                    .geometry = geometry.c_str(),
                    .channel = plan.fading,
                    .if_filter = filter,
                    .dial_hz = dial,
                    .pilot_spacing = 0,
                    .advance = zero,
                    .lock_error = zero,
                    .prior = "none",
                    .noise = "sim",
                    .tx = plan.tx_label,
                    .snr_db = snr},
                   bits, plan.seed);
}

void printFrame(const std::string& point, std::uint64_t seed, const ControlResult& row) {
    std::cout << point << ',' << seed << ',' << row.decoded << ',' << row.finish_only << ','
              << row.found << ',' << row.chirps << ',' << row.failures << ',' << row.rejected << ','
              << row.accepted << ',' << row.at_finish << ',' << row.wrong << ',' << row.connects
              << ',' << row.live_work.reads << ',' << row.live_work.rereads << ','
              << row.finish_work.reads << ',' << row.finish_work.rereads << ','
              << sweep::exact(row.rx_s) << ',' << sweep::exact(row.longest_push_s) << ','
              << sweep::exact(row.finish_s) << ',';
    if (row.decision) {
        const auto& push = row.decision->push;
        std::cout << row.decision->latency_samples << ',' << sweep::exact(push.push_s) << ','
                  << push.work.reads << ',' << push.work.rereads << ',' << push.at;
    } else {
        std::cout << ",,,,";
    }
    std::cout << ',';
    const char* separator = "";
    for (const auto& push : row.work_pushes) {
        std::cout << separator << push.at << '/' << push.work.reads << '/' << push.work.rereads
                  << '/' << sweep::exact(push.push_s);
        separator = " ";
    }
    std::cout << ',';
    if (row.decision) std::cout << sweep::robustModemName(row.decision->modem).value_or("unknown");
    std::cout << '\n';
}

bool runPoint(const ControlPlan& control, double snr, sweep::OutcomeFile& outcomes) {
    const Plan& plan = control.sweep;
    ControlSetup setup{setupOf(plan, kNoRung), control.kind};
    setup.channel.snr_db = snr;
    const bool noise = listening(control.kind);
    const auto rows = measureFrames<ControlRunner>(setup, plan.frames, plan.seed, plan.jobs);
    const std::string level = noise ? "" : sweep::exact(snr);
    const std::string point = outcomes.run() + "," + control.name + "," + plan.tx_label + "," +
                              plan.fading + "," + sweep::ifFilterText(plan.if_filter) + "," +
                              sweep::exact(plan.dial_hz) + "," + sweep::exact(plan.clock_ppm) +
                              "," + level;
    for (std::size_t i = 0; i < rows.size(); ++i)
        printFrame(point, plan.seed + i, rows[i]);
    if (!noise) writePoint(control, level, rows, outcomes);
    if (!std::cout.flush() || !outcomes.ok()) throw std::runtime_error("control output failed");
    return std::ranges::any_of(
        rows, [](const ControlResult& row) { return row.wrong != 0 || row.finish_only; });
}

}  // namespace

int controlSweep(std::span<const std::string> args) {
    if (args.size() == 2 && args.back() == "self-test") return controlSelfTest();
    if (args.size() >= 2 && args[1] == "chirp-row") return chirpRowSweep(args);
    if (args.size() >= 2 &&
        (args[1] == "short3" || args[1] == "call-signature" || args[1] == "answer-signature"))
        return shortSweep(args);
    const auto control = controlPlan(args);
    if (!control) {
        std::fputs(
            "usage: robust_fer --control connect|answer|disconnect|listen|peer "
            "--modem spread --seed N --frames N [--jobs N] "
            "[--snr-db S[,S...] and channel options for signals]\n",
            stderr);
        return 2;
    }
    sweep::OutcomeFile outcomes(control->sweep.outcomes);
    if (!outcomes.ok()) throw std::runtime_error("cannot append control outcomes");
    std::cout << "run,control,tx,channel,if_filter,dial_hz,clock_ppm,snr_db,seed,decoded,"
                 "finish_only,found,chirps,failures,rejected,accepted,at_finish,wrong,connects,"
                 "live_reads,live_rereads,finish_reads,finish_rereads,live_s,longest_push_s,"
                 "finish_s,latency_samples,decision_s,decision_reads,decision_rereads,"
                 "decision_at,work_pushes,decision_modem\n";
    bool unsafe = false;
    if (listening(control->kind)) unsafe = runPoint(*control, 0.0, outcomes);
    for (const double snr : control->sweep.snrs)
        unsafe = runPoint(*control, snr, outcomes) || unsafe;
    outcomes.close();
    if (!outcomes.ok()) throw std::runtime_error("cannot close control outcomes");
    return unsafe ? 3 : 0;
}

}  // namespace ultra::robustfer
