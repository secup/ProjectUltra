#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <optional>
#include <ostream>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "robust_fer/control_sweep.hpp"
#include "robust_fer/measure_frames.hpp"
#include "robust_fer/plan.hpp"
#include "robust_fer/short_pair.hpp"
#include "sweep_common/options.hpp"
#include "sweep_common/outcomes.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"

namespace ultra::robustfer {
namespace {

constexpr auto kHeader = "run_id,cell,seed,role,channel,snr_db,code,sig_decoded,f3_decoded";

struct Comparison {
    Plan sweep;
    ShortPoint point{std::nullopt, wire::ControlCode::Bits336, std::nullopt, 0.0};
    std::string cell;
    std::string role;
};

// Assign each point one disjoint range. A worker can take any contiguous part
// of it. The stream map is fixed before either pilot or comparison is read.
bool inRange(const Comparison& trial) {
    constexpr std::array<std::string_view, 4> kOrder{"awgn", "good", "moderate", "poor"};
    constexpr std::uint64_t kPilot = 200;
    constexpr std::uint64_t kPairs = 1000;
    const auto& plan = trial.sweep;
    const auto within = [&](std::uint64_t start, std::uint64_t count) {
        return plan.seed >= start && plan.seed < start + count &&
               plan.frames <= start + count - plan.seed;
    };
    std::uint64_t pilot = 1'061'000;
    std::uint64_t paired = 1'070'000;
    for (const auto channel : kOrder) {
        const int low = channel == "awgn" ? -14 : -10;
        const int high = channel == "awgn" ? 0 : 10;
        for (int db = low; db <= high; db += 2) {
            if (!trial.point.role && channel == plan.fading && db == trial.point.snr_db)
                return within(pilot, kPilot);
            pilot += kPilot;
        }
        if (trial.point.role && channel == plan.fading) {
            const double snr = trial.point.snr_db;
            if (snr < low || snr > high || snr * 2 != std::floor(snr * 2)) return false;
            const bool answer = *trial.point.role == wire::SignatureKind::Answer;
            return within(paired + (answer ? kPairs : 0), kPairs);
        }
        paired += 2 * kPairs;
    }
    return false;
}

std::optional<Comparison> comparison(std::span<const std::string> args) {
    const auto options = sweep::parseOptions(args, {"control", "code", "snr-db", "frames", "seed",
                                                    "jobs", "fading", "outcomes", "cell"});
    if (!options) return std::nullopt;
    for (const auto* key : {"control", "code", "seed", "frames", "fading", "cell", "outcomes"})
        if (!options->contains(key) || options->at(key).empty()) return std::nullopt;
    Comparison trial;
    auto& plan = trial.sweep;
    if (!readSweep(*options, plan) || plan.snrs.size() != 1) return std::nullopt;
    plan.dial_hz = 0.0;
    trial.cell = options->at("cell");
    constexpr auto kChars = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-";
    if (trial.cell.find_first_not_of(kChars) != std::string::npos) return std::nullopt;
    const auto& control = options->at("control");
    if (control == "call-signature") {
        trial.role = "call";
        trial.point.role = wire::SignatureKind::Call;
    } else if (control == "answer-signature") {
        trial.role = "answer";
        trial.point.role = wire::SignatureKind::Answer;
    } else if (control == "short3") {
        trial.role = "pilot";
    } else {
        return std::nullopt;
    }
    if (options->at("code") != "336") return std::nullopt;  // 224 is for self-tests only
    trial.point.snr_db = plan.snrs.front();
    trial.point.fading = plan.profile;
    if (!inRange(trial)) return std::nullopt;
    return trial;
}

void writeRow(std::ostream& out, const std::string& run, const Comparison& trial,
              std::uint64_t seed, const ShortResult& row) {
    if (row.signature.has_value() != trial.point.role.has_value())
        throw std::runtime_error("signature verdict absent or unexpected");
    out << run << ',' << trial.cell << ',' << seed << ',' << trial.role << ',' << trial.sweep.fading
        << ',' << trial.point.snr_db << ','
        << (trial.point.code == wire::ControlCode::Bits336 ? 336 : 224) << ',';
    if (row.signature) out << static_cast<int>(*row.signature);
    out << ',' << static_cast<int>(row.frame3) << '\n';
}

}  // namespace

int shortSweep(std::span<const std::string> args) {
    const auto trial = comparison(args);
    if (!trial) {
        std::fputs(
            "usage: robust_fer --control short3|call-signature|answer-signature "
            "--code 336 --fading CHANNEL --snr-db S --seed N --frames N "
            "[--jobs N] --outcomes FILE --cell NAME (one registered point)\n",
            stderr);
        return 2;
    }
    const auto& plan = trial->sweep;
    std::ofstream out;
    if (sweep::openAppend(plan.outcomes, kHeader, out)) {
        std::fputs("robust_fer: cannot append short-call outcomes\n", stderr);
        return 4;
    }
    const auto run = sweep::runId();
    const auto rows = measureFrames<ShortRunner>(trial->point, plan.frames, plan.seed, plan.jobs);
    auto seed = plan.seed;
    for (const auto& row : rows)
        writeRow(out, run, *trial, seed++, row);
    out.close();
    if (!out) throw std::runtime_error("writing short-call outcomes failed");
    return 0;
}

// These are plan and serialization checks only. No registered stream is drawn.
void checkShortSweep() {
    const auto check = [](bool ok) {
        if (!ok) throw std::runtime_error("short-call plan or row mismatch");
    };
    std::vector<std::string> args{"--control",  "short3",  "--fading", "awgn", "--snr-db", "-14",
                                  "--seed",     "1061000", "--frames", "200",  "--code",   "336",
                                  "--outcomes", "unused",  "--cell",   "fit"};
    const auto pilot = comparison(args);
    if (!pilot) throw std::runtime_error("valid pilot plan refused");
    std::ostringstream out;
    writeRow(out, "run", *pilot, 1, {std::nullopt, true});
    check(out.str() == "run,fit,1,pilot,awgn,-14,336,,1\n");
    args[7] = "1061001";
    check(!comparison(args));  // crosses into the next point
    args[9] = "199";
    check(comparison(args).has_value());
    args[5] = "-12";
    check(!comparison(args));
    args[1] = "call-signature";
    args[5] = "-11.5";
    args[7] = "1070000";
    args[9] = "1000";
    args[15] = "test";
    const auto paired = comparison(args);
    if (!paired) throw std::runtime_error("valid comparison plan refused");
    std::ostringstream pair;
    writeRow(pair, "r", *paired, 2, {false, true});
    check(pair.str() == "r,test,2,call,awgn,-11.5,336,0,1\n");
    args[1] = "answer-signature";
    check(!comparison(args));
    args[3] = "poor";
    args[5] = "10";
    args[7] = "1077000";
    check(comparison(args).has_value());
    args[5] = "9.75";
    check(!comparison(args));
    args[5] = "10,8";
    check(!comparison(args));
    args[5] = "10";
    args[11] = "224";
    check(!comparison(args));
    args[11] = "336";
    args[15] = "bad,cell";
    check(!comparison(args));
    args[15] = "test";
    args.insert(args.end(), {"--seed", "1077000"});
    check(!comparison(args));
}

}  // namespace ultra::robustfer
