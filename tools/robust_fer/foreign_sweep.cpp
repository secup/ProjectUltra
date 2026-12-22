#include "robust_fer/foreign_sweep.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <optional>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "fec/rs16.hpp"
#include "robust_fer/frame.hpp"
#include "robust_fer/measure_frames.hpp"
#include "robust_fer/plan.hpp"
#include "sweep_common/options.hpp"
#include "sweep_common/outcomes.hpp"

namespace ultra::robustfer {
namespace {

struct Range {
    const char* name;
    std::optional<ForeignKind> kind;
    std::uint64_t first;
    std::uint64_t count;
};

constexpr std::array kRanges{Range{"mixture", ForeignKind::Mixture, 1'000'000, 30'000},
                             Range{"opposite", ForeignKind::Opposite, 1'030'000, 5000},
                             Range{"one_bit", ForeignKind::OneBit, 1'035'000, 5000},
                             Range{"classes", ForeignKind::Classes, 1'040'000, 5000},
                             Range{"near_far", ForeignKind::NearFar, 1'045'000, 5000},
                             Range{"two_callers", ForeignKind::TwoCallers, 1'050'000, 2500},
                             Range{"legacy", ForeignKind::Legacy, 1'055'000, 5000},
                             Range{"noise", std::nullopt, 1'060'000, 96}};

std::optional<ForeignPlan> foreignPlan(std::span<const std::string> args) {
    const auto options = sweep::parseOptions(
        args, {"foreign", "seed", "frames", "jobs", "outcomes", "cell", "margins"});
    if (!options) return std::nullopt;
    for (const auto* key : {"foreign", "seed", "frames", "cell", "outcomes"})
        if (!options->contains(key) || options->at(key).empty()) return std::nullopt;
    Plan plan;
    if (!readSweep(*options, plan)) return std::nullopt;
    const auto& cell = options->at("cell");
    constexpr auto kChars = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-";
    if (cell.find_first_not_of(kChars) != std::string::npos) return std::nullopt;
    for (const auto& range : kRanges) {
        if (range.name != options->at("foreign")) continue;
        const auto end = range.first + range.count;
        if (plan.seed < range.first || plan.seed >= end || plan.frames > end - plan.seed)
            return std::nullopt;
        std::string margins;
        if (options->contains("margins")) {
            margins = options->at("margins");
            if (range.kind || margins.empty() || margins == plan.outcomes) return std::nullopt;
        } else if (!range.kind) {
            return std::nullopt;
        }
        return ForeignPlan{range.kind, range.name, cell,        plan.outcomes,
                           margins,    plan.seed,  plan.frames, plan.jobs};
    }
    return std::nullopt;
}

void checkWanted() {
    const ForeignPlan plan{ForeignKind::NearFar, "near_far", "test", "", "", 1, 1, 1};
    const wire::Signature sent{
        wire::SignatureKind::Answer, {0xABCDEF}, 3, wire::ControlCode::Bits224};
    ForeignResult row{
        .sent =
            Opportunity{
                .listener = {kReceiver, stationCall("K0GTVDU"), std::nullopt},
                .snr_db = 20.0,
                .traffic = wire::Signature{wire::SignatureKind::Call, {0x123456}, 2, std::nullopt},
                .other = Overlap{sent, -10.0, true}},
        .reply = {}};
    row.reply.decoded = 1;
    row.reply.keyed = 1;
    const auto render = [&](std::optional<wire::Signature> first) {
        row.reply.first = first;
        std::ostringstream out;
        std::ostringstream side;
        ForeignTables{out, side, "r"}.write(plan, 1, row);
        if (!side.str().empty()) throw std::runtime_error("non-noise row wrote margins");
        return out.str();
    };
    const std::string prefix = "r,test,1,near_far,call,awgn,20,window,123456,2,,-10,1,0,0,0,0,";
    if (render(sent) != prefix + "0,1,1,0,,,0\n")
        throw std::runtime_error("wanted frame miscounted");
    row.reply.replied = true;
    if (render(sent) != prefix + "0,0,1,0,,,0\n") throw std::runtime_error("charged invited reply");
    row.reply.keyed = 2;
    if (render(sent) != prefix + "0,1,2,0,,,0\n") throw std::runtime_error("lost extra key-down");
    row.reply.keyed = 1;
    auto wrong = sent;
    ++wrong.deaf_after_class;
    const auto miss = prefix + "1,1,1,1,,,0\n";
    if (render(wrong) != miss || render(std::nullopt) != miss)
        throw std::runtime_error("wrong class or late hit");
    wrong = sent;
    wrong.reply_code = wire::ControlCode::Bits336;
    if (render(wrong) != miss) throw std::runtime_error("wrong reply code credited");
    wrong = sent;
    wrong.first_burst_cap = wire::kFirstBurstCaps.front();
    if (render(wrong) != miss) throw std::runtime_error("wrong first-burst cap credited");
    wrong = sent;
    wrong.reply_short = true;
    if (render(wrong) != miss) throw std::runtime_error("wrong chirp request credited");
}

class ForeignRunner {
   public:
    explicit ForeignRunner(const ForeignPlan& plan) : kind_(plan.kind) {}

    ForeignResult run(std::uint64_t seed) const {
        if (!kind_) return {std::nullopt, listenToNoise(seed, 3600)};
        const auto point = drawForeign(*kind_, seed);
        const auto first = trafficAudio(point.traffic);
        const auto second =
            point.other ? trafficAudio(point.other->signature) : std::vector<float>{};
        std::vector<Transmission> signals{{first, point.snr_db}};
        if (point.other) signals.push_back({second, point.other->snr_db});
        return {point, listenTo(point.listener, signals, seed)};
    }

   private:
    std::optional<ForeignKind> kind_;
};

// Two off-map opportunities through the same workers and row writer used by
// the command. Keep the observations in memory and impose no study verdict.
void checkWorkers() {
    const ForeignPlan plan{ForeignKind::TwoCallers, "two_callers", "test", "", "", 1, 2, 2};
    const auto rows = measureFrames<ForeignRunner>(plan, plan.frames, plan.first, plan.jobs);
    std::ostringstream main;
    std::ostringstream side;
    const ForeignTables tables{main, side, "r"};
    auto seed = plan.first;
    for (const auto& row : rows) {
        if (!row.sent || !row.sent->other || row.sent->other->wanted)
            throw std::runtime_error("missing simultaneous caller");
        const auto expected = drawForeign(ForeignKind::TwoCallers, seed);
        const auto& first = std::get<wire::Signature>(row.sent->traffic);
        if (first.station != std::get<wire::Signature>(expected.traffic).station)
            throw std::runtime_error("worker order changed the stream");
        tables.write(plan, seed++, row);
    }
    if (!main.str().starts_with("r,test,1,two_callers,call,") ||
        main.str().find("\nr,test,2,two_callers,call,") == std::string::npos || !side.str().empty())
        throw std::runtime_error("wrong simultaneous caller rows");
}

}  // namespace

const char* noiseChannel(std::uint64_t seed) {
    constexpr auto kNoise = kRanges.back();
    constexpr std::array kNames{"awgn", "good", "moderate", "poor"};
    static_assert(!kNoise.kind && kNoise.count % kNames.size() == 0);
    if (seed < kNoise.first || seed - kNoise.first >= kNoise.count)
        throw std::out_of_range("not a noise seed");
    return kNames.at((seed - kNoise.first) / (kNoise.count / kNames.size()));
}

// Exercise the public schemas with constructed observations, without running
// a registered trial or creating an outcomes file.
void checkForeignSweep() {
    checkWanted();
    checkWorkers();
    std::vector<std::string> args{"--foreign", "two_callers", "--seed", "1052499",    "--frames",
                                  "1",         "--cell",      "test",   "--outcomes", "unused"};
    if (!foreignPlan(args)) throw std::runtime_error("last simultaneous trial refused");
    args[5] = "2";
    if (foreignPlan(args)) throw std::runtime_error("unused study seed accepted");
    args[1] = "noise";
    args[3] = "1060095";
    args[5] = "1";
    if (foreignPlan(args)) throw std::runtime_error("noise without a margin table");
    args.insert(args.end(), {"--margins", "unused"});
    if (foreignPlan(args)) throw std::runtime_error("noise tables share a file");
    args.back() = "side";
    const auto plan = foreignPlan(args);
    if (!plan) throw std::runtime_error("last noise stream refused");
    ForeignResult row{};
    row.reply.noise_s = 3600;
    row.reply.work = {
        .reads = 4,
        .chirps = 2,
        .candidates = 2,
        .signatures = {{fec::kCallSignatureCode, -4.5}, {fec::kCallSignatureCode, std::nullopt}}};
    std::ostringstream out;
    std::ostringstream side;
    ForeignTables{out, side, "r"}.write(*plan, plan->first, row);
    if (out.str() != "r,test,1060095,noise,noise,poor,,idle,,,,,0,2,2,4,0,0,0,,,3600,-4.5,2\n" ||
        side.str() != "r,test,1060095,0,call,-4.5\nr,test,1060095,1,call,\n")
        throw std::runtime_error("noise table or margin mismatch");
    args[5] = "2";
    if (foreignPlan(args)) throw std::runtime_error("past the noise range");
}

int foreignSweep(std::span<const std::string> args) {
    if (args.size() == 2 && args.back() == "self-test") return foreignSelfTest();
    const auto plan = foreignPlan(args);
    if (!plan) {
        std::fputs(
            "usage: robust_fer --foreign mixture|opposite|one_bit|classes|near_far|"
            "two_callers|legacy|noise --seed N --frames N [--jobs N] --outcomes FILE "
            "--cell NAME [--margins FILE for noise]\n",
            stderr);
        return 2;
    }
    std::ofstream out;
    std::ofstream margins;
    if (sweep::openAppend(plan->outcomes, kForeignHeader, out) ||
        (!plan->kind && sweep::openAppend(plan->margins, kMarginHeader, margins))) {
        std::fputs("robust_fer: cannot append foreign outcomes\n", stderr);
        return 4;
    }
    const ForeignTables tables{out, margins, sweep::runId()};
    const auto rows = measureFrames<ForeignRunner>(*plan, plan->frames, plan->first, plan->jobs);
    auto seed = plan->first;
    for (const auto& row : rows)
        tables.write(*plan, seed++, row);
    if (!plan->kind) margins.close();
    out.close();
    if (!out || !margins) throw std::runtime_error("writing foreign outcomes failed");
    return 0;
}

}  // namespace ultra::robustfer
