#include "robust_fer/foreign_sweep.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "fec/rs16.hpp"
#include "robust_fer/frame.hpp"
#include "robust_fer/plan.hpp"
#include "sweep_common/options.hpp"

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
    if (render(sent) != prefix + "0,1,0,,,0\n") throw std::runtime_error("wanted frame miscounted");
    auto wrong = sent;
    ++wrong.deaf_after_class;
    const auto miss = prefix + "1,1,1,,,0\n";
    if (render(wrong) != miss || render(std::nullopt) != miss)
        throw std::runtime_error("wrong class or late hit");
    wrong = sent;
    wrong.reply_code = wire::ControlCode::Bits336;
    if (render(wrong) != miss) throw std::runtime_error("wrong reply code credited");
}

}  // namespace

// Exercise the public schemas with constructed observations, without running
// a registered trial or creating an outcomes file.
void checkForeignSweep() {
    checkWanted();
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
    if (out.str() != "r,test,1060095,noise,noise,poor,,idle,,,,,0,2,2,4,0,0,0,,3600,-4.5,2\n" ||
        side.str() != "r,test,1060095,0,call,-4.5\nr,test,1060095,1,call,\n")
        throw std::runtime_error("noise table or margin mismatch");
    args[5] = "2";
    if (foreignPlan(args)) throw std::runtime_error("past the noise range");
}

}  // namespace ultra::robustfer
