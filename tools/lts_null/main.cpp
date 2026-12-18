// lts_null: S7's false-candidate study (docs/study/s7_structure/README.md, False candidates;
// docs/design/tools.md, lts_null). Reply windows of one scene alone, each searched as rx searches
// it, counted per window: never per start.

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <format>
#include <fstream>
#include <iostream>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "lts_null/window.hpp"
#include "sweep_common/options.hpp"
#include "sweep_common/reply_window.hpp"

namespace ultra::ltsnull {

namespace {

constexpr std::uint64_t kMaxWindows = 1000000;

struct Plan {
    std::string geometry_name;
    phy::OfdmGeometry geometry;
    std::string scene_name;
    Scene scene;
    std::uint64_t seed;
    std::uint64_t windows;
    double false_per_window;  // the search's budget: rx's 10^-3, larger to check the counting
    std::string outcomes;     // the per-window table, when asked for
};

std::optional<Plan> parse(std::span<const std::string> args) {
    const auto options = sweep::parseOptions(
        args, {"geometry", "scene", "seed", "windows", "false-per-window", "outcomes"});
    if (!options) return std::nullopt;
    const auto get = [&](const std::string& key, const std::string& fallback) {
        return options->contains(key) ? options->at(key) : fallback;
    };
    const std::string geometry = get("geometry", "wide");
    const std::string scene = get("scene", "white");
    const auto seed = sweep::parseCount(get("seed", ""));
    const auto windows = sweep::parseCount(get("windows", "1250"));
    const auto budget = sweep::parseNumber(get("false-per-window", "0.001"));
    if ((geometry != "wide" && geometry != "narrow") || (scene != "white" && scene != "silence") ||
        !seed || !windows || *windows == 0 || *windows > kMaxWindows || !budget ||
        !(*budget > 0.0 && *budget < 1.0) ||
        (options->contains("outcomes") && options->at("outcomes").empty()))
        return std::nullopt;
    return Plan{.geometry_name = geometry,
                .geometry = geometry == "wide" ? phy::kWideOfdm : phy::kNarrowOfdm,
                .scene_name = scene,
                .scene = scene == "white" ? Scene::White : Scene::Silence,
                .seed = *seed,
                .windows = *windows,
                .false_per_window = *budget,
                .outcomes = get("outcomes", "")};
}

// Windows with any of each count, and the largest statistic over them all.
struct Tally {
    std::uint64_t crossings = 0;
    std::uint64_t retained = 0;
    std::uint64_t reads = 0;
    double max_statistic = 0.0;
};

void run(const Plan& plan) {
    const sync::LtsSearch search = nullSearch(plan.geometry, plan.false_per_window);
    std::ofstream table;
    if (!plan.outcomes.empty()) {
        table.open(plan.outcomes);
        if (!table) throw std::runtime_error("cannot open " + plan.outcomes);
        table << "geometry,scene,seed,window,starts,false_per_window,threshold,cfo_hz,"
                 "crossings,retained,reads,max_statistic\n";
    }
    const sim::Random root =
        sim::Random(plan.seed).child(plan.geometry_name).child(plan.scene_name);
    Tally tally;
    for (std::uint64_t w = 0; w < plan.windows; ++w) {
        const WindowCounts c =
            nullWindow(search, plan.scene, root.child(std::format("window {}", w)));
        tally.crossings += c.crossings > 0 ? 1 : 0;
        tally.retained += c.retained > 0 ? 1 : 0;
        tally.reads += c.reads > 0 ? 1 : 0;
        tally.max_statistic = std::max(tally.max_statistic, c.max_statistic);
        // Default floating-point formatting round-trips the budget and threshold.
        if (table.is_open())
            table << std::format("{},{},{},{},{},{},{},{:.6f},{},{},{},{:.6f}\n",
                                 plan.geometry_name, plan.scene_name, plan.seed, w,
                                 sweep::kReplyStarts, plan.false_per_window, search.threshold(),
                                 c.cfo_hz, c.crossings, c.retained, c.reads, c.max_statistic);
    }
    if (table.is_open() && !table.flush())
        throw std::runtime_error("cannot write " + plan.outcomes);
    std::cout << std::format(
        "lts_null {} {} seed {}: {} windows at threshold {:.5f}; windows with crossings {}, "
        "retained {}, reads {}; largest statistic {:.5f}\n",
        plan.geometry_name, plan.scene_name, plan.seed, plan.windows, search.threshold(),
        tally.crossings, tally.retained, tally.reads, tally.max_statistic);
}

}  // namespace

}  // namespace ultra::ltsnull

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        const auto plan = ultra::ltsnull::parse(args);
        if (!plan) {
            std::cerr
                << "usage: lts_null --seed S [--geometry wide|narrow] [--scene white|silence] "
                   "[--windows 1250] [--outcomes FILE]\n";
            return 2;
        }
        ultra::ltsnull::run(*plan);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "lts_null: %s\n", error.what());
        return 1;
    } catch (...) {
        std::fputs("lts_null: unknown failure\n", stderr);
        return 1;
    }
    return 0;
}
