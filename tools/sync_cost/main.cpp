#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "sweep_common/options.hpp"
#include "sync_cost/report.hpp"

namespace ultra::synccost {

namespace {

std::optional<tx::OfdmPeakControl> clip(const std::string& value) {
    if (value == "off") return tx::OfdmPeakControl{1.0, 0, true};
    const auto args = sweep::parseNumbers(value);
    if (!args || args->size() != 2) return std::nullopt;
    const double passes = args->back();
    if (passes < 1 || passes > tx::kMaxPeakPasses || std::floor(passes) != passes)
        return std::nullopt;
    const tx::OfdmPeakControl control{args->front(), static_cast<int>(passes), true};
    if (!tx::isValid(control)) return std::nullopt;
    return control;
}

bool channel(Plan& plan) {
    if (plan.fading == "good")
        plan.setup.fading = sim::kItuGood;
    else if (plan.fading == "moderate")
        plan.setup.fading = sim::kItuModerate;
    else if (plan.fading == "poor")
        plan.setup.fading = sim::kItuPoor;
    else if (plan.fading != "awgn")
        return false;
    return true;
}

std::optional<Plan> parse(std::span<const std::string> args) {
    const auto options = sweep::parseOptions(
        args, {"rung", "snr-db", "frames", "seed", "fading", "geometry", "dial-hz", "clock-ppm",
               "order", "tx-clip", "outcomes", "noise-seconds"});
    if (!options) return std::nullopt;
    const auto get = [&](const std::string& key, const std::string& fallback = "") {
        return options->contains(key) ? options->at(key) : fallback;
    };
    const auto code = sweep::parseCount(get("rung"));
    if (!code || *code > kMaxRungCode) return std::nullopt;
    const auto* rung = rungOfCode({static_cast<std::uint8_t>(*code)});
    if (!rung || rung->waveform != Waveform::Ofdm) return std::nullopt;
    const auto geometry = get("geometry", "wide");
    const auto order = get("order", "down-up");
    if ((geometry != "wide" && geometry != "narrow") || (order != "up-down" && order != "down-up"))
        return std::nullopt;
    const auto frames = sweep::parseCount(get("frames", "200"));
    const auto seed = sweep::parseCount(get("seed", "1"));
    const auto noise = sweep::parseCount(get("noise-seconds", "0"));
    const auto dial = sweep::parseNumber(get("dial-hz", "7.3"));
    const auto clock = sweep::parseNumber(get("clock-ppm", "0"));
    const auto control = clip(get("tx-clip"));
    if (!frames || !*frames || *frames > 1000000 || !seed ||
        *seed > std::numeric_limits<std::uint64_t>::max() - (*frames - 1) || !dial ||
        std::abs(*dial) > sync::kMaxChirpCfoHz || !clock || std::abs(*clock) > 200.0 || !control ||
        !noise || *noise > 108000 || get("outcomes", "-").empty())
        return std::nullopt;
    auto snrs = sweep::parseNumbers(get("snr-db"));
    if (!snrs) return std::nullopt;
    std::ranges::sort(*snrs);
    // Same numerical range as ofdm_fer. Repeated levels would double-count the same trials.
    if (snrs->front() < -60.0 || snrs->back() > 120.0 ||
        std::ranges::adjacent_find(*snrs) != snrs->end())
        return std::nullopt;
    Plan plan{
        {*rung, geometry == "wide" ? phy::kWideOfdm : phy::kNarrowOfdm, std::nullopt, *control,
         order == "down-up" ? sync::ChirpOrder::DownUp : sync::ChirpOrder::UpDown, *dial, *clock},
        get("fading", "good"),
        *snrs,
        *frames,
        *seed,
        *noise,
        get("outcomes")};
    if (!channel(plan)) return std::nullopt;
    return plan;
}

}  // namespace

}  // namespace ultra::synccost

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        if (args.size() == 1 && args.front() == "--self-test") return ultra::synccost::selfTest();
        const auto plan = ultra::synccost::parse(args);
        if (!plan) {
            std::cerr << "usage: sync_cost --rung R --snr-db S[,S...] --tx-clip off|ratio,passes "
                         "[--geometry wide|narrow] [--order up-down|down-up] "
                         "[--fading awgn|good|moderate|poor] [--frames 200] [--seed 1] "
                         "[--dial-hz 7.3] [--clock-ppm 0] [--outcomes FILE] "
                         "[--noise-seconds 0..108000] or --self-test\n";
            return 2;
        }
        ultra::synccost::report(*plan);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "sync_cost: %s\n", error.what());
        return 1;
    } catch (...) {
        std::fputs("sync_cost: unknown failure\n", stderr);
        return 1;
    }
    return 0;
}
