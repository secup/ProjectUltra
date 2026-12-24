#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "rx/short_read.hpp"
#include "sweep_common/options.hpp"
#include "sync/lts_placement.hpp"
#include "sync_cost/report.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_burst.hpp"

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

struct TxClip {
    tx::OfdmPeakControl control;
    bool station;
};

// --tx-clip station: the rung as the station sends it, its held clip and final limit.
std::optional<TxClip> txClip(const std::string& value, const phy::OfdmGeometry& geometry,
                             const Rung& rung) {
    if (value == "station") {
        if (!tx::ofdmClip(geometry, rung.code)) return std::nullopt;
        return TxClip{tx::ofdmAirSettings(geometry, rung.code, 1.0).control, true};
    }
    const auto control = clip(value);
    if (!control) return std::nullopt;
    return TxClip{*control, false};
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

struct Acquisition {
    Acquire acquire;
    double prior_error_hz;
};

// S7: the chirpless arm, its prior within the LTS pair's unambiguous range at 500 Hz; the short
// chirp's frame, at any prior rx reads one at; the full chirp's takes none.
std::optional<Acquisition> acquisition(const std::string& name, const std::string& error) {
    const auto prior_error = sweep::parseNumber(error);
    const std::map<std::string, Acquire> names{{"chirp", Acquire::Chirp},
                                               {"structure", Acquire::Structure},
                                               {"short-chirp", Acquire::ShortChirp}};
    if (!names.contains(name) || !prior_error) return std::nullopt;
    const std::map<std::string, double> furthest{
        {"chirp", 0.0}, {"structure", 10.0}, {"short-chirp", rx::kWideShortPriorLimitHz}};
    if (std::abs(*prior_error) > furthest.at(name)) return std::nullopt;
    return Acquisition{names.at(name), *prior_error};
}

// The levels ascending. Same numerical range as ofdm_fer; repeated levels would double-count the
// same trials.
std::optional<std::vector<double>> levels(const std::string& text) {
    auto snrs = sweep::parseNumbers(text);
    if (!snrs) return std::nullopt;
    std::ranges::sort(*snrs);
    if (snrs->front() < -60.0 || snrs->back() > 120.0 ||
        std::ranges::adjacent_find(*snrs) != snrs->end())
        return std::nullopt;
    return snrs;
}

std::optional<Plan> parse(std::span<const std::string> args) {
    const auto options =
        sweep::parseOptions(args, {"rung", "snr-db", "frames", "seed", "fading", "geometry",
                                   "dial-hz", "clock-ppm", "order", "tx-clip", "outcomes",
                                   "noise-seconds", "acquire", "prior-error-hz", "place"});
    if (!options) return std::nullopt;
    const auto get = [&](const std::string& key, const std::string& fallback = "") {
        return options->contains(key) ? options->at(key) : fallback;
    };
    const auto code = sweep::parseCount(get("rung"));
    if (!code || *code > kMaxRungCode) return std::nullopt;
    const Rung* rung = rungOfCode({static_cast<std::uint8_t>(*code)});
    if (rung == nullptr || !isOfdm(*rung)) return std::nullopt;
    const auto geometry = get("geometry", "wide");
    const auto order = get("order", "down-up");
    if ((geometry != "wide" && geometry != "narrow") || (order != "up-down" && order != "down-up"))
        return std::nullopt;
    const phy::OfdmGeometry shape = geometry == "wide" ? phy::kWideOfdm : phy::kNarrowOfdm;
    const auto frames = sweep::parseCount(get("frames", "200"));
    const auto seed = sweep::parseCount(get("seed", "1"));
    const auto noise = sweep::parseCount(get("noise-seconds", "0"));
    const auto dial = sweep::parseNumber(get("dial-hz", "7.3"));
    const auto clock = sweep::parseNumber(get("clock-ppm", "0"));
    const auto tx_clip = txClip(get("tx-clip"), shape, *rung);
    const auto acquired = acquisition(get("acquire", "chirp"), get("prior-error-hz", "0"));
    if (!frames || !*frames || *frames > 1000000 || !seed ||
        *seed > std::numeric_limits<std::uint64_t>::max() - (*frames - 1) || !dial ||
        std::abs(*dial) > sync::kMaxChirpCfoHz || !clock || std::abs(*clock) > 200.0 || !tx_clip ||
        !noise || *noise > 108000 || get("outcomes", "-").empty())
        return std::nullopt;
    const auto snrs = levels(get("snr-db"));
    if (!snrs || !acquired) return std::nullopt;
    const double own_bound = sync::phantomBoundHz(sync::ofdmChirp(shape, sync::ChirpLength::Short));
    if (acquired->acquire == Acquire::ShortChirp && std::abs(acquired->prior_error_hz) > own_bound)
        return std::nullopt;
    Plan plan{{*rung, shape, std::nullopt, tx_clip->control,
               order == "down-up" ? sync::ChirpOrder::DownUp : sync::ChirpOrder::UpDown, *dial,
               *clock, acquired->acquire, acquired->prior_error_hz, tx_clip->station},
              get("fading", "good"),
              *snrs,
              *frames,
              *seed,
              *noise,
              get("outcomes")};
    const auto place = get("place", "chirp");
    if (place != "chirp" && place != "lts") return std::nullopt;
    plan.setup.lts_place = place == "lts";
    if (plan.setup.lts_place &&
        (acquired->acquire == Acquire::Structure || !sync::LtsPlacement::resolves(shape)))
        return std::nullopt;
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
            std::cerr
                << "usage: sync_cost --rung R --snr-db S[,S...] --tx-clip off|ratio,passes|station "
                   "[--geometry wide|narrow] [--order up-down|down-up] "
                   "[--fading awgn|good|moderate|poor] [--frames 200] [--seed 1] "
                   "[--dial-hz 7.3] [--clock-ppm 0] [--outcomes FILE] "
                   "[--noise-seconds 0..108000] [--acquire chirp|structure|short-chirp] "
                   "[--prior-error-hz E] [--place chirp|lts] or --self-test\n";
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
