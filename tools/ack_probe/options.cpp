#include "ack_probe/options.hpp"

#include <set>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "sim/path.hpp"
#include "sweep_common/if_filter.hpp"
#include "sweep_common/options.hpp"
#include "tx/ack_tx.hpp"

namespace ultra::ackprobe {

namespace {

using sweep::Options;

std::optional<Options> pairs(std::span<const std::string> args, bool noise) {
    std::set<std::string> known{"fading", "dial-hz", "cfo-error-hz", "window-s", "place-s",  "ack",
                                "trials", "seed",    "jobs",         "band",     "if-filter"};
    if (noise)
        known.insert("mismatched-ack-db");
    else
        known.insert({"snr-db", "require-all", "misses"});
    return sweep::parseOptions(args, known);
}

std::optional<std::optional<sim::FadingProfile>> fadingOf(const std::string& name) {
    if (name == "awgn") return std::optional<sim::FadingProfile>{};
    if (name == "good") return std::optional<sim::FadingProfile>{sim::kItuGood};
    if (name == "moderate") return std::optional<sim::FadingProfile>{sim::kItuModerate};
    if (name == "poor") return std::optional<sim::FadingProfile>{sim::kItuPoor};
    return std::nullopt;
}

// Reads every option into `plan`; false when one does not parse.
bool read(const Options& options, Plan& plan) {
    bool ok = true;
    const auto real = [&](const char* key, double& out) {
        if (const auto found = options.find(key); found != options.end()) {
            const std::optional<double> parsed = sweep::parseNumber(found->second);
            ok = ok && parsed.has_value();
            out = parsed.value_or(out);
        }
    };
    const auto whole = [&](const char* key, std::uint64_t& out) {
        if (const auto found = options.find(key); found != options.end()) {
            const std::optional<std::uint64_t> parsed = sweep::parseCount(found->second);
            ok = ok && parsed.has_value();
            out = parsed.value_or(out);
        }
    };
    std::uint64_t require_all = 0;
    std::uint64_t misses = 0;
    real("dial-hz", plan.channel.dial_hz);
    real("cfo-error-hz", plan.channel.cfo_error_hz);
    real("window-s", plan.channel.window_s);
    const auto given = [&](const char* key, std::optional<double>& out) {
        if (options.contains(key)) real(key, out.emplace(0.0));
    };
    given("place-s", plan.channel.place_s);
    given("mismatched-ack-db", plan.mismatched_db);
    whole("trials", plan.trials);
    whole("seed", plan.seed);
    whole("jobs", plan.jobs);
    whole("require-all", require_all);
    whole("misses", misses);
    plan.require_all = require_all == 1;
    plan.misses = misses == 1;
    return ok && require_all <= 1 && misses <= 1;
}

}  // namespace

std::optional<Plan> planOf(std::span<const std::string> args) {
    if (args.empty() || (args[0] != "fer" && args[0] != "noise")) return std::nullopt;
    Plan plan;
    plan.noise = args[0] == "noise";
    plan.trials = plan.noise ? 20'000 : 400;
    const std::optional<Options> options = pairs(args.subspan(1), plan.noise);
    if (!options) return std::nullopt;
    if (!plan.noise) {
        const auto snrs = options->find("snr-db");
        if (snrs == options->end()) return std::nullopt;
        const std::optional<std::vector<double>> list = sweep::parseNumbers(snrs->second);
        if (!list) return std::nullopt;
        plan.snrs = *list;
    }
    if (const auto f = options->find("fading"); f != options->end()) plan.fading_name = f->second;
    const auto fading = fadingOf(plan.fading_name);
    if (const auto a = options->find("ack"); a != options->end()) {
        if (a->second != "full" && a->second != "short") return std::nullopt;
        plan.channel.ack = (a->second == "short" ? tx::shortAckShape(Band::Wide)
                                                 : tx::ackShapeFor(Band::Wide, kNoRung))
                               .code;
    }
    if (const auto b = options->find("band"); b != options->end()) {
        if (b->second != "wide" && b->second != "narrow") return std::nullopt;
        plan.channel.band = b->second == "wide" ? Band::Wide : Band::Narrow;
    }
    if (const auto filter = options->find("if-filter"); filter != options->end()) {
        plan.channel.if_filter = sweep::parseIfFilter(filter->second);
        if (!plan.channel.if_filter) return std::nullopt;
    }
    if (!fading || !read(*options, plan)) return std::nullopt;
    plan.channel.fading = *fading;
    if (plan.trials == 0 || plan.jobs == 0 || plan.jobs > 64 || plan.channel.window_s <= 0.0 ||
        plan.channel.window_s > 10.0 ||
        (plan.channel.place_s &&
         (*plan.channel.place_s < 0.0 || *plan.channel.place_s > plan.channel.window_s)))
        return std::nullopt;
    return plan;
}

}  // namespace ultra::ackprobe
