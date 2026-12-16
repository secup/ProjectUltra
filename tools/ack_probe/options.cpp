#include "ack_probe/options.hpp"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <map>
#include <set>

#include "base/rung.hpp"
#include "sim/path.hpp"
#include "tx/ack_tx.hpp"

namespace ultra::ackprobe {

namespace {

using Options = std::map<std::string, std::string>;

// The whole text as a finite number; none otherwise.
std::optional<double> number(const std::string& text) {
    if (text.empty() || std::isspace(static_cast<unsigned char>(text.front())) != 0)
        return std::nullopt;
    char* end = nullptr;
    errno = 0;
    const double value = std::strtod(text.c_str(), &end);
    if (errno != 0 || end != text.c_str() + text.size() || !std::isfinite(value))
        return std::nullopt;
    return value;
}

std::optional<std::uint64_t> count(const std::string& text) {
    if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos ||
        text.size() > 18)
        return std::nullopt;
    return std::stoull(text);
}

std::optional<std::vector<double>> numbers(const std::string& list) {
    std::vector<double> out;
    std::size_t at = 0;
    while (true) {
        const std::size_t comma = list.find(',', at);
        const std::optional<double> value = number(list.substr(at, comma - at));
        if (!value) return std::nullopt;
        out.push_back(*value);
        if (comma == std::string::npos) return out;
        at = comma + 1;
    }
}

std::optional<Options> pairs(std::span<const std::string> args, bool noise) {
    std::set<std::string> known{"fading", "dial-hz", "cfo-error-hz", "window-s", "place-s",
                                "ack",    "trials",  "seed",         "jobs"};
    if (noise)
        known.insert("mismatched-ack-db");
    else
        known.insert({"snr-db", "require-all", "misses"});
    if (args.size() % 2 != 0) return std::nullopt;
    Options options;
    for (std::size_t i = 0; i < args.size(); i += 2) {
        if (args[i].rfind("--", 0) != 0) return std::nullopt;
        const std::string key = args[i].substr(2);
        if (!known.contains(key) || !options.emplace(key, args[i + 1]).second) return std::nullopt;
    }
    return options;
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
            const std::optional<double> parsed = number(found->second);
            ok = ok && parsed.has_value();
            out = parsed.value_or(out);
        }
    };
    const auto whole = [&](const char* key, std::uint64_t& out) {
        if (const auto found = options.find(key); found != options.end()) {
            const std::optional<std::uint64_t> parsed = count(found->second);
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
        const std::optional<std::vector<double>> list = numbers(snrs->second);
        if (!list) return std::nullopt;
        plan.snrs = *list;
    }
    if (const auto f = options->find("fading"); f != options->end()) plan.fading_name = f->second;
    const auto fading = fadingOf(plan.fading_name);
    if (const auto a = options->find("ack"); a != options->end()) {
        if (a->second != "full" && a->second != "short") return std::nullopt;
        plan.channel.ack =
            (a->second == "short" ? tx::shortAckShape() : tx::ackShapeFor(kNoRung)).code;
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
