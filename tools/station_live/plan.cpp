#include "station_live/plan.hpp"

#include <set>

#include "app/operator_settings.hpp"
#include "base/parse_number.hpp"
#include "sweep_common/options.hpp"

namespace ultra::live {

namespace {

using sweep::Options;

std::optional<Options> optionsOf(const std::vector<std::string>& args, std::string& error) {
    static const std::set<std::string> flags{"list", "self-test"};
    static const std::set<std::string> valued{"me",
                                              "call",
                                              "capture",
                                              "playback",
                                              "seconds",
                                              "take-calls",
                                              "peak",
                                              "vox-attack-ms",
                                              "vox-hang-ms",
                                              "rx-recovery-ms",
                                              "input-latency-ms",
                                              "output-latency-ms",
                                              "duty-window-min",
                                              "duty-limit-pct",
                                              "duty-longest-s"};
    Options options;
    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string key = args[i].rfind("--", 0) == 0 ? args[i].substr(2) : "";
        const bool flag = flags.contains(key);
        if (!flag && !valued.contains(key)) {
            error = "unknown option " + args[i];
            return std::nullopt;
        }
        if (!flag && i + 1 >= args.size()) {
            error = args[i] + " needs a value";
            return std::nullopt;
        }
        if (!options.emplace(key, flag ? "1" : args[++i]).second) {
            error = "--" + key + " given twice";
            return std::nullopt;
        }
    }
    return options;
}

// The number options, each into its setting; false, and `error`, on one that is no number. Its
// range is planStation's to judge.
bool numbersOf(const Options& options, app::OperatorSettings& settings, std::string& error) {
    const auto read = [&options, &error](const char* key, auto& value) {
        const auto found = options.find(key);
        if (found == options.end()) return true;
        const std::optional<double> number = parseNumber(found->second);
        if (!number) {
            error = std::string("--") + key + " must be a number";
            return false;
        }
        const double parsed = *number;
        value = parsed;
        return true;
    };
    return read("peak", settings.tx_level) && read("vox-attack-ms", settings.vox_attack_ms) &&
           read("vox-hang-ms", settings.vox_hang_ms) &&
           read("rx-recovery-ms", settings.rx_recovery_ms) &&
           read("input-latency-ms", settings.input_latency_ms) &&
           read("output-latency-ms", settings.output_latency_ms) &&
           read("duty-window-min", settings.duty_window_min) &&
           read("duty-limit-pct", settings.duty_limit_pct) &&
           read("duty-longest-s", settings.duty_longest_s);
}

// How long the run lasts, a second to a day.
bool secondsOf(const Options& options, double& seconds, std::string& error) {
    const auto found = options.find("seconds");
    if (found == options.end()) return true;
    const std::optional<double> number = parseNumber(found->second);
    if (!number || *number < 1.0 || *number > 86400.0) {
        error = "--seconds must be a number from 1 to 86400";
        return false;
    }
    seconds = *number;
    return true;
}

}  // namespace

std::optional<Plan> planOf(const std::vector<std::string>& args, std::string& error) {
    const std::optional<Options> options = optionsOf(args, error);
    if (!options) return std::nullopt;
    Plan plan;
    plan.list = options->contains("list");
    plan.self_test = options->contains("self-test");
    if (plan.list || plan.self_test) return plan;
    app::OperatorSettings settings;
    if (const auto me = options->find("me"); me != options->end()) settings.callsign = me->second;
    if (const auto call = options->find("call"); call != options->end()) {
        plan.call = wire::makeCallsign(call->second);
        if (!plan.call) {
            error = "--call needs a valid callsign";
            return std::nullopt;
        }
    }
    // Answering is opt-in: only an explicit 1 lets the station key up on a stranger's call.
    const auto take = options->find("take-calls");
    if (take != options->end() && take->second != "0" && take->second != "1") {
        error = "--take-calls must be 0 or 1";
        return std::nullopt;
    }
    if (take != options->end() && take->second == "1")
        settings.answering = session::Answering::Automatic;
    if (const auto c = options->find("capture"); c != options->end()) settings.capture = c->second;
    if (const auto p = options->find("playback"); p != options->end())
        settings.playback = p->second;
    if (!secondsOf(*options, plan.seconds, error) || !numbersOf(*options, settings, error))
        return std::nullopt;
    const std::optional<app::StationPlan> station = app::planStation(settings, error);
    if (!station) return std::nullopt;
    plan.settings = station->station;
    plan.card = station->card;
    return plan;
}

}  // namespace ultra::live
