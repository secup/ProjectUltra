#include "station_live/plan.hpp"

#include <set>

#include "app/operator_settings.hpp"
#include "base/parse_number.hpp"
#include "sweep_common/options.hpp"

namespace ultra::live {

namespace {

using sweep::Options;

std::optional<Options> optionsOf(const std::vector<std::string>& args, std::string& error) {
    static const std::set<std::string> flags{"version", "list", "radios", "self-test"};
    static const std::set<std::string> valued{"me",
                                              "call",
                                              "capture",
                                              "playback",
                                              "seconds",
                                              "take-calls",
                                              "peak",
                                              "keying",
                                              "keying-port",
                                              "radio",
                                              "keying-baud",
                                              "keying-audio",
                                              "cat-lines",
                                              "cat-port",
                                              "command-latency-ms",
                                              "tx-delay-ms",
                                              "ptt-tail-ms",
                                              "recording-folder",
                                              "keep-open",
                                              "listen-first",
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
    return read("peak", settings.tx_level) &&
           read("command-latency-ms", settings.command_latency_ms) &&
           read("tx-delay-ms", settings.tx_delay_ms) && read("ptt-tail-ms", settings.ptt_tail_ms) &&
           read("vox-attack-ms", settings.vox_attack_ms) &&
           read("vox-hang-ms", settings.vox_hang_ms) &&
           read("rx-recovery-ms", settings.rx_recovery_ms) &&
           read("input-latency-ms", settings.input_latency_ms) &&
           read("output-latency-ms", settings.output_latency_ms) &&
           read("duty-window-min", settings.duty_window_min) &&
           read("duty-limit-pct", settings.duty_limit_pct) &&
           read("duty-longest-s", settings.duty_longest_s);
}

// An opt-in: on only with an explicit 1.
bool switchOf(const Options& options, const char* key, bool& on, std::string& error) {
    const auto found = options.find(key);
    if (found == options.end()) return true;
    on = found->second == "1";
    if (on || found->second == "0") return true;
    error = std::string("--") + key + " must be 0 or 1";
    return false;
}

void textOf(const Options& options, const char* key, std::string& text) {
    if (const auto found = options.find(key); found != options.end()) text = found->second;
}

bool keyingOf(const Options& options, app::OperatorSettings& settings, std::string& error) {
    if (const auto kind = options.find("keying"); kind != options.end()) {
        const std::optional<audio::PttKind> named = app::keyingNamed(kind->second);
        if (!named) {
            error = "--keying must be vox, rts, dtr or cat";
            return false;
        }
        settings.ptt.kind = *named;
    }
    textOf(options, "keying-port", settings.ptt.port);
    textOf(options, "radio", settings.radio);
    textOf(options, "cat-port", settings.cat_port);
    textOf(options, "keying-baud", settings.keying_baud);
    textOf(options, "keying-audio", settings.keying_audio);
    textOf(options, "cat-lines", settings.cat_lines);
    return true;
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
    plan.version = options->contains("version");
    plan.list = options->contains("list");
    plan.radios = options->contains("radios");
    plan.self_test = options->contains("self-test");
    if (plan.version || plan.list || plan.radios || plan.self_test) return plan;
    app::OperatorSettings settings;
    textOf(*options, "me", settings.callsign);
    if (const auto call = options->find("call"); call != options->end()) {
        plan.call = wire::makeCallsign(call->second);
        if (!plan.call) {
            error = "--call needs a valid callsign";
            return std::nullopt;
        }
    }
    // Only an explicit 1 lets the station key up on a stranger's call.
    bool take_calls = false;
    if (!switchOf(*options, "take-calls", take_calls, error) ||
        !switchOf(*options, "keep-open", plan.keep_open, error) ||
        !switchOf(*options, "listen-first", settings.listen_first, error) ||
        !keyingOf(*options, settings, error))
        return std::nullopt;
    if (take_calls) settings.answering = session::Answering::Automatic;
    textOf(*options, "capture", settings.capture);
    textOf(*options, "playback", settings.playback);
    textOf(*options, "recording-folder", settings.recording_folder);
    settings.recording = options->contains("recording-folder");
    if (!secondsOf(*options, plan.seconds, error) || !numbersOf(*options, settings, error))
        return std::nullopt;
    const std::optional<app::StationPlan> station = app::planStation(settings, error);
    if (!station) return std::nullopt;
    plan.station = *station;
    return plan;
}

}  // namespace ultra::live
