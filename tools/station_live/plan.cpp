#include "station_live/plan.hpp"

#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <set>

#include "base/sample_time.hpp"
#include "session/call_control.hpp"

namespace ultra::live {

namespace {

using Options = std::map<std::string, std::string>;

// strtod, not from_chars: Apple's libc++ has no floating-point from_chars. The tool never sets a
// locale, so the decimal point is '.'.
std::optional<double> numberOf(const std::string& text) {
    if (text.empty() || std::isspace(static_cast<unsigned char>(text.front())) != 0)
        return std::nullopt;
    char* end = nullptr;
    errno = 0;
    const double value = std::strtod(text.c_str(), &end);
    if (errno != 0 || end != text.c_str() + text.size() || !std::isfinite(value))
        return std::nullopt;
    return value;
}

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

// Reads the number options, each within its range; the first that is not sets `error`.
struct Reader {
    const Options& options;
    std::string& error;

    // The option `key` within [low, high] into `value`; `value` kept when the option is absent.
    bool within(const char* key, double low, double high, double& value) const {
        const auto found = options.find(key);
        if (found == options.end()) return true;
        const std::optional<double> parsed = numberOf(found->second);
        if (parsed && *parsed >= low && *parsed <= high) {
            value = *parsed;
            return true;
        }
        error = std::string("--") + key + " must be a number from " + std::to_string(low) + " to " +
                std::to_string(high);
        return false;
    }
};

SampleTime samplesOfMs(double ms) {
    return samplesFromSeconds(ms / 1000.0);
}

struct Timing {
    double peak = 0.5;
    double attack_ms = 30.0;
    double hang_ms = 500.0;
    double recovery_ms = 20.0;
    double input_ms = 0.0;
    double output_ms = 0.0;
};

bool timingOf(const Reader& r, Timing& t) {
    if (!r.within("peak", 1e-3, 1.0, t.peak) ||
        !r.within("vox-attack-ms", 0.0, 1000.0, t.attack_ms) ||
        !r.within("vox-hang-ms", 0.0, 2550.0, t.hang_ms) ||
        !r.within("rx-recovery-ms", 0.0, 2550.0, t.recovery_ms) ||
        !r.within("input-latency-ms", 0.0, 1000.0, t.input_ms) ||
        !r.within("output-latency-ms", 0.0, 1000.0, t.output_ms))
        return false;
    // The radio's deaf-after, as the frames carry it: at most 2550 ms - in the samples the station
    // will use, each rounded on its own.
    if (samplesOfMs(t.hang_ms) + samplesOfMs(t.recovery_ms) > session::kMaxDeafAfter) {
        r.error = "--vox-hang-ms plus --rx-recovery-ms must not exceed 2550";
        return false;
    }
    return true;
}

engine::StationSettings settingsOf(const wire::Callsign& me, const Timing& t, bool take_calls) {
    engine::StationSettings s{};
    s.callsign = me;
    s.threading = engine::Threading::Threads;
    s.peak = t.peak;
    s.take_calls = take_calls;
    s.decode_bound = 4800;
    s.seed =
        static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    s.keying.method = audio::KeyingMethod::Vox;
    s.keying.vox_attack = samplesOfMs(t.attack_ms);
    s.keying.vox_hang = samplesOfMs(t.hang_ms);
    s.keying.rx_recovery = samplesOfMs(t.recovery_ms);
    s.keying.input_latency = samplesOfMs(t.input_ms);
    s.keying.output_latency = samplesOfMs(t.output_ms);
    return s;
}

// The duty meter's window, and the rig's limit only if the operator entered part of one: no limit
// by default (engine.md, Duty). A limit without a fraction is 100 %, without a longest key-down
// the window.
bool dutyOf(const Reader& r, engine::StationSettings& s) {
    double window_min = static_cast<double>(engine::kDefaultDutyWindow) / (60.0 * 48000.0);
    double percent = 100.0;
    double longest_s = 0.0;
    if (!r.within("duty-window-min", 1.0, 60.0, window_min) ||
        !r.within("duty-limit-pct", 1.0, 100.0, percent) ||
        !r.within("duty-longest-s", 1.0, 3600.0, longest_s))
        return false;
    s.duty_window = static_cast<SampleTime>(std::lround(window_min * 60.0 * 48000.0));
    if (!r.options.contains("duty-limit-pct") && !r.options.contains("duty-longest-s")) return true;
    s.duty_limit = engine::DutyLimit{
        .fraction = percent / 100.0,
        .longest = longest_s > 0.0 ? static_cast<SampleTime>(std::lround(longest_s * 48000.0))
                                   : s.duty_window};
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
    const auto me = options->find("me");
    const std::optional<wire::Callsign> callsign =
        me == options->end() ? std::nullopt : wire::makeCallsign(me->second);
    if (!callsign) {
        error = "--me needs a valid callsign";
        return std::nullopt;
    }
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
    if (const auto c = options->find("capture"); c != options->end()) plan.card.capture = c->second;
    if (const auto p = options->find("playback"); p != options->end())
        plan.card.playback = p->second;
    Timing timing;
    // Unset, each latency is the card's buffering: an estimate; the radio adds its own.
    timing.input_ms = static_cast<double>(plan.card.period_samples * plan.card.periods) / 48.0;
    timing.output_ms = timing.input_ms;
    const Reader reader{*options, error};
    if (!reader.within("seconds", 1.0, 86400.0, plan.seconds) || !timingOf(reader, timing))
        return std::nullopt;
    const bool take_calls = take != options->end() && take->second == "1";
    plan.settings = settingsOf(*callsign, timing, take_calls);
    if (!dutyOf(reader, plan.settings)) return std::nullopt;
    const auto period = static_cast<SampleTime>(plan.card.period_samples);
    if (!engine::withinAnswerEnvelope(plan.settings, period)) {
        error =
            "these latencies and VOX attack make the station answer later than the protocol "
            "allows";
        return std::nullopt;
    }
    return plan;
}

}  // namespace ultra::live
