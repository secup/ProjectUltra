#include "station_live/plan.hpp"

#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <set>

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
                                              "send-file",
                                              "save-file"};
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
    return static_cast<SampleTime>(std::lround(ms * 48.0));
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
    if (samplesOfMs(t.hang_ms) + samplesOfMs(t.recovery_ms) > SampleTime{2550} * 48) {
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

// --send-file's bytes: a readable, non-empty file within kMaxSendBytes.
std::optional<std::vector<std::uint8_t>> fileOf(const std::string& path, std::string& error) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        error = "--send-file: cannot read " + path;
        return std::nullopt;
    }
    std::vector<std::uint8_t> bytes;
    char c = 0;
    while (bytes.size() <= kMaxSendBytes && in.get(c))
        bytes.push_back(static_cast<std::uint8_t>(c));
    if (in.bad()) {
        error = "--send-file: cannot read " + path;
        return std::nullopt;
    }
    if (bytes.empty() || bytes.size() > kMaxSendBytes) {
        error = "--send-file: " + path + (bytes.empty() ? " is empty" : " is larger than 1 MiB");
        return std::nullopt;
    }
    return bytes;
}

// Creates `path` to write, failing if anything is there: never opens, truncates or removes what
// another made (fopen's "x", C11 and POSIX; MSVC's fopen_s takes it too).
std::FILE* createNew(const std::string& path) {
#ifdef _MSC_VER
    std::FILE* file = nullptr;
    return fopen_s(&file, path.c_str(), "wbx") == 0 ? file : nullptr;
#else
    return std::fopen(path.c_str(), "wbx");
#endif
}

// Writes `bytes` to a file createNew made, and closes it; false if any of it failed.
bool writeAndClose(std::FILE* file, const std::vector<std::uint8_t>& bytes) {
    const bool written = std::fwrite(bytes.data(), 1, bytes.size(), file) == bytes.size();
    return std::fclose(file) == 0 && written;
}

// --send-file and --save-file, each with the role that uses it, checked before any device opens.
bool filesOf(const Options& options, Plan& plan, bool take_calls, std::string& error) {
    if (const auto send = options.find("send-file"); send != options.end()) {
        if (!plan.call) {
            error = "--send-file needs --call: only the caller sends";
            return false;
        }
        plan.file = fileOf(send->second, error);
        if (!plan.file) return false;
    }
    if (const auto save = options.find("save-file"); save != options.end()) {
        if (!take_calls) {
            error = "--save-file needs --take-calls 1: only the answerer receives";
            return false;
        }
        if (!probeSave(save->second, error)) return false;
        plan.save_path = save->second;
    }
    return true;
}

}  // namespace

bool removeFile(const std::string& path) {
    std::error_code failed;
    return std::filesystem::remove(path, failed) && !failed;
}

bool probeSave(const std::string& path, std::string& error, RemoveFile remove) {
    std::error_code failed;
    for (const std::string& taken : {path, path + ".part"}) {
        // The entry itself, never what a link points to: a dangling link is taken (Codex on
        // c742461c). Only a lookup that finds nothing passes; any other failure refuses.
        const auto entry = std::filesystem::symlink_status(taken, failed);
        if (entry.type() != std::filesystem::file_type::not_found) {
            error = "--save-file: " + taken + (failed ? " cannot be checked" : " exists") +
                    "; a received file never replaces one";
            return false;
        }
    }
    // Private names, never the final one: nothing appears at `path` before a whole file does.
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const std::string probe = path + ".probe-" + std::to_string(stamp);
    const std::string link = probe + ".link";
    std::FILE* file = createNew(probe);
    if (file == nullptr) {
        error = "--save-file: cannot create a file beside " + path;
        return false;
    }
    const bool closed = std::fclose(file) == 0;
    std::filesystem::create_hard_link(probe, link, failed);
    const bool linked = !failed;
    const std::string why = failed.message();
    // Both removed, each checked on its own: a leftover is said, never left silently.
    const bool link_gone = !linked || remove(link);
    const bool probe_gone = remove(probe);
    if (!link_gone || !probe_gone) {
        error = "--save-file: cannot remove its own check file " +
                (probe_gone  ? link
                 : link_gone ? probe
                             : probe + " and " + link) +
                "; remove it by hand";
        return false;
    }
    if (!closed) {
        error = "--save-file: cannot write beside " + path;
        return false;
    }
    if (!linked) {
        error = "--save-file: cannot hard-link beside " + path + " (" + why +
                "): a received file could not be published without risk of replacing one";
        return false;
    }
    return true;
}

bool keepRunning(const Progress& progress, bool past_seconds) {
    if (progress.sends && (progress.sent || progress.failed)) return false;
    if (!past_seconds) return true;
    return progress.connected && (progress.sends || progress.saves);
}

bool fileDelivered(const Progress& progress) {
    return !progress.sends || progress.sent;
}

std::string savedPathOf(const std::string& path, int n) {
    return n <= 1 ? path : path + "." + std::to_string(n);
}

SaveResult saveReceived(const std::string& path, const std::vector<std::uint8_t>& bytes) {
    const std::string staging = path + ".part";
    std::FILE* file = createNew(staging);
    if (file == nullptr) return SaveResult::NotWritten;  // nothing of ours to remove
    std::error_code failed;
    if (!writeAndClose(file, bytes)) {
        std::filesystem::remove(staging, failed);  // ours, and incomplete
        return SaveResult::NotWritten;
    }
    // A hard link fails if anything is at `path`, in the one step that would make it: a file
    // created there meanwhile is never replaced, as a rename would.
    std::filesystem::create_hard_link(staging, path, failed);
    if (failed) return SaveResult::KeptStaged;  // whole, ours, left at path.part
    std::filesystem::remove(staging, failed);
    return SaveResult::Saved;
}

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
    if (!filesOf(*options, plan, take_calls, error)) return std::nullopt;
    plan.settings = settingsOf(*callsign, timing, take_calls);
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
