#include "app/settings_file.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdint>
#include <fstream>
#include <map>
#include <string_view>
#include <system_error>
#include <vector>

#include "app/files.hpp"
#include "base/parse_number.hpp"

namespace ultra::app {

namespace {

// The shortest text that reads back as the same number.
std::string numberText(double value) {
    std::array<char, 32> text{};
    const auto result = std::to_chars(text.data(), text.data() + text.size(), value);
    return {text.data(), result.ptr};
}

struct AnsweringName {
    session::Answering answering;
    const char* name;
};
constexpr std::array kAnswering{AnsweringName{session::Answering::Off, "off"},
                                AnsweringName{session::Answering::Ask, "ask"},
                                AnsweringName{session::Answering::Automatic, "automatic"}};

bool read(const std::string& text, std::string& value) {
    value = text;
    return true;
}
bool read(const std::string& text, double& value) {
    const std::optional<double> number = parseNumber(text);
    value = number.value_or(value);
    return number.has_value();
}
bool read(const std::string& text, std::optional<double>& value) {
    value = parseNumber(text);
    return value.has_value();
}
bool read(const std::string& text, bool& value) {
    value = text == "yes";
    return value || text == "no";
}
bool read(const std::string& text, session::Answering& value) {
    const auto found = std::ranges::find(kAnswering, text, &AnsweringName::name);
    if (found == kAnswering.end()) return false;
    value = found->answering;
    return true;
}
bool read(const std::string& text, audio::PttKind& value) {
    const std::optional<audio::PttKind> kind = keyingNamed(text);
    value = kind.value_or(value);
    return kind.has_value();
}
bool read(const std::string& text, Band& value) {
    value = text == "500" ? Band::Narrow : Band::Wide;
    return text == "500" || text == "2800";
}

std::optional<std::string> written(const std::string& value) {
    return value;
}
std::optional<std::string> written(double value) {
    return numberText(value);
}
std::optional<std::string> written(const std::optional<double>& value) {
    return value ? std::optional(numberText(*value)) : std::nullopt;
}
std::optional<std::string> written(bool value) {
    return value ? "yes" : "no";
}
std::optional<std::string> written(session::Answering value) {
    return std::ranges::find(kAnswering, value, &AnsweringName::answering)->name;
}
std::optional<std::string> written(audio::PttKind value) {
    return keyingName(value);
}
std::optional<std::string> written(Band value) {
    return value == Band::Narrow ? "500" : "2800";
}

// Every setting by name, once: what load reads and save writes.
template <typename Settings, typename Visit>
void eachSetting(Settings& s, const Visit& visit) {
    visit("callsign", s.callsign);
    visit("capture", s.capture);
    visit("playback", s.playback);
    visit("keying", s.ptt.kind);
    visit("keying_port", s.ptt.port);
    visit("radio", s.radio);
    visit("keying_baud", s.keying_baud);
    visit("keying_audio", s.keying_audio);
    visit("cat_lines", s.cat_lines);
    visit("command_latency_ms", s.command_latency_ms);
    visit("tx_delay_ms", s.tx_delay_ms);
    visit("ptt_tail_ms", s.ptt_tail_ms);
    visit("vox_attack_ms", s.vox_attack_ms);
    visit("vox_hang_ms", s.vox_hang_ms);
    visit("rx_recovery_ms", s.rx_recovery_ms);
    visit("input_latency_ms", s.input_latency_ms);
    visit("output_latency_ms", s.output_latency_ms);
    visit("tx_level", s.tx_level);
    visit("bandwidth_hz", s.band);
    visit("answering", s.answering);
    visit("keep_open", s.keep_open);
    visit("recording", s.recording);
    visit("recording_folder", s.recording_folder);
    visit("duty_window_min", s.duty_window_min);
    visit("duty_limit_pct", s.duty_limit_pct);
    visit("duty_longest_s", s.duty_longest_s);
}

std::string trimmed(std::string_view text) {
    constexpr std::string_view kSpace = " \t\r";
    const std::size_t first = text.find_first_not_of(kSpace);
    if (first == std::string_view::npos) return {};
    return std::string(text.substr(first, text.find_last_not_of(kSpace) - first + 1));
}

struct Line {
    std::size_t number;
    std::string value;
};

// The file's lines by name; `error` on one that is no `name = value` or names a setting again.
std::map<std::string, Line> linesOf(std::istream& in, std::string& error) {
    std::map<std::string, Line> lines;
    std::string text;
    for (std::size_t number = 1; std::getline(in, text) && error.empty(); ++number) {
        if (trimmed(text).empty()) continue;
        const std::size_t equals = text.find('=');
        if (equals == std::string::npos) {
            error = "line " + std::to_string(number) + " is not `name = value`";
            break;
        }
        const std::string name = trimmed(std::string_view(text).substr(0, equals));
        Line line{.number = number, .value = trimmed(std::string_view(text).substr(equals + 1))};
        if (!lines.emplace(name, std::move(line)).second)
            error = "line " + std::to_string(number) + " sets " + name + " again";
    }
    return lines;
}

// Files from before a station could ask first: `take_calls = yes` answered by itself.
void readOldNames(std::map<std::string, Line>& lines) {
    const auto old = lines.find("take_calls");
    if (old == lines.end() || lines.contains("answering")) return;
    bool takes = false;
    if (!read(old->second.value, takes)) return;
    lines.emplace("answering",
                  Line{.number = old->second.number, .value = takes ? "automatic" : "off"});
    lines.erase(old);
}

// Files from before a rigctld was one radio among all that CAT reaches.
void refuseRigctld(const std::map<std::string, Line>& lines, std::string& error) {
    const auto keying = lines.find("keying");
    if (keying == lines.end() || keying->second.value != "rigctld") return;
    error = "line " + std::to_string(keying->second.number) +
            ": keying cannot be \"rigctld\" any more: write `keying = cat`, `radio = rigctld` and "
            "`keying_port = host:port`, and leave out rigctld_host and rigctld_port";
}

}  // namespace

std::optional<OperatorSettings> loadSettings(const std::filesystem::path& file,
                                             std::string& error) {
    error.clear();
    std::ifstream in(file);
    if (!in) {
        error = "cannot read " + pathText(file);
        return std::nullopt;
    }
    std::map<std::string, Line> lines = linesOf(in, error);
    if (error.empty()) refuseRigctld(lines, error);
    if (in.bad()) error = "cannot read " + pathText(file);
    readOldNames(lines);
    OperatorSettings settings;
    eachSetting(settings, [&lines, &error](const char* name, auto& value) {
        const auto line = lines.find(name);
        if (line == lines.end()) return;
        if (!read(line->second.value, value) && error.empty())
            error = "line " + std::to_string(line->second.number) + ": " + name + " cannot be \"" +
                    line->second.value + "\"";
        lines.erase(line);
    });
    if (error.empty() && !lines.empty())
        error = "line " + std::to_string(lines.begin()->second.number) + ": no setting is named " +
                lines.begin()->first;
    if (!error.empty()) return std::nullopt;
    return settings;
}

bool saveSettings(const OperatorSettings& settings, const std::filesystem::path& file,
                  std::string& error) {
    error.clear();
    std::string text;
    eachSetting(settings, [&text, &error](const char* name, const auto& value) {
        const std::optional<std::string> as_text = written(value);
        if (!as_text) return;
        if (as_text->find_first_of("\r\n") != std::string::npos)
            error = std::string(name) + " cannot hold a line break";
        text += std::string(name) + " = " + *as_text + "\n";
    });
    if (!error.empty()) return false;
    const std::vector<std::uint8_t> bytes(text.begin(), text.end());
    return saveWhole(file, bytes, Existing::Replace, error) == Saved::Yes;
}

}  // namespace ultra::app
