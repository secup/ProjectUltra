#include "app/settings_file.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdint>
#include <fstream>
#include <map>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "app/files.hpp"
#include "audio/card_choice.hpp"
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
bool read(const std::string& text, int& value) {
    const char* const end = text.data() + text.size();
    const auto [last, wrong] = std::from_chars(text.data(), end, value);
    return wrong == std::errc() && last == end;
}
bool read(const std::string& text, std::optional<double>& value) {
    value = parseNumber(text);
    return value.has_value();
}
bool read(const std::string& text, bool& value) {
    value = text == "yes" || text == "on";
    return value || text == "no" || text == "off";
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
std::optional<std::string> written(int value) {
    return std::to_string(value);
}
std::optional<std::string> written(const std::optional<double>& value) {
    return value ? std::optional(numberText(*value)) : std::nullopt;
}
std::optional<std::string> written(bool value) {
    return value ? "on" : "off";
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

// The station's name, its sound devices, its radio and their times.
template <typename Settings, typename Visit>
void eachRadioSetting(Settings& s, const Visit& visit) {
    visit("callsign", s.callsign, "Callsign, with an optional SSID from 1 to 15.");
    visit("capture", s.capture, "Audio input: a full name or list number. Required.");
    visit("playback", s.playback,
          "Audio output: a full name or list number. Use name:2 for a device named 2.");
    visit("input_channel", s.input_channel, "Input channel: 0 mix, 1 left, 2 right.");
    visit("keying", s.ptt.kind, "PTT method: vox, rts, dtr or cat.");
    visit("keying_port", s.ptt.port, "Serial port for PTT, or host:port of a network radio.");
    visit(
        "radio", s.radio,
        "Radio model on CAT, by name or Hamlib number (2 for a running rigctld). Blank for none.");
    visit("cat_port", s.cat_port,
          "CAT port, where rts or dtr uses another port. Blank for the same port.");
    visit("keying_baud", s.keying_baud, "Baud rate. Blank for the radio model's default.");
    visit("keying_audio", s.keying_audio,
          "Audio source of a radio keyed by cat: data or mic. Blank for data.");
    visit("cat_lines", s.cat_lines, "Unused RTS/DTR lines: low or high. Blank for low.");
    visit("command_latency_ms", s.command_latency_ms,
          "PTT command time in ms. Omit for the default of the PTT method.", "30");
    visit("tx_delay_ms", s.tx_delay_ms, "PTT delay in ms: from PTT to audio.");
    visit("ptt_tail_ms", s.ptt_tail_ms, "PTT tail in ms: from audio end to release.");
    visit("vox_attack_ms", s.vox_attack_ms, "VOX delay in ms.");
    visit("vox_hang_ms", s.vox_hang_ms, "VOX hang in ms.");
    visit("rx_recovery_ms", s.rx_recovery_ms, "RX recovery in ms: from release to reception.");
    visit("input_latency_ms", s.input_latency_ms, "Input latency in ms. Omit for the default.",
          "10");
    visit("output_latency_ms", s.output_latency_ms, "Output latency in ms. Omit for the default.",
          "30");
    visit("tx_level", s.tx_level, "TX level as a fraction of full scale, 0.001 to 1.");
}

// Every setting by name, once: what load reads and save writes.
template <typename Settings, typename Visit>
void eachSetting(Settings& s, const Visit& visit) {
    eachRadioSetting(s, visit);
    visit("bandwidth_hz", s.band, "Bandwidth: 500 or 2800 Hz.");
    visit("answering", s.answering, "Incoming calls: off, ask or automatic.");
    visit("listen_first", s.listen_first, "Check the channel before calling: on or off.");
    visit("keep_open", s.keep_open, "Keep the connection open after the last item: on or off.");
    visit("recording", s.recording, "Record audio: on or off. Requires a folder.");
    visit("recording_folder", s.recording_folder, "Recording folder.");
    visit("monitor_save", s.monitor_save,
          "Auto-save files in the monitor: on or off. Requires a folder.");
    visit("monitor_folder", s.monitor_folder, "Folder for auto-saved files.");
    visit("monitor_mb_a_day", s.monitor_mb_a_day,
          "Daily limit for auto-saved files, 1 to 100000 MB.");
    visit("host_address", s.host_address,
          "TNC address. 127.0.0.1 for programs on this computer only.");
    visit("host_port", s.host_port, "TNC command port, 1 to 65534. The data port is the next one.");
    visit("ident_after_abort", s.ident_after_abort,
          "Send the station ID after a host's abort: on or off.");
    visit("received_folder", s.received_folder,
          "Folder for files received by the TNC. Blank to discard them.");
    visit("duty_window_min", s.duty_window_min, "Averaging time of the duty cycle in minutes.");
    visit("duty_limit_pct", s.duty_limit_pct, "Duty cycle limit in percent. Omit for none.", "50");
    visit("duty_longest_s", s.duty_longest_s,
          "Max TX time in seconds. Omit for the averaging time.", "60");
}

// Those no frontend but the TNC reads: a wrong one costs the others nothing.
bool hostsAlone(std::string_view name) {
    constexpr std::array<std::string_view, 4> kNames{"host_address", "host_port",
                                                     "ident_after_abort", "received_folder"};
    return std::ranges::find(kNames, name) != kNames.end();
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

using Lines = std::map<std::string, Line>;

// Canonicalise the name before looking for a second occurrence, whichever spelling comes first.
bool addLine(Lines& lines, const std::string& text, std::size_t number, std::string& error) {
    const std::size_t equals = text.find('=');
    std::string name = trimmed(std::string_view(text).substr(0, equals));
    if (equals == std::string::npos || name.empty()) {
        error = "expected name = value";
        return false;
    }
    std::string value = trimmed(std::string_view(text).substr(equals + 1));
    if (name == "take_calls") {
        if (value != "yes" && value != "no") {
            error = "take_calls needs yes or no. Use answering = off, ask or automatic";
            return false;
        }
        name = "answering";
        value = value == "yes" ? "automatic" : "off";
    }
    if (name.starts_with("rigctld_") || (name == "keying" && value == "rigctld")) {
        error =
            "a running rigctld is a radio now. Write keying = cat, radio = 2 and keying_port = "
            "host:port, in place of keying = rigctld, rigctld_host and rigctld_port";
        return false;
    }
    if (lines.emplace(name, Line{number, std::move(value)}).second) return true;
    error = "set " + name + " only once";
    if (name == "answering") error += " (take_calls also sets answering)";
    return false;
}

Lines linesOf(std::istream& in, std::string& error) {
    Lines lines;
    std::string text;
    for (std::size_t number = 1; std::getline(in, text); ++number) {
        if (text.ends_with('\r')) text.pop_back();
        if (text.find_first_of("\r\0", 0, 2) != std::string::npos) {
            error = "unexpected CR or NUL";
        } else {
            text = trimmed(text);
            if (text.empty() || text.front() == '#' || addLine(lines, text, number, error))
                continue;
        }
        error.insert(0, "line " + std::to_string(number) + ": ");
        break;
    }
    return lines;
}

bool numbered(const std::string& name) {
    return !name.empty() && name.find_first_not_of("0123456789") == std::string::npos;
}

constexpr std::string_view kLiteral = "name:";

// A list position is only an input. Even a numbered choice must have a unique name to reopen.
bool resolve(std::string& choice, const std::vector<std::string>* devices, std::string& error) {
    if (choice.empty()) return true;
    const bool by_number = numbered(choice);
    if (choice.starts_with(kLiteral)) choice.erase(0, kLiteral.size());
    if (choice.empty()) {
        error = "choose a device name after name:";
        return false;
    }
    if (devices == nullptr) return true;
    if (by_number) {
        std::size_t n = 0;
        const auto result = std::from_chars(choice.data(), choice.data() + choice.size(), n);
        choice = result.ec == std::errc{} && n > 0 && n <= devices->size() ? (*devices)[n - 1] : "";
    }
    if (!choice.empty()) {
        if (audio::cardDeviceNamed(*devices, choice, error)) return true;
    }
    error = "choose a unique sound device from this list:";
    for (std::size_t i = 0; i < devices->size(); ++i)
        error += "\n  " + std::to_string(i + 1) + " " + (*devices)[i];
    return false;
}

bool resolveCards(OperatorSettings& s, const SettingsSource& source,
                  const audio::CardDevices* devices, std::string& error) {
    std::optional<audio::CardDevices> listed;
    if (!devices && (numbered(s.capture) || numbered(s.playback))) {
        listed = audio::listCardDevices(error);
        if (!listed) {
            error.insert(0, source.at(numbered(s.capture) ? "capture" : "playback"));
            return false;
        }
        devices = &*listed;
    }
    if (!resolve(s.capture, devices ? &devices->capture : nullptr, error))
        error.insert(0, source.at("capture"));
    else if (!resolve(s.playback, devices ? &devices->playback : nullptr, error))
        error.insert(0, source.at("playback"));
    else
        return true;
    return false;
}

bool writeSettings(const OperatorSettings& settings, const std::filesystem::path& file,
                   Existing existing, std::string& error) {
    error.clear();
    const bool explain = existing == Existing::Refuse;
    std::string text;
    if (explain)
        text =
            "# Set callsign, capture and playback before starting. Switches accept on/off or "
            "yes/no.\n"
            "# Lines beginning with # are comments. Commented settings are examples.\n";
    eachSetting(settings, [&](std::string_view name, const auto& value, const char* help,
                              const char* example = "") {
        std::optional<std::string> out = written(value);
        if (explain) text += std::string("\n# ") + help + "\n";
        if (!out && !explain) return;
        if (!out) {
            text += "# ";
            out = example;
        }
        if (out->find_first_of("\r\n\0", 0, 3) != std::string::npos)
            error = std::string(name) + " cannot hold a line break or NUL";
        else if (trimmed(*out) != *out)
            error = std::string(name) + " cannot start or end with whitespace";
        if ((name == "capture" || name == "playback") &&
            (numbered(*out) || out->starts_with(kLiteral)))
            out->insert(0, kLiteral);
        text += std::string(name) + " = " + *out + "\n";
    });
    if (!error.empty()) return false;
    const std::vector<std::uint8_t> bytes(text.begin(), text.end());
    return saveWhole(file, bytes, existing, error) == Saved::Yes;
}

}  // namespace

std::optional<OperatorSettings> loadSettings(const std::filesystem::path& file, std::string& error,
                                             SettingsSource* source,
                                             const audio::CardDevices* devices) {
    error.clear();
    if (source) *source = {};
    SettingsSource from{pathText(file), {}};
    std::ifstream in(file, std::ios::binary);
    if (!in) {
        error = "cannot read " + from.file;
        return std::nullopt;
    }
    Lines lines = linesOf(in, error);
    if (in.bad()) error = "cannot read settings";
    if (!error.empty()) {
        error.insert(0, from.file + ", ");
        return std::nullopt;
    }
    OperatorSettings settings;
    eachSetting(settings, [&](const char* name, auto& value, const char* help, const char* = "") {
        const auto line = lines.find(name);
        if (line == lines.end()) return;
        from.lines.emplace(name, line->second.number);
        const auto usual = value;
        if (!read(line->second.value, value)) {
            value = usual;
            std::string& fault = hostsAlone(name) ? from.host_fault : error;
            if (fault.empty()) fault = from.at(name) + "invalid value. " + help;
        }
        lines.erase(line);
    });
    if (error.empty() && !lines.empty())
        error = from.file + ", line " + std::to_string(lines.begin()->second.number) +
                ": unknown setting " + lines.begin()->first + ". Check its spelling";
    if (!error.empty() || !resolveCards(settings, from, devices, error)) return std::nullopt;
    if (source) *source = std::move(from);
    return settings;
}

std::filesystem::path usualSettingsFile() {
    const std::filesystem::path folder = settingsFolder();
    return folder.empty() ? folder : folder / "station.settings";
}

std::filesystem::path callsignsBeside(const std::filesystem::path& settings_file) {
    return settings_file.empty() ? settings_file : settings_file.parent_path() / "heard.callsigns";
}

bool createSettings(const std::filesystem::path& file, std::string& error) {
    return writeSettings({}, file, Existing::Refuse, error);
}

bool saveSettings(const OperatorSettings& settings, const std::filesystem::path& file,
                  std::string& error) {
    return writeSettings(settings, file, Existing::Replace, error);
}

}  // namespace ultra::app
