#include "app/operator_settings.hpp"

#include <algorithm>
#include <array>
#include <initializer_list>
#include <sstream>

#include "app/files.hpp"
#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "rig/radio_models.hpp"
#include "rig/radio_settings.hpp"

namespace ultra::app {

std::string SettingsSource::at(const std::string& name) const {
    const auto line = lines.find(name);
    if (line == lines.end()) return {};
    return file + ", line " + std::to_string(line->second) + ": " + name + ": ";
}

namespace {

// How long a decoded frame may take to reach control: the design bound of a real station's
// receiver thread, 100 ms (engine.md, Threads).
constexpr SampleTime kDecodeBound = samplesFromMs(100);

// A day of the fastest call's data is under 100 MB: past this a number is a slip.
constexpr double kMostMbADay = 100000.0;

struct KeyingName {
    audio::PttKind kind;
    const char* name;
};
constexpr std::array kKeyingNames{
    KeyingName{audio::PttKind::Vox, "vox"}, KeyingName{audio::PttKind::SerialRts, "rts"},
    KeyingName{audio::PttKind::SerialDtr, "dtr"}, KeyingName{audio::PttKind::Cat, "cat"}};

// The window needs the field even when the setting has no line in the file. A missing value
// can still be explained at the line that requires it, such as the choice of serial keying.
struct Refusal {
    const SettingsSource& source;
    std::string& error;
    std::vector<std::string>* fields;

    bool reject(std::initializer_list<const char*> names, const std::string& why,
                const char* required_by = nullptr) const {
        if (fields) fields->assign(names.begin(), names.end());
        for (const char* name : names)
            error += source.at(name);
        if (error.empty() && required_by) error = source.at(required_by);
        error += why;
        return false;
    }
};

struct Range {
    const char* name;
    const char* what;
    std::optional<double> value;  // none: left to its default
    double low;
    double high;
    const char* unit;
    bool used = true;
};

// NaN fails both comparisons.
bool holds(const Range& range) {
    return !range.value || (*range.value >= range.low && *range.value <= range.high);
}

bool within(const Range& range, const Refusal& fault) {
    if (!range.used || holds(range)) return true;
    std::ostringstream text;
    text << range.what << " must be from " << range.low << " to " << range.high << " "
         << range.unit;
    return fault.reject({range.name}, text.str());
}

Range inputChannelOf(const OperatorSettings& s) {
    return {
        "input_channel",     "the input channel", static_cast<double>(s.input_channel), 0.0, 32.0,
        "(0 hears them all)"};
}

bool inRange(const OperatorSettings& s, const Refusal& fault) {
    const bool vox = s.ptt.kind == audio::PttKind::Vox;
    const std::array ranges{
        inputChannelOf(s),
        Range{"tx_level", "the transmit level", s.tx_level, 1e-3, 1.0, "of full scale"},
        Range{"vox_attack_ms", "the VOX attack", s.vox_attack_ms, 0.0, 1000.0, "ms", vox},
        Range{"vox_hang_ms", "the VOX hang", s.vox_hang_ms, 0.0, 2550.0, "ms", vox},
        Range{"command_latency_ms", "the keying command", s.command_latency_ms, 0.0, 1000.0, "ms",
              !vox},
        Range{"tx_delay_ms", "the radio's switching time", s.tx_delay_ms, 0.0, 1000.0, "ms", !vox},
        Range{"ptt_tail_ms", "the time keyed after the audio", s.ptt_tail_ms, 0.0, 1000.0, "ms",
              !vox},
        Range{"rx_recovery_ms", "the receiver's recovery", s.rx_recovery_ms, 0.0, 2550.0, "ms"},
        Range{"input_latency_ms", "the input latency", s.input_latency_ms, 0.0, 1000.0, "ms"},
        Range{"output_latency_ms", "the output latency", s.output_latency_ms, 0.0, 1000.0, "ms"},
        Range{"duty_window_min", "the duty window", s.duty_window_min, 1.0, 60.0, "minutes"},
        Range{"duty_limit_pct", "the duty limit", s.duty_limit_pct, 1.0, 100.0, "%"},
        Range{"duty_longest_s", "the longest key-down", s.duty_longest_s, 1.0, 3600.0, "s"},
    };
    return std::ranges::all_of(ranges, [&](const Range& range) { return within(range, fault); });
}

SampleTime samplesOfMs(double ms) {
    return samplesFromSeconds(ms / 1000.0);
}

}  // namespace

// The output's is the card's buffering, an estimate, and the input's the least it can be: a sample
// waits for its period to fill. The output's may be next to nothing: all of it is spread
// (audio::KeyingTiming). The input's taken longer than it is, this station would hear signals end
// before they do and answer too early, where no window looks; taken shorter, it answers late by the
// difference. The radio adds its own to both (its IF filter, its USB codec), which no operator
// knows and the protocol's guard absorbs.
CardLatency assumedLatency(const audio::SoundCardConfig& card) {
    const auto period = static_cast<SampleTime>(card.period_samples);
    return {.input = period, .output = period * card.periods};
}

namespace {

audio::KeyingTiming keyingOf(const OperatorSettings& s, const audio::SoundCardConfig& card) {
    const CardLatency assumed = assumedLatency(card);
    const auto latency = [](const std::optional<double>& ms, SampleTime unset) {
        return ms ? samplesOfMs(*ms) : unset;
    };
    // Only the selected method's values are bounded and safe to convert to samples.
    const bool vox = s.ptt.kind == audio::PttKind::Vox;
    const double command_ms = vox ? 0.0 : s.command_latency_ms.value_or(firstCommandMs(s.ptt.kind));
    audio::KeyingTiming keying = audio::keyedThrough(s.ptt.kind, samplesOfMs(command_ms), {});
    if (vox) {
        keying.vox_attack = samplesOfMs(s.vox_attack_ms);
        keying.vox_hang = samplesOfMs(s.vox_hang_ms);
    } else {
        keying.tx_delay = samplesOfMs(s.tx_delay_ms);
        keying.ptt_tail = samplesOfMs(s.ptt_tail_ms);
    }
    keying.rx_recovery = samplesOfMs(s.rx_recovery_ms);
    keying.input_latency = latency(s.input_latency_ms, assumed.input);
    keying.output_latency = latency(s.output_latency_ms, assumed.output);
    if (!s.output_latency_ms) keying.output_spread = assumed.output;
    return keying;
}

// Where rig's reader refuses a radio's text it begins with the setting's name, but for the radio's.
const char* refusedOf(const std::string& why) {
    for (const char* name : {"keying_port", "keying_baud", "keying_audio", "cat_lines", "cat_port"})
        if (why.starts_with(name)) return name;
    return "radio";
}

// "127.0.0.1": four numbers up to 255.
bool isAddress(const std::string& text) {
    std::size_t numbers = 0;
    std::istringstream parts(text);
    for (std::string part; std::getline(parts, part, '.'); ++numbers)
        if (part.empty() || part.size() > 3 ||
            part.find_first_not_of("0123456789") != std::string::npos || std::stoi(part) > 255)
            return false;
    return numbers == 4 && text.back() != '.';
}

// The system's default would send the modem's signal to the loudspeakers: a device is chosen.
bool cardsChosen(const OperatorSettings& s, const Refusal& fault) {
    if (s.capture.empty()) return fault.reject({"capture"}, "no sound card input is chosen");
    if (s.playback.empty()) return fault.reject({"playback"}, "no sound card output is chosen");
    return true;
}

// What keys the radio, and the one on CAT where the settings name one. False when either is not all
// there.
bool readKeying(const OperatorSettings& s, RadioPlan& plan, const Refusal& fault) {
    plan.ptt = s.ptt;
    if (keyedByLine(s.ptt.kind) && s.ptt.port.empty())
        return fault.reject({"keying_port"}, "no serial port is chosen for keying", "keying");
    if (s.radio.empty()) {
        if (s.ptt.kind == audio::PttKind::Cat)
            return fault.reject({"radio"}, "no radio is chosen, and CAT needs to know which it is",
                                "keying");
        return true;
    }
    std::string why;
    plan.radio = rig::radioConfigOf({.radio = s.radio,
                                     .keying = keyingName(s.ptt.kind),
                                     .keying_port = s.ptt.port,
                                     .keying_baud = s.keying_baud,
                                     .keying_audio = s.keying_audio,
                                     .cat_lines = s.cat_lines,
                                     .cat_port = s.cat_port},
                                    why);
    if (!plan.radio) return fault.reject({refusedOf(why)}, why);
    const rig::RadioModel* const model = rig::findRadioModel(plan.radio->model);
    if (model->port != rig::RadioPort::Serial || !plan.radio->port.empty()) return true;
    return fault.reject({"keying_port"},
                        "no serial port is chosen for the " + rig::radioTitle(*model), "radio");
}

// The bound is on the whole path, so point to all of its settings in the file.
bool timingFits(const engine::StationSettings& station, SampleTime period, const Refusal& fault) {
    const bool vox = station.keying.method == audio::KeyingMethod::Vox;
    if (!engine::withinAnswerEnvelope(station, period)) {
        const char* why = "the station needs shorter latencies or faster keying to answer in time";
        if (vox)
            return fault.reject({"input_latency_ms", "output_latency_ms", "vox_attack_ms"}, why);
        return fault.reject(
            {"input_latency_ms", "output_latency_ms", "command_latency_ms", "tx_delay_ms"}, why);
    }
    if (engine::validStationSettings(station, period)) return true;
    // What the checks above leave is how long the radio is deaf after its own signal.
    const char* why =
        "the radio takes longer to hear again after it transmits than the protocol allows";
    if (vox) return fault.reject({"rx_recovery_ms", "vox_hang_ms"}, why);
    // keyedThrough sets command spread to command latency, so in deafAfterBound the tail plus
    // spread always covers the command less the nonnegative output latency.
    return fault.reject({"rx_recovery_ms", "ptt_tail_ms", "command_latency_ms"}, why);
}

void setDuty(const OperatorSettings& s, engine::StationSettings& station) {
    station.duty_window = samplesFromSeconds(s.duty_window_min * 60.0);
    if (!s.duty_limit_pct && !s.duty_longest_s) return;
    station.duty_limit = engine::DutyLimit{
        .fraction = s.duty_limit_pct.value_or(100.0) / 100.0,
        .longest = s.duty_longest_s ? samplesFromSeconds(*s.duty_longest_s) : station.duty_window};
}

}  // namespace

const char* keyingName(audio::PttKind kind) {
    return std::ranges::find(kKeyingNames, kind, &KeyingName::kind)->name;
}

std::optional<audio::PttKind> keyingNamed(const std::string& name) {
    const auto found = std::ranges::find(kKeyingNames, name, &KeyingName::name);
    return found == kKeyingNames.end() ? std::nullopt : std::optional(found->kind);
}

double firstCommandMs(audio::PttKind kind) {
    return secondsFromSamples(audio::firstCommandLatency(kind)) * 1000.0;
}

std::optional<StationPlan> planStation(const OperatorSettings& settings, std::string& error,
                                       const SettingsSource& source,
                                       std::vector<std::string>* fields) {
    error.clear();
    if (fields) fields->clear();
    const Refusal fault{source, error, fields};
    const std::optional<wire::Callsign> callsign = wire::makeCallsign(settings.callsign);
    if (!callsign) {
        fault.reject({"callsign"}, settings.callsign.empty()
                                       ? "no callsign is set"
                                       : "\"" + settings.callsign + "\" is not a valid callsign");
        return std::nullopt;
    }
    StationPlan plan{};
    if (!cardsChosen(settings, fault) || !inRange(settings, fault) ||
        !readKeying(settings, plan, fault))
        return std::nullopt;
    if (settings.recording && settings.recording_folder.empty()) {
        fault.reject({"recording_folder"}, "no folder is chosen for the recording", "recording");
        return std::nullopt;
    }
    plan.card.capture = settings.capture;
    plan.card.input_channel = static_cast<std::size_t>(settings.input_channel);
    plan.card.playback = settings.playback;
    engine::StationSettings& station = plan.station;
    station.callsign = *callsign;
    station.threading = engine::Threading::Threads;
    station.peak = settings.tx_level;
    station.band = settings.band;
    station.ofdm_rate = engine::ofdmRatePolicy(settings.band);
    station.answering = settings.answering;
    station.listen_first = settings.listen_first;
    station.decode_bound = kDecodeBound;
    station.keying = keyingOf(settings, plan.card);
    setDuty(settings, station);
    if (settings.recording) station.record_to = pathOf(settings.recording_folder);
    // A second over what the protocol and the radio's own timing can add up to.
    plan.longest_key_down = engine::kMaxKeyDownSpanSamples + station.keying.command_latency +
                            station.keying.tx_delay + station.keying.ptt_tail +
                            station.keying.vox_attack + samplesFromMs(1000);
    const auto period = static_cast<SampleTime>(plan.card.period_samples);
    if (!timingFits(station, period, fault)) return std::nullopt;
    return plan;
}

bool checkSettings(const OperatorSettings& settings, std::string& error,
                   const SettingsSource& source, std::vector<std::string>* fields) {
    OperatorSettings checked = settings;
    // No other check depends on these.
    if (checked.callsign.empty()) checked.callsign = "N0CALL";
    if (checked.capture.empty()) checked.capture = "any";
    if (checked.playback.empty()) checked.playback = "any";
    return planStation(checked, error, source, fields).has_value();
}

std::optional<MonitorPlan> planMonitor(const OperatorSettings& settings, std::string& error,
                                       const SettingsSource& source,
                                       std::vector<std::string>* fields) {
    error.clear();
    if (fields) fields->clear();
    const Refusal fault{source, error, fields};
    if (settings.capture.empty()) {
        fault.reject({"capture"}, "no sound card input is chosen");
        return std::nullopt;
    }
    if (!within(inputChannelOf(settings), fault)) return std::nullopt;
    MonitorPlan plan{};
    plan.card.capture = settings.capture;
    plan.card.input_channel = static_cast<std::size_t>(settings.input_channel);
    plan.card.capture_only = true;
    // Keying that is not all set yet keeps nobody from listening: the frequency is not shown then.
    std::string unset;
    if (const std::optional<RadioPlan> keying = planRadio(settings, unset))
        plan.radio = keying->radio;
    if (!settings.monitor_save) return plan;
    if (settings.monitor_folder.empty()) {
        fault.reject({"monitor_folder"}, "no folder is chosen for the monitor's files",
                     "monitor_save");
        return std::nullopt;
    }
    if (!(settings.monitor_mb_a_day >= 1.0 && settings.monitor_mb_a_day <= kMostMbADay)) {
        fault.reject({"monitor_mb_a_day"}, "the monitor saves 1 to 100000 MB a day");
        return std::nullopt;
    }
    plan.save_to = pathOf(settings.monitor_folder);
    plan.bytes_a_day = static_cast<std::uint64_t>(settings.monitor_mb_a_day * 1e6);
    return plan;
}

std::optional<HostPlan> planHost(const OperatorSettings& settings, std::string& error,
                                 const SettingsSource& source) {
    error = source.host_fault;
    if (!error.empty()) return std::nullopt;
    const Refusal fault{source, error, nullptr};
    if (!isAddress(settings.host_address)) {
        fault.reject({"host_address"},
                     "\"" + settings.host_address + "\" is not an address such as 127.0.0.1");
        return std::nullopt;
    }
    if (!within(Range{"host_port", "the host's port", static_cast<double>(settings.host_port), 1.0,
                      65534.0, "(data takes the next one)"},
                fault))
        return std::nullopt;
    return HostPlan{.address = settings.host_address,
                    .port = static_cast<std::uint16_t>(settings.host_port),
                    .received_to = pathOf(settings.received_folder)};
}

std::optional<RadioPlan> planRadio(const OperatorSettings& settings, std::string& error) {
    error.clear();
    RadioPlan plan;
    if (!readKeying(settings, plan, Refusal{{}, error, nullptr})) return std::nullopt;
    return plan;
}

}  // namespace ultra::app
