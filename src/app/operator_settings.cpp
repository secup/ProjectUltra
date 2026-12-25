#include "app/operator_settings.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <sstream>
#include <system_error>

#include "app/files.hpp"
#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"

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

struct KeyingName {
    audio::PttKind kind;
    const char* name;
};
constexpr std::array kKeyingNames{
    KeyingName{audio::PttKind::Vox, "vox"}, KeyingName{audio::PttKind::SerialRts, "rts"},
    KeyingName{audio::PttKind::SerialDtr, "dtr"}, KeyingName{audio::PttKind::Rigctld, "rigctld"}};

struct Range {
    const char* name;
    const char* what;
    std::optional<double> value;  // none: left to its default
    double low;
    double high;
    const char* unit;
};

// NaN fails both comparisons.
bool holds(const Range& range) {
    return !range.value || (*range.value >= range.low && *range.value <= range.high);
}

bool inRange(const OperatorSettings& s, const SettingsSource& source, std::string& error) {
    const std::array ranges{
        Range{"tx_level", "the transmit level", s.tx_level, 1e-3, 1.0, "of full scale"},
        Range{"vox_attack_ms", "the VOX attack", s.vox_attack_ms, 0.0, 1000.0, "ms"},
        Range{"vox_hang_ms", "the VOX hang", s.vox_hang_ms, 0.0, 2550.0, "ms"},
        Range{"command_latency_ms", "the keying command", s.command_latency_ms, 0.0, 1000.0, "ms"},
        Range{"tx_delay_ms", "the radio's switching time", s.tx_delay_ms, 0.0, 1000.0, "ms"},
        Range{"ptt_tail_ms", "the time keyed after the audio", s.ptt_tail_ms, 0.0, 1000.0, "ms"},
        Range{"rx_recovery_ms", "the receiver's recovery", s.rx_recovery_ms, 0.0, 2550.0, "ms"},
        Range{"input_latency_ms", "the input latency", s.input_latency_ms, 0.0, 1000.0, "ms"},
        Range{"output_latency_ms", "the output latency", s.output_latency_ms, 0.0, 1000.0, "ms"},
        Range{"duty_window_min", "the duty window", s.duty_window_min, 1.0, 60.0, "minutes"},
        Range{"duty_limit_pct", "the duty limit", s.duty_limit_pct, 1.0, 100.0, "%"},
        Range{"duty_longest_s", "the longest key-down", s.duty_longest_s, 1.0, 3600.0, "s"},
    };
    for (const Range& range : ranges) {
        if (holds(range)) continue;
        std::ostringstream text;
        text << range.what << " must be from " << range.low << " to " << range.high << " "
             << range.unit;
        error = source.at(range.name) + text.str();
        return false;
    }
    return true;
}

SampleTime samplesOfMs(double ms) {
    return samplesFromSeconds(ms / 1000.0);
}

audio::KeyingTiming keyingOf(const OperatorSettings& s, const audio::SoundCardConfig& card) {
    // Unset, a latency is the card's buffering, an estimate: the radio adds its own (its IF
    // filter, its USB codec), which no operator knows and the protocol's guard absorbs.
    const auto buffered = static_cast<SampleTime>(card.period_samples) * card.periods;
    const auto latency = [buffered](const std::optional<double>& ms) {
        return ms ? samplesOfMs(*ms) : buffered;
    };
    const double command_ms = s.command_latency_ms.value_or(firstCommandMs(s.ptt.kind));
    audio::KeyingTiming keying = audio::keyedThrough(s.ptt.kind, samplesOfMs(command_ms), {});
    keying.tx_delay = samplesOfMs(s.tx_delay_ms);
    keying.ptt_tail = samplesOfMs(s.ptt_tail_ms);
    keying.vox_attack = samplesOfMs(s.vox_attack_ms);
    keying.vox_hang = samplesOfMs(s.vox_hang_ms);
    keying.rx_recovery = samplesOfMs(s.rx_recovery_ms);
    keying.input_latency = latency(s.input_latency_ms);
    keying.output_latency = latency(s.output_latency_ms);
    return keying;
}

bool canKey(const audio::PttConfig& ptt, const SettingsSource& source, std::string& error) {
    const bool serial =
        ptt.kind == audio::PttKind::SerialRts || ptt.kind == audio::PttKind::SerialDtr;
    if (serial && ptt.port.empty())
        error = source.at(source.lines.contains("keying_port") ? "keying_port" : "keying") +
                "no serial port is chosen for keying";
    else if (ptt.kind == audio::PttKind::Rigctld && (ptt.host.empty() || ptt.tcp_port == 0))
        error = source.at(ptt.host.empty() ? "rigctld_host" : "rigctld_port") +
                "rigctld's computer and port are not set";
    else
        return true;
    return false;
}

// A single dotted decimal IPv4 address. No name lookup and no interpretation as an octal number.
bool bindAddress(const std::string& address) {
    const char* first = address.data();
    const char* const end = first + address.size();
    for (int part = 0; part < 4; ++part) {
        unsigned octet = 0;
        const auto [next, status] = std::from_chars(first, end, octet);
        if (status != std::errc{} || octet > 255 || (*first == '0' && next - first > 1))
            return false;
        if (part == 3) return next == end;
        if (next == end || *next != '.') return false;
        first = next + 1;
    }
    return false;
}

bool hostSettings(const OperatorSettings& s, const SettingsSource& source, std::string& error) {
    if (!bindAddress(s.tnc_bind))
        error = source.at("tnc_bind") + "choose an IPv4 address such as 127.0.0.1";
    else if (s.tnc_command_port == 0 || s.tnc_data_port == 0)
        error = source.at(s.tnc_command_port == 0 ? "tnc_command_port" : "tnc_data_port") +
                "choose a port from 1 to 65535";
    else if (s.tnc_command_port == s.tnc_data_port)
        error = source.at(source.lines.contains("tnc_data_port") ? "tnc_data_port"
                                                                 : "tnc_command_port") +
                "use different command and data ports";
    return error.empty();
}

// The bound is on the whole path, so point to all of its settings in the file.
bool timingFits(const engine::StationSettings& station, SampleTime period,
                const SettingsSource& source, std::string& error) {
    const bool vox = station.keying.method == audio::KeyingMethod::Vox;
    if (!engine::withinAnswerEnvelope(station, period)) {
        error = source.at("input_latency_ms") + source.at("output_latency_ms") +
                (vox ? source.at("vox_attack_ms")
                     : source.at("command_latency_ms") + source.at("tx_delay_ms")) +
                "the station needs shorter latencies or faster keying to answer in time";
        return false;
    }
    if (engine::validStationSettings(station, period)) return true;
    // What the checks above leave is how long the radio is deaf after its own signal.
    error = source.at("rx_recovery_ms") +
            (vox ? source.at("vox_hang_ms")
                 : source.at("ptt_tail_ms") + source.at("command_latency_ms") +
                       source.at("output_latency_ms")) +
            "the radio takes longer to hear again after it transmits than the protocol allows";
    return false;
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
                                       const SettingsSource& source) {
    error.clear();
    const std::optional<wire::Callsign> callsign = wire::makeCallsign(settings.callsign);
    if (!callsign) {
        error =
            source.at("callsign") + (settings.callsign.empty()
                                         ? "no callsign is set"
                                         : "\"" + settings.callsign + "\" is not a valid callsign");
        return std::nullopt;
    }
    if (!inRange(settings, source, error) || !canKey(settings.ptt, source, error) ||
        !hostSettings(settings, source, error))
        return std::nullopt;
    if (settings.recording && settings.recording_folder.empty()) {
        error = source.at(source.lines.contains("recording_folder") ? "recording_folder"
                                                                    : "recording") +
                "no folder is chosen for the recording";
        return std::nullopt;
    }
    StationPlan plan{};
    plan.ptt = settings.ptt;
    plan.card.capture = settings.capture;
    plan.card.playback = settings.playback;
    engine::StationSettings& station = plan.station;
    station.callsign = *callsign;
    station.threading = engine::Threading::Threads;
    station.peak = settings.tx_level;
    station.band = settings.band;
    station.ofdm_rate = engine::ofdmRatePolicy(settings.band);
    station.answering = settings.answering;
    station.decode_bound = kDecodeBound;
    station.keying = keyingOf(settings, plan.card);
    setDuty(settings, station);
    if (settings.recording) station.record_to = pathOf(settings.recording_folder);
    // A second over what the protocol and the radio's own timing can add up to.
    plan.longest_key_down = engine::kMaxKeyDownSpanSamples + station.keying.command_latency +
                            station.keying.tx_delay + station.keying.ptt_tail + samplesFromMs(1000);
    const auto period = static_cast<SampleTime>(plan.card.period_samples);
    if (!timingFits(station, period, source, error)) return std::nullopt;
    return plan;
}

}  // namespace ultra::app
