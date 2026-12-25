#include "app/operator_settings.hpp"

#include <algorithm>
#include <array>
#include <sstream>

#include "app/files.hpp"
#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "rig/radio_models.hpp"
#include "rig/radio_settings.hpp"

namespace ultra::app {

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
    KeyingName{audio::PttKind::SerialDtr, "dtr"}, KeyingName{audio::PttKind::Cat, "cat"}};

struct Range {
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

bool inRange(const OperatorSettings& s, std::string& error) {
    const std::array ranges{
        Range{"the transmit level", s.tx_level, 1e-3, 1.0, "of full scale"},
        Range{"the VOX attack", s.vox_attack_ms, 0.0, 1000.0, "ms"},
        Range{"the VOX hang", s.vox_hang_ms, 0.0, 2550.0, "ms"},
        Range{"the keying command", s.command_latency_ms, 0.0, 1000.0, "ms"},
        Range{"the radio's switching time", s.tx_delay_ms, 0.0, 1000.0, "ms"},
        Range{"the time keyed after the audio", s.ptt_tail_ms, 0.0, 1000.0, "ms"},
        Range{"the receiver's recovery", s.rx_recovery_ms, 0.0, 2550.0, "ms"},
        Range{"the input latency", s.input_latency_ms, 0.0, 1000.0, "ms"},
        Range{"the output latency", s.output_latency_ms, 0.0, 1000.0, "ms"},
        Range{"the duty window", s.duty_window_min, 1.0, 60.0, "minutes"},
        Range{"the duty limit", s.duty_limit_pct, 1.0, 100.0, "%"},
        Range{"the longest key-down", s.duty_longest_s, 1.0, 3600.0, "s"},
    };
    for (const Range& range : ranges) {
        if (holds(range)) continue;
        std::ostringstream text;
        text << range.what << " must be from " << range.low << " to " << range.high << " "
             << range.unit;
        error = text.str();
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

// The radio on CAT, into `radio`, none where the settings name none. False, and `error`, when what
// keys the radio, or reaches it, is not all there.
bool readKeying(const OperatorSettings& s, std::optional<rig::RadioConfig>& radio,
                std::string& error) {
    const bool by_line =
        s.ptt.kind == audio::PttKind::SerialRts || s.ptt.kind == audio::PttKind::SerialDtr;
    if (s.radio.empty()) {
        if (s.ptt.kind == audio::PttKind::Cat)
            error = "no radio is chosen, and CAT needs to know which it is";
        else if (by_line && s.ptt.port.empty())
            error = "no serial port is chosen for keying";
        else
            return true;
        return false;
    }
    radio = rig::radioConfigOf({.radio = s.radio,
                                .keying = keyingName(s.ptt.kind),
                                .keying_port = s.ptt.port,
                                .keying_baud = s.keying_baud,
                                .keying_audio = s.keying_audio,
                                .cat_lines = s.cat_lines},
                               error);
    if (!radio) return false;
    const rig::RadioModel* const model = rig::findRadioModel(radio->model);
    if (model->port != rig::RadioPort::Serial || !radio->port.empty()) return true;
    error = "no serial port is chosen for the " + rig::radioTitle(*model);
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

std::optional<StationPlan> planStation(const OperatorSettings& settings, std::string& error) {
    const std::optional<wire::Callsign> callsign = wire::makeCallsign(settings.callsign);
    if (!callsign) {
        error = settings.callsign.empty() ? "no callsign is set"
                                          : "\"" + settings.callsign + "\" is not a valid callsign";
        return std::nullopt;
    }
    StationPlan plan{};
    if (!inRange(settings, error) || !readKeying(settings, plan.radio, error)) return std::nullopt;
    if (settings.recording && settings.recording_folder.empty()) {
        error = "no folder is chosen for the recording";
        return std::nullopt;
    }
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
                            station.keying.tx_delay + station.keying.ptt_tail +
                            station.keying.vox_attack + samplesFromMs(1000);
    const auto period = static_cast<SampleTime>(plan.card.period_samples);
    if (!engine::withinAnswerEnvelope(station, period)) {
        error =
            "these latencies and the radio's keying make the station answer later than the "
            "protocol "
            "allows";
        return std::nullopt;
    }
    // What the checks above leave: the time the radio is deaf after its own signal, as its frames
    // announce it.
    if (!engine::validStationSettings(station, period)) {
        error = "the radio takes longer to hear again after it transmits than the protocol allows";
        return std::nullopt;
    }
    return plan;
}

}  // namespace ultra::app
