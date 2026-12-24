#include "app/operator_settings.hpp"

#include <array>
#include <sstream>

#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"

namespace ultra::app {

namespace {

// How long a decoded frame may take to reach control: the design bound of a real station's
// receiver thread, 100 ms (engine.md, Threads).
constexpr SampleTime kDecodeBound = samplesFromMs(100);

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
    audio::KeyingTiming keying{};
    keying.method = audio::KeyingMethod::Vox;
    keying.vox_attack = samplesOfMs(s.vox_attack_ms);
    keying.vox_hang = samplesOfMs(s.vox_hang_ms);
    keying.rx_recovery = samplesOfMs(s.rx_recovery_ms);
    keying.input_latency = latency(s.input_latency_ms);
    keying.output_latency = latency(s.output_latency_ms);
    return keying;
}

void setDuty(const OperatorSettings& s, engine::StationSettings& station) {
    station.duty_window = samplesFromSeconds(s.duty_window_min * 60.0);
    if (!s.duty_limit_pct && !s.duty_longest_s) return;
    station.duty_limit = engine::DutyLimit{
        .fraction = s.duty_limit_pct.value_or(100.0) / 100.0,
        .longest = s.duty_longest_s ? samplesFromSeconds(*s.duty_longest_s) : station.duty_window};
}

}  // namespace

std::optional<StationPlan> planStation(const OperatorSettings& settings, std::string& error) {
    const std::optional<wire::Callsign> callsign = wire::makeCallsign(settings.callsign);
    if (!callsign) {
        error = settings.callsign.empty() ? "no callsign is set"
                                          : "\"" + settings.callsign + "\" is not a valid callsign";
        return std::nullopt;
    }
    if (!inRange(settings, error)) return std::nullopt;
    StationPlan plan{};
    plan.card.capture = settings.capture;
    plan.card.playback = settings.playback;
    engine::StationSettings& station = plan.station;
    station.callsign = *callsign;
    station.threading = engine::Threading::Threads;
    station.peak = settings.tx_level;
    station.band = settings.band;
    station.ofdm_rate = engine::ofdmRatePolicy(settings.band);
    station.answering =
        settings.take_calls ? session::Answering::Automatic : session::Answering::Off;
    station.decode_bound = kDecodeBound;
    station.keying = keyingOf(settings, plan.card);
    setDuty(settings, station);
    const auto period = static_cast<SampleTime>(plan.card.period_samples);
    if (!engine::withinAnswerEnvelope(station, period)) {
        error =
            "these latencies and VOX attack make the station answer later than the protocol "
            "allows";
        return std::nullopt;
    }
    // What the checks above leave: the time the radio is deaf after its own signal, as its frames
    // announce it.
    if (!engine::validStationSettings(station, period)) {
        error = "the VOX hang plus the receiver's recovery is longer than the protocol allows";
        return std::nullopt;
    }
    return plan;
}

}  // namespace ultra::app
