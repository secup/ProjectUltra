#include "sweep_common/stations.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "base/units.hpp"
#include "dsp/resampler.hpp"
#include "wire/station.hpp"

namespace ultra::sweep {

namespace {

// A client that plays nothing, to read a card's input latency before the stations exist.
class Silent : public sim::CardClient {
   public:
    bool period(std::span<const float> /*heard*/, std::span<float> played) override {
        std::fill(played.begin(), played.end(), 0.0F);
        return false;
    }
};

}  // namespace

SampleTime samplesOf(double seconds) {
    return static_cast<SampleTime>(std::lround(seconds * kSampleRateHz));
}

double airSeconds(SampleTime at, double clock_ppm) {
    const double step = 1.0 + fractionFromPpm(clock_ppm);
    const double position = static_cast<double>(at);
    const double seconds = position / (kSampleRateHz * step);
    // Coincident card and air edges must print the same deadline. Test the card's
    // forward mapping before using the integer edge so fractional times stay fractional.
    const double edge = std::round(seconds * kSampleRateHz);
    return edge * step == position ? edge / kSampleRateHz : seconds;
}

bool clockFits(double clock_ppm) {
    for (const double sign : {-1.0, 1.0}) {
        const double step = 1.0 + fractionFromPpm(sign * clock_ppm / 2.0);  // stationConfig's card
        if (!(step > 0.0) || std::abs(step - 1.0) > dsp::kMaxStepOffset ||
            std::abs(1.0 / step - 1.0) > dsp::kMaxStepOffset)
            return false;
    }
    return true;
}

std::optional<std::optional<sim::FadingProfile>> fadingOf(const std::string& name) {
    if (name == "awgn") return std::optional<sim::FadingProfile>{};
    if (name == "good") return std::optional<sim::FadingProfile>{sim::kItuGood};
    if (name == "moderate") return std::optional<sim::FadingProfile>{sim::kItuModerate};
    if (name == "poor") return std::optional<sim::FadingProfile>{sim::kItuPoor};
    return std::nullopt;
}

sim::KeyingConfig radioKeying(bool vox) {
    sim::KeyingConfig keying{};
    keying.mode = vox ? sim::KeyingMode::Vox : sim::KeyingMode::Ptt;
    keying.command_latency_s = vox ? 0.0 : 0.05;
    keying.tx_delay_s = 0.015;
    keying.vox_attack_s = vox ? 0.03 : 0.0;
    keying.vox_hang_s = vox ? 0.5 : 0.0;
    keying.rx_recovery_s = 0.02;
    return keying;
}

audio::KeyingTiming stationKeying(const sim::KeyingConfig& radio, const sim::CardConfig& card) {
    Silent silent;
    const sim::VirtualCard probe(card, silent);
    audio::KeyingTiming timing{};
    timing.method =
        radio.mode == sim::KeyingMode::Vox ? audio::KeyingMethod::Vox : audio::KeyingMethod::Ptt;
    timing.output_latency = static_cast<SampleTime>(probe.outputLatencySamples());
    timing.input_latency = static_cast<SampleTime>(probe.inputLatencySamples());
    timing.command_latency = samplesOf(radio.command_latency_s);
    timing.tx_delay = samplesOf(radio.tx_delay_s);
    timing.ptt_tail = radio.mode == sim::KeyingMode::Ptt ? kPttTail : 0;
    timing.vox_attack = samplesOf(radio.vox_attack_s);
    timing.vox_hang = samplesOf(radio.vox_hang_s);
    timing.rx_recovery = samplesOf(radio.rx_recovery_s);
    return timing;
}

sim::StationConfig stationConfig(const Radios& radios, double sign) {
    sim::StationConfig config{};
    config.card.clock_ppm = sign * radios.clock_ppm / 2.0;
    config.keying = radioKeying(radios.vox);
    config.transmitter.pep_amplitude = kPeak;
    config.receiver.noise_sigma = kNoiseSigma;
    config.receiver.if_filter = radios.if_filter;
    config.dial_error_hz = sign * radios.dial_hz / 2.0;
    if (sign > 0.0) config.dial_change = radios.dial_change;
    return config;
}

engine::StationSettings stationSettings(const char* callsign, const sim::StationConfig& config,
                                        std::uint64_t seed) {
    engine::StationSettings settings{};
    settings.callsign = wire::makeCallsign(callsign).value_or(wire::Callsign{});
    settings.peak = kPeak;
    settings.keying = stationKeying(config.keying, config.card);
    settings.decode_costs = engine::kSlowestStationDecodeCosts;
    settings.decode_bound = settings.decode_costs.ofdm.read;
    settings.render_costs = engine::kSlowestStationRenderCosts;
    settings.seed = seed;
    return settings;
}

Station::Station(const engine::StationSettings& settings) : core(settings) {
    if (!engine::validStationSettings(settings))
        throw std::invalid_argument("settings no station may run on");
}

}  // namespace ultra::sweep
