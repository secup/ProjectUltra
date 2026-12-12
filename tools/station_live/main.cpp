// station_live: one StationCore, Threads, on a real sound card and a VOX-keyed radio - a v2 CONNECT
// on the air (docs/design/tools.md). It prints the station's events as they come.
//
//   station_live --list
//   station_live --me VE2ABC [--call W1AW] [--capture NAME] [--playback NAME] [--seconds 120]
//                [--take-calls 0|1] [--peak 0.5] [--vox-attack-ms 30] [--vox-hang-ms 500]
//                [--rx-recovery-ms 20] [--input-latency-ms M] [--output-latency-ms M]
//
// Unset, each latency is the card's buffering; the radio's own (its IF filter, its USB codec) is
// unknown to the station, as on any rig: the protocol's guard absorbs it.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "audio/sound_card.hpp"
#include "engine/station_core.hpp"

namespace ultra::live {

namespace {

using Options = std::map<std::string, std::string>;

std::optional<Options> parseOptions(const std::vector<std::string>& args) {
    Options options;
    for (std::size_t i = 0; i < args.size(); ++i) {
        if (args[i].rfind("--", 0) != 0) return std::nullopt;
        const std::string key = args[i].substr(2);
        const bool flag = key == "list";
        if (!flag && i + 1 >= args.size()) return std::nullopt;
        if (!options.emplace(key, flag ? "1" : args[++i]).second) return std::nullopt;
    }
    return options;
}

std::optional<double> number(const Options& options, const std::string& key, double fallback) {
    const auto found = options.find(key);
    if (found == options.end()) return fallback;
    std::size_t used = 0;
    const double value = std::stod(found->second, &used);
    if (used != found->second.size() || !std::isfinite(value)) return std::nullopt;
    return value;
}

SampleTime samplesOfMs(double ms) {
    return static_cast<SampleTime>(std::lround(ms * 48.0));
}

int list() {
    std::string error;
    const std::optional<audio::CardDevices> devices = audio::listCardDevices(error);
    if (!devices) {
        std::cerr << "station_live: " << error << "\n";
        return 1;
    }
    std::cout << "capture (the default first):\n";
    for (const std::string& name : devices->capture)
        std::cout << "  " << name << "\n";
    std::cout << "playback (the default first):\n";
    for (const std::string& name : devices->playback)
        std::cout << "  " << name << "\n";
    return 0;
}

const char* kindName(engine::StationEventKind kind) {
    switch (kind) {
        case engine::StationEventKind::Calling:
            return "Calling";
        case engine::StationEventKind::Connected:
            return "Connected";
        case engine::StationEventKind::CallFailed:
            return "CallFailed";
        case engine::StationEventKind::Disconnected:
            return "Disconnected";
        case engine::StationEventKind::FrameHeard:
            return "FrameHeard";
        case engine::StationEventKind::FrameSent:
            return "FrameSent";
    }
    return "?";
}

void print(const engine::StationEvent& event) {
    std::cout << static_cast<double>(event.at) / 48000.0 << " s  " << kindName(event.kind);
    if (event.kind == engine::StationEventKind::FrameHeard) {
        const bool decoded = event.frame_kind == rx::RxEventKind::FrameDecoded;
        std::cout << (decoded ? " decoded" : " failed") << ", SNR " << event.evidence.channel_snr_db
                  << " dB, CFO " << event.evidence.cfo_hz << " Hz";
    }
    std::cout << "\n" << std::flush;
}

// The card's callback is the station's.
class Station : public audio::CardCallback {
   public:
    explicit Station(const engine::StationSettings& settings) : core(settings) {}
    bool period(std::span<const float> heard, std::span<float> played) override {
        return core.period(heard, played);
    }
    engine::StationCore core;
};

// The station as the options describe it, on a card buffered `buffered_ms` each way; none if
// an option is malformed.
std::optional<engine::StationSettings> settingsOf(const Options& options, double buffered_ms) {
    const auto me = options.find("me");
    const std::optional<wire::Callsign> callsign =
        me == options.end() ? std::nullopt : wire::makeCallsign(me->second);
    const auto take = number(options, "take-calls", 1.0);
    const auto peak = number(options, "peak", 0.5);
    const auto attack = number(options, "vox-attack-ms", 30.0);
    const auto hang = number(options, "vox-hang-ms", 500.0);
    const auto recovery = number(options, "rx-recovery-ms", 20.0);
    const auto input_ms = number(options, "input-latency-ms", buffered_ms);
    const auto output_ms = number(options, "output-latency-ms", buffered_ms);
    if (!callsign || !take || !peak || !attack || !hang || !recovery || !input_ms || !output_ms)
        return std::nullopt;
    engine::StationSettings settings{};
    settings.callsign = *callsign;
    settings.threading = engine::Threading::Threads;
    settings.peak = *peak;
    settings.take_calls = *take != 0.0;
    settings.decode_bound = 4800;
    settings.seed =
        static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    settings.keying.method = audio::KeyingMethod::Vox;
    settings.keying.vox_attack = samplesOfMs(*attack);
    settings.keying.vox_hang = samplesOfMs(*hang);
    settings.keying.rx_recovery = samplesOfMs(*recovery);
    settings.keying.input_latency = samplesOfMs(*input_ms);
    settings.keying.output_latency = samplesOfMs(*output_ms);
    return settings;
}

audio::SoundCardConfig cardConfigOf(const Options& options) {
    audio::SoundCardConfig config{};
    if (const auto c = options.find("capture"); c != options.end()) config.capture = c->second;
    if (const auto p = options.find("playback"); p != options.end()) config.playback = p->second;
    return config;
}

// Prints the station's events for `seconds`, then hangs up and lets a Disconnect go.
void runFor(engine::StationCore& core, double seconds) {
    std::vector<engine::StationEvent> events(64);
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < until) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        while (const std::size_t n = core.poll(events))
            for (const engine::StationEvent& event : std::span(events).first(n))
                print(event);
    }
    (void)core.hangUp();
    std::this_thread::sleep_for(std::chrono::seconds(10));
}

int live(const Options& options) {
    std::optional<wire::Callsign> peer;
    if (const auto call = options.find("call"); call != options.end()) {
        peer = wire::makeCallsign(call->second);
        if (!peer) return 2;
    }
    const auto seconds = number(options, "seconds", 120.0);
    const audio::SoundCardConfig card_config = cardConfigOf(options);
    const double buffered_ms =
        static_cast<double>(card_config.period_samples * card_config.periods) / 48.0;
    const std::optional<engine::StationSettings> settings = settingsOf(options, buffered_ms);
    if (!seconds || !settings) return 2;
    Station station(*settings);
    std::string error;
    const std::unique_ptr<audio::SoundCard> card =
        audio::SoundCard::open(card_config, station, error);
    if (!card) {
        std::cerr << "station_live: " << error << "\n";
        return 1;
    }
    std::cout << "capture: " << card->captureName() << "\nplayback: " << card->playbackName()
              << "\nlatency in/out: " << static_cast<double>(settings->keying.input_latency) / 48.0
              << " / " << static_cast<double>(settings->keying.output_latency) / 48.0 << " ms\n";
    station.core.start();
    if (!card->start(error)) {
        std::cerr << "station_live: " << error << "\n";
        return 1;
    }
    if (peer) (void)station.core.call(*peer);
    runFor(station.core, *seconds);
    card->stop();
    station.core.stop();
    std::cout << "bad periods " << card->badPeriods() << ", dropped samples "
              << station.core.droppedSamples() << "\n";
    return 0;
}

}  // namespace

}  // namespace ultra::live

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        const std::optional<ultra::live::Options> options = ultra::live::parseOptions(args);
        if (options && options->contains("list")) return ultra::live::list();
        const int status = options ? ultra::live::live(*options) : 2;
        if (status == 2) std::cerr << "usage: station_live --me CALL [options] (see the source)\n";
        return status;
    } catch (const std::exception& error) {  // a number that does not parse
        std::cerr << "station_live: " << error.what() << "\n";
        return 2;
    }
}
