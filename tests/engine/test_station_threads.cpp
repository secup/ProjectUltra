// StationCore in Threads, the real card's threading: the callback only moves samples and runs the
// playout, a receiver thread and a control thread do the rest. Two stations call over sim::Air;
// each callback waits until its station has caught up, so the run is the real threads and queues
// at a decode time of zero.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <thread>

#include "check.hpp"
#include "engine/station_core.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"

namespace ultra::engine {

namespace {

constexpr double kPeak = 0.5;

class Silent : public sim::CardClient {
   public:
    bool period(std::span<const float> /*heard*/, std::span<float> played) override {
        std::fill(played.begin(), played.end(), 0.0F);
        return false;
    }
};

sim::StationConfig radio() {
    sim::StationConfig config{};
    config.keying.mode = sim::KeyingMode::Ptt;
    config.keying.command_latency_s = 0.05;
    config.keying.tx_delay_s = 0.015;
    config.keying.rx_recovery_s = 0.02;
    config.transmitter.pep_amplitude = kPeak;
    config.receiver.noise_sigma = 0.01;
    return config;
}

StationSettings threaded(const char* callsign, const sim::StationConfig& config,
                         std::uint64_t seed) {
    Silent silent;
    const sim::VirtualCard probe(config.card, silent);
    StationSettings settings{};
    settings.callsign = wire::makeCallsign(callsign).value_or(wire::Callsign{});
    settings.threading = Threading::Threads;
    settings.peak = kPeak;
    settings.keying.method = audio::KeyingMethod::Ptt;
    settings.keying.input_latency = static_cast<SampleTime>(probe.inputLatencySamples());
    settings.keying.command_latency = 2400;
    settings.keying.tx_delay = 720;
    settings.keying.ptt_tail = 480;
    settings.keying.rx_recovery = 960;
    settings.decode_bound = 4800;
    settings.seed = seed;
    return settings;
}

// The card's callback: the period, then a wait until the station's threads have taken it all.
class Card : public sim::CardClient {
   public:
    explicit Card(const StationSettings& settings) : core(settings) { core.start(); }
    bool period(std::span<const float> heard, std::span<float> played) override {
        const bool ptt = core.period(heard, played);
        while (!core.caughtUp())
            std::this_thread::yield();
        return ptt;
    }
    StationCore core;
};

int connectsOf(StationCore& core, bool& connected) {
    std::array<StationEvent, 16> events{};
    int connects = 0;
    while (const std::size_t n = core.poll(events)) {
        for (const StationEvent& event : std::span(events).first(n)) {
            connects += event.kind == StationEventKind::Connected ? 1 : 0;
            connected = connected || event.kind == StationEventKind::Connected;
        }
    }
    return connects;
}

}  // namespace

ULTRA_TEST(twoThreadedStationsConnect) {
    const std::array<sim::StationConfig, 2> configs{radio(), radio()};
    Card a(threaded("VE2ABC", configs[0], 1));
    Card b(threaded("W1AW", configs[1], 2));
    const std::array<sim::PairConfig, 2> pairs{
        {{.from = 0, .to = 1, .snr_db = 10.0}, {.from = 1, .to = 0, .snr_db = 10.0}}};
    const std::array<sim::CardClient*, 2> clients{&a, &b};
    sim::Air air(configs, pairs, clients, 3);
    CHECK(a.core.call(wire::makeCallsign("W1AW").value_or(wire::Callsign{})));
    bool a_connected = false;
    bool b_connected = false;
    int connects = 0;
    while (air.now() < SampleTime{30} * 48000 && !(a_connected && b_connected)) {
        air.run(4800);
        connects += connectsOf(a.core, a_connected) + connectsOf(b.core, b_connected);
    }
    CHECK(a_connected && b_connected && connects == 2);
    CHECK(a.core.droppedSamples() == 0 && b.core.droppedSamples() == 0);
    a.core.stop();
    a.core.stop();  // twice is harmless; b stops in its destructor
}

}  // namespace ultra::engine
