// A streamed burst in Threads, in real time (engine.md, Streaming a burst): two threaded stations
// over sim::Air, the air paced to the wall clock and the cards never waiting for their stations,
// as a real card's callback does not. A's first burst's head stalls three times its declared
// render bound (held on the card's clock): that burst stops, the next is scheduled at the render
// A measured and goes whole, and A is back at its declaration after it. The timing is real, so
// only properties are checked.

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <thread>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "rx/rx_event.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"

namespace ultra::engine {

namespace {

constexpr double kPeak = 0.5;
constexpr RungCode kRung{5};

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

class Silent : public sim::CardClient {
   public:
    bool period(std::span<const float> /*heard*/, std::span<float> played) override {
        std::fill(played.begin(), played.end(), 0.0F);
        return false;
    }
};

StationSettings threaded(const char* callsign, const sim::StationConfig& config,
                         std::uint64_t seed) {
    Silent silent;
    const sim::VirtualCard probe(config.card, silent);
    StationSettings settings{};
    settings.callsign = wire::makeCallsign(callsign).value_or(wire::Callsign{});
    settings.threading = Threading::Threads;
    settings.peak = kPeak;
    settings.data_rung = kRung;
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

// A card's callback as a real one runs: the period, and no waiting for the station's threads.
class Card : public sim::CardClient {
   public:
    explicit Card(const StationSettings& settings) : core(settings) { core.start(); }
    bool period(std::span<const float> heard, std::span<float> played) override {
        return core.period(heard, played);
    }
    StationCore core;
};

// What the run showed, polled between air chunks: A's scheduled frame bound each time it moved,
// B's decoded members per descriptor heard, and whether the file went and arrived.
struct Watch {
    std::vector<SampleTime> bounds;
    std::vector<std::size_t> members;
    bool sent = false;
    bool received = false;

    void take(StationCore& a, StationCore& b) {
        if (a.streamedFrameBound() != bounds.back()) bounds.push_back(a.streamedFrameBound());
        std::array<StationEvent, 16> events{};
        while (const std::size_t n = a.poll(events))
            for (const StationEvent& event : std::span(events).first(n))
                sent = sent || event.kind == StationEventKind::FileSent;
        while (const std::size_t n = b.poll(events))
            for (const StationEvent& event : std::span(events).first(n))
                heard(event);
    }

    void heard(const StationEvent& event) {
        received = received || event.kind == StationEventKind::FileReceived;
        if (event.kind != StationEventKind::FrameHeard) return;
        if (event.frame_kind == rx::RxEventKind::DescriptorDecoded) members.push_back(0);
        if (event.frame_kind == rx::RxEventKind::FrameDecoded &&
            event.modulation == rungOfCode(kRung)->modulation && !members.empty())
            ++members.back();
    }
};

}  // namespace

ULTRA_TEST(aThreadedStallStopsOneBurstAndTheStationLearnsItInRealTime) {
    const std::array<sim::StationConfig, 2> configs{radio(), radio()};
    StationSettings sender = threaded("VE2ABC", configs[0], 1);
    const SampleTime declared = sender.frame_render_bound;
    sender.render_costs.stall = RenderStall{.burst = 0, .frame = 0, .cost = 3 * declared};
    Card a(sender);
    Card b(threaded("W1AW", configs[1], 2));
    const std::array<sim::PairConfig, 2> pairs{
        {{.from = 0, .to = 1, .snr_db = 20.0}, {.from = 1, .to = 0, .snr_db = 20.0}}};
    const std::array<sim::CardClient*, 2> clients{&a, &b};
    sim::Air air(configs, pairs, clients, 3);
    std::vector<std::uint8_t> file(3000);
    for (std::size_t i = 0; i < file.size(); ++i)
        file[i] = static_cast<std::uint8_t>(i * 7 + 3);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(wire::makeCallsign("W1AW").value_or(wire::Callsign{})));
    Watch watch{.bounds = {a.core.streamedFrameBound()}, .members = {}};
    const auto began = std::chrono::steady_clock::now();
    while (air.now() < SampleTime{150} * 48000 && !(watch.sent && watch.received)) {
        air.run(480);
        // The air at the wall clock's pace: the stations' threads get real time, no more.
        std::this_thread::sleep_until(began + std::chrono::microseconds(air.now() * 1000 / 48));
        watch.take(a.core, b.core);
    }
    CHECK(watch.sent && watch.received);
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == file);
    // The stall was measured and scheduled, then forgotten: the declaration, at least the stall,
    // and the declaration again.
    const std::vector<SampleTime>& bounds = watch.bounds;
    CHECK(bounds.size() >= 3 && bounds.front() == declared && bounds.back() == declared);
    CHECK(bounds.size() >= 2 && bounds[1] >= 3 * declared);
    // B heard no descriptor of the stopped burst; every burst it heard went whole.
    CHECK(!watch.members.empty());
    for (const std::size_t m : watch.members)
        CHECK(m == dataWindow(kRung));
    CHECK(a.core.underruns() == 0 && b.core.underruns() == 0);
    CHECK(a.core.droppedSamples() == 0 && b.core.droppedSamples() == 0);
}

}  // namespace ultra::engine
