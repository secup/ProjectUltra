// StationCore in Threads, the real card's threading: the callback only moves samples and runs the
// playout, a receiver thread and a control thread do the rest. Two stations call over sim::Air;
// each callback waits until its station has caught up, so the run is the real threads and queues
// at a decode time of zero.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"

namespace ultra::engine {

// Test-only scheduling of a fresh station's real loops. Control runs normally. The receiver
// either stays off or waits for the first queued period before its simulated preemption.
struct ReceiverGate {
    static void startControl(StationCore& core) {
        auto& s = *core.impl_;
        s.control_thread = std::thread([&s] { s.controlLoop(); });
    }

    static void delayReceiver(StationCore& core, std::chrono::duration<double> delay) {
        auto& s = *core.impl_;
        s.receiver_thread = std::thread([&s, delay] {
            s.rx_wake.wait(0, std::memory_order_acquire);
            std::this_thread::sleep_for(delay);
            s.receiverLoop();
        });
    }
};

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
    settings.short_attempts = 0;  // the threaded full Connect exchange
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

// Report the very reading that times out. Another control step can change it immediately.
std::string waitForWorkers(const StationCore& core, std::chrono::steady_clock::duration budget) {
    const auto deadline = std::chrono::steady_clock::now() + budget;
    for (;;) {
        const WorkerProgress p = core.workerProgress();
        if (p.caughtUp()) return {};
        if (std::chrono::steady_clock::now() >= deadline)
            return "card=" + std::to_string(p.control_card) + "/" + std::to_string(p.card_now) +
                   " samples=" + std::to_string(p.control_through) + "/" +
                   std::to_string(p.heard_written) +
                   " commands=" + std::to_string(p.commands_done) + "/" +
                   std::to_string(p.commands_sent);
        std::this_thread::yield();
    }
}

// The simulated card waits for each period. Allow a whole unoptimized decode on a loaded runner.
bool waitCaughtUp(const StationCore& core) {
    const std::string stall = waitForWorkers(core, std::chrono::minutes(10));
    if (!stall.empty()) std::fprintf(stderr, "station stalled (done/target) %s\n", stall.c_str());
    return stall.empty();
}

// The card's callback: the period, then a wait until the station's threads have taken it all.
class Card : public sim::CardClient {
   public:
    explicit Card(const StationSettings& settings) : core(settings) { core.start(); }
    Card(const StationSettings& settings, std::chrono::duration<double> hold) : core(settings) {
        ReceiverGate::startControl(core);
        ReceiverGate::delayReceiver(core, hold);
    }
    bool period(std::span<const float> heard, std::span<float> played) override {
        const bool ptt = core.period(heard, played);
        stuck = stuck || !waitCaughtUp(core);
        return ptt;
    }
    StationCore core;
    bool stuck = false;
};

// One end's call as its events tell it: up now, how often it came up, and whether it failed.
struct End {
    bool up = false;
    int connects = 0;
    int calls = 0;  // Calling events
    bool failed = false;
    SampleTime last_sent = -1;  // the last FrameSent's end
    int files_sent = 0;
    int files_received = 0;
    int transfers_failed = 0;
    int acks_answered = 0;         // AckHeard events whose word answered the burst
    int frames_sent = 0;           // FrameSent events
    int frames_decoded = 0;        // FrameHeard events of a decoded frame
    SampleTime file_sent_at = -1;  // the FileSent's time
    SampleTime down_at = -1;       // the last Disconnected's time

    void take(StationCore& core) {
        std::array<StationEvent, 16> events{};
        while (const std::size_t n = core.poll(events)) {
            for (const StationEvent& event : std::span(events).first(n)) {
                connects += event.kind == StationEventKind::Connected ? 1 : 0;
                calls += event.kind == StationEventKind::Calling ? 1 : 0;
                up = event.kind == StationEventKind::Connected ||
                     (up && event.kind != StationEventKind::Disconnected);
                failed = failed || event.kind == StationEventKind::CallFailed;
                if (event.kind == StationEventKind::FrameSent) last_sent = event.at;
                frames_sent += event.kind == StationEventKind::FrameSent ? 1 : 0;
                frames_decoded += event.kind == StationEventKind::FrameHeard &&
                                          event.frame_kind == rx::RxEventKind::FrameDecoded
                                      ? 1
                                      : 0;
                files_sent += event.kind == StationEventKind::FileSent ? 1 : 0;
                if (event.kind == StationEventKind::FileSent) file_sent_at = event.at;
                if (event.kind == StationEventKind::Disconnected) down_at = event.at;
                files_received += event.kind == StationEventKind::FileReceived ? 1 : 0;
                transfers_failed += event.kind == StationEventKind::TransferFailed ? 1 : 0;
                acks_answered +=
                    event.kind == StationEventKind::AckHeard && event.ack_answered ? 1 : 0;
            }
        }
    }
};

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
    End end_a;
    End end_b;
    while (air.now() < samplesFromMs(30'000) && !(end_a.up && end_b.up) && !a.stuck && !b.stuck) {
        air.run(4800);
        end_a.take(a.core);
        end_b.take(b.core);
    }
    CHECK(!a.stuck && !b.stuck);
    CHECK(end_a.up && end_b.up && end_a.connects == 1 && end_b.connects == 1);
    CHECK(!end_a.failed && !end_b.failed);
    CHECK(a.core.droppedSamples() == 0 && b.core.droppedSamples() == 0);
    // The hang-up: settled only once its Disconnect has played out and the radio released.
    const SampleTime before = end_a.last_sent;
    CHECK(a.core.hangUp());
    CHECK(!a.core.settled());
    bool settled = false;
    while (air.now() < samplesFromMs(60'000) && !settled && !a.stuck) {
        air.run(480);
        end_a.take(a.core);
        settled = a.core.settled();
    }
    CHECK(settled && end_a.last_sent > before);
    CHECK(a.core.now() >= end_a.last_sent + 2400);  // the release: command latency after it
    a.core.stop();
    a.core.stop();  // twice is harmless; b stops in its destructor
}

}  // namespace ultra::engine

namespace ultra::engine {

ULTRA_TEST(aStationToldToRefuseCallsStaysSilentUntilToldToTakeThem) {
    const std::array<sim::StationConfig, 2> configs{radio(), radio()};
    Card a(threaded("VE2ABC", configs[0], 1));
    Card b(threaded("W1AW", configs[1], 2));
    const std::array<sim::PairConfig, 2> pairs{
        {{.from = 0, .to = 1, .snr_db = 10.0}, {.from = 1, .to = 0, .snr_db = 10.0}}};
    const std::array<sim::CardClient*, 2> clients{&a, &b};
    sim::Air air(configs, pairs, clients, 3);
    CHECK(b.core.takeCalls(false));
    CHECK(a.core.call(wire::makeCallsign("W1AW").value_or(wire::Callsign{})));
    End end_a;
    End end_b;
    bool b_keyed = false;
    // B stays silent through A's first Connect and its whole answer window: 25 s of air. A's
    // retry waits a random back-off slot past that window (here it ends at ~49 s), so it is the
    // Connect answered below, once B takes calls.
    while (air.now() < samplesFromMs(25'000)) {
        air.run(4800);
        end_a.take(a.core);
        end_b.take(b.core);
        b_keyed = b_keyed || b.core.transmitting();
    }
    CHECK(end_a.frames_sent == 1 && end_a.calls == 1);  // the first Connect, unanswered
    CHECK(!b_keyed && end_b.connects == 0 && !end_a.up);
    CHECK(b.core.takeCalls(true));  // A's retry is answered
    while (air.now() < samplesFromMs(150'000) && !(end_a.up && end_b.up) && !end_a.failed) {
        air.run(4800);
        end_a.take(a.core);
        end_b.take(b.core);
    }
    CHECK(end_a.up && end_b.up);
    CHECK(!a.stuck && !b.stuck);
}

ULTRA_TEST(aThreadedStationRestartsAndCatchesUp) {
    const sim::StationConfig config = radio();
    StationCore core(threaded("VE2ABC", config, 1));
    std::array<float, 480> heard{};
    std::array<float, 480> played{};
    core.start();
    (void)core.period(heard, played);
    CHECK(waitCaughtUp(core));
    core.stop();
    core.start();  // stop() woke the workers; that leaves nothing behind to wait for
    (void)core.period(heard, played);
    CHECK(waitCaughtUp(core));
    CHECK(core.droppedSamples() == 0);
}

ULTRA_TEST(aReceiverTenSecondsBehindIsAFaultNotAGap) {
    // The workers have not started: the 10 s ring fills, then every later sample is dropped and
    // counted - none goes in after a gap. Once running, the station still catches up.
    const sim::StationConfig config = radio();
    StationCore core(threaded("VE2ABC", config, 1));
    std::array<float, 480> heard{};
    std::array<float, 480> played{};
    for (int p = 0; p < 1002; ++p)
        (void)core.period(heard, played);
    CHECK(core.droppedSamples() == std::uint64_t{2} * 480);
    core.start();
    CHECK(waitCaughtUp(core));
    (void)core.period(heard, played);  // still dropped: the fault stands
    CHECK(core.droppedSamples() == std::uint64_t{3} * 480);
    CHECK(waitCaughtUp(core));
}

ULTRA_TEST(aHeldReceiverReportsTheUnprocessedSamples) {
    const sim::StationConfig config = radio();
    StationCore core(threaded("VE2ABC", config, 1));
    ReceiverGate::startControl(core);
    CHECK(core.takeCalls(false));
    std::array<float, 480> heard{};
    std::array<float, 480> played{};
    (void)core.period(heard, played);
    // Wait for control independently so the receiver alone is behind, even on a loaded runner.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::minutes(10);
    while (core.workerProgress().control_card != core.now() &&
           std::chrono::steady_clock::now() < deadline)
        std::this_thread::yield();
    CHECK(!core.caughtUp());
    CHECK(waitForWorkers(core, std::chrono::milliseconds(10)) ==
          "card=480/480 samples=0/480 commands=1/1");
}

ULTRA_TEST(aFileCrossesBetweenThreadedStations) {
    // M3 in Threads (Codex on 90b2681a: the Inline transfer proves nothing of the threads): the
    // receiver thread applies the data expectation and every ACK window from control's request
    // queue, and hands DATA and ACK events back; the file arrives whole and the call ends.
    const std::array<sim::StationConfig, 2> configs{radio(), radio()};
    Card a(threaded("VE2ABC", configs[0], 1));
    // B's first period waits for a receiver held for two card periods. Simulated time stands still.
    const auto period = static_cast<SampleTime>(configs[1].card.period_samples);
    Card b(threaded("W1AW", configs[1], 2),
           std::chrono::duration<double>(secondsFromSamples(2 * period)));
    const std::array<sim::PairConfig, 2> pairs{
        {{.from = 0, .to = 1, .snr_db = 10.0}, {.from = 1, .to = 0, .snr_db = 10.0}}};
    const std::array<sim::CardClient*, 2> clients{&a, &b};
    sim::Air air(configs, pairs, clients, 3);
    // Debug and sanitizer builds: 120 bytes, still several frames (asserted below) and an
    // answered ACK.
    std::vector<std::uint8_t> file(test::kMeasuringBuild ? 300 : 120);
    for (std::size_t i = 0; i < file.size(); ++i)
        file[i] = static_cast<std::uint8_t>(i * 7 + 3);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(wire::makeCallsign("W1AW").value_or(wire::Callsign{})));
    End end_a;
    End end_b;
    const auto over = [&] {
        return end_a.files_sent == 1 && end_b.connects == 1 && !end_b.up && a.core.settled() &&
               b.core.settled();
    };
    while (air.now() < samplesFromMs(300'000) && !over() && !a.stuck && !b.stuck) {
        air.run(4800);
        end_a.take(a.core);
        end_b.take(b.core);
    }
    CHECK(!a.stuck && !b.stuck);
    CHECK(over());
    CHECK(end_b.files_received == 1 && end_a.transfers_failed == 0 && end_b.transfers_failed == 0);
    CHECK(end_a.acks_answered >= 1);
    // B decoded the Connect, the Disconnect and at least two of the file's frames.
    CHECK(end_b.frames_decoded >= 4);
    // B's call ended on A's Disconnect, not its own link-lost timer (Codex on 17eab98a): within
    // seconds of the FileSent (the cards run one clock), far inside the 180 s of silence.
    CHECK(end_b.down_at > end_a.file_sent_at &&
          end_b.down_at < end_a.file_sent_at + samplesFromMs(20'000));
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
    CHECK(a.core.droppedSamples() == 0 && b.core.droppedSamples() == 0);
}

ULTRA_TEST(aThreadedClosingReceiverWithARedialQueuedIsNotSettled) {
    // Codex on b691c307, in Threads (station_live's shutdown reads settled() there): B hangs up
    // its connected call and calls another station; the Connect waits behind the held Disconnect,
    // so B is not settled, though its playout is quiet, until it cancels that call.
    const std::array<sim::StationConfig, 2> configs{radio(), radio()};
    Card a(threaded("VE2ABC", configs[0], 1));
    Card b(threaded("W1AW", configs[1], 2));
    const std::array<sim::PairConfig, 2> pairs{
        {{.from = 0, .to = 1, .snr_db = 10.0}, {.from = 1, .to = 0, .snr_db = 10.0}}};
    const std::array<sim::CardClient*, 2> clients{&a, &b};
    sim::Air air(configs, pairs, clients, 3);
    CHECK(a.core.call(wire::makeCallsign("W1AW").value_or(wire::Callsign{})));
    End end_a;
    End end_b;
    while (air.now() < samplesFromMs(30'000) && !(end_a.up && end_b.up) && !a.stuck && !b.stuck) {
        air.run(4800);
        end_a.take(a.core);
        end_b.take(b.core);
    }
    CHECK(end_a.up && end_b.up);
    CHECK(b.core.hangUp());
    CHECK(b.core.call(wire::makeCallsign("K1ABC").value_or(wire::Callsign{})));
    while (air.now() < samplesFromMs(40'000) && end_b.calls == 0 && !b.stuck) {
        air.run(480);
        end_b.take(b.core);
    }
    air.run(samplesFromMs(1000));  // a second more: control took both commands, the radio released
    end_b.take(b.core);
    CHECK(end_b.calls == 1 && !b.core.transmitting() && !b.core.settled());
    CHECK(b.core.hangUp());
    bool settled = false;
    while (air.now() < samplesFromMs(60'000) && !settled && !b.stuck) {
        air.run(480);
        settled = b.core.settled();
    }
    CHECK(settled && !b.stuck);
}

}  // namespace ultra::engine
