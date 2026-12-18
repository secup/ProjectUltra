// A streamed burst in Threads, in real time (engine.md, Streaming a burst): two threaded stations
// over sim::Air, the air paced to the wall clock and the cards never waiting for their stations,
// as a real card's callback does not. A's first burst's head stalls three times its declared
// render bound (held on the card's clock): that burst stops, the next is scheduled at the render
// A measured and goes whole, and A is back at its declaration after it. The timing is real, so
// only properties are checked.
//
// Real time is a claim about the machine as well as the code: a station declares how fast its
// machine is (StationSettings::frame_render_bound, decode_bound), and these tests check the code
// keeps its deadlines on a machine within those declarations. So each first measures the machine
// (meetsItsDeclarations) and runs only where it holds. A debug or sanitizer build outside them
// (a frame rendering several times slower than the slowest supported station) says what it
// measured and skips, which ctest reports as not run; an optimized build outside them fails. The
// tests are isolated, with the processors their threads use reserved
// (tests/CMakeLists.txt), so no other job competes with them.

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <thread>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/ofdm_job.hpp"
#include "engine/station_core.hpp"
#include "rx/rx_event.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"
#include "tx/ofdm_render_cache.hpp"
#include "tx/tx_job.hpp"
#include "wire/reply_timing.hpp"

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
    settings.short_attempts = 0;  // isolate the streamed DATA turns after a full Connect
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
    std::vector<std::size_t> announced;  // each descriptor's: W, or a tail's (link.md, The tail)
    bool sent = false;
    bool received = false;
    // A's Connected, and its first DATA burst's first frame sample on the air (whole bursts only).
    SampleTime connected = -1;
    SampleTime first_burst = -1;
    // A's late keys, one per key-down: its frames' start less where it was scheduled.
    std::vector<SampleTime> late_keys;

    void take(StationCore& a, StationCore& b) {
        if (a.streamedFrameBound() != bounds.back()) bounds.push_back(a.streamedFrameBound());
        std::array<CallTrace, 64> records{};
        while (const std::size_t n = a.takeTraces(records))
            for (const CallTrace& record : std::span(records).first(n))
                if (record.kind == TraceKind::KeyedSpan)
                    late_keys.push_back(record.begin - record.scheduled);
        std::array<StationEvent, 16> events{};
        while (const std::size_t n = a.poll(events))
            for (const StationEvent& event : std::span(events).first(n))
                sending(event);
        while (const std::size_t n = b.poll(events))
            for (const StationEvent& event : std::span(events).first(n))
                heard(event);
    }

    void sending(const StationEvent& event) {
        sent = sent || event.kind == StationEventKind::FileSent;
        if (event.kind == StationEventKind::Connected && connected < 0) connected = event.at;
        if (event.kind == StationEventKind::FrameSent && event.data_frames > 0 && first_burst < 0)
            first_burst = event.at - dataBurstSamples(Band::Wide, kRung, event.data_frames);
    }

    void heard(const StationEvent& event) {
        received = received || event.kind == StationEventKind::FileReceived;
        if (event.kind != StationEventKind::FrameHeard) return;
        if (event.frame_kind == rx::RxEventKind::DescriptorDecoded) {
            members.push_back(0);
            announced.push_back(event.data_frames);
        }
        if (event.frame_kind == rx::RxEventKind::FrameDecoded &&
            event.modulation == rungOfCode(kRung)->modulation && !members.empty())
            ++members.back();
    }
};

// Whether this machine meets the declarations the stations make, measured: every frame of a data
// burst at kRung rendered as the pump renders it (OfdmJobFeed::next) within frame_render_bound, and
// the whole transfer with both stations Inline (all their work on one thread, no clock) in less
// wall time than its air, which a station that keeps up must do on average. Printed either way.
bool meetsItsDeclarations(const std::vector<std::uint8_t>& file) {
    const std::array<sim::StationConfig, 2> configs{radio(), radio()};
    StationSettings sender = threaded("VE2ABC", configs[0], 1);
    StationSettings receiver = threaded("W1AW", configs[1], 2);
    tx::OfdmRenderCache cache(kPeak);
    tx::OfdmJobFeed feed(ofdmJob(kRung, dataWindow(Band::Wide, kRung), 7), cache);
    std::chrono::duration<double> slowest{0.0};
    while (!feed.done()) {
        const auto began = std::chrono::steady_clock::now();
        (void)feed.next();
        slowest = std::max<std::chrono::duration<double>>(slowest,
                                                          std::chrono::steady_clock::now() - began);
    }
    sender.threading = Threading::Inline;
    receiver.threading = Threading::Inline;
    Card a(sender);
    Card b(receiver);
    const std::array<sim::PairConfig, 2> pairs{
        {{.from = 0, .to = 1, .snr_db = 20.0}, {.from = 1, .to = 0, .snr_db = 20.0}}};
    const std::array<sim::CardClient*, 2> clients{&a, &b};
    sim::Air air(configs, pairs, clients, 3);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(wire::makeCallsign("W1AW").value_or(wire::Callsign{})));
    Watch watch{
        .bounds = {a.core.streamedFrameBound()}, .members = {}, .announced = {}, .late_keys = {}};
    const auto began = std::chrono::steady_clock::now();
    while (air.now() < samplesFromSeconds(150.0) && !(watch.sent && watch.received)) {
        air.run(480);
        watch.take(a.core, b.core);
    }
    CHECK(watch.sent && watch.received);
    const std::chrono::duration<double> work = std::chrono::steady_clock::now() - began;
    const double bound = secondsFromSamples(sender.frame_render_bound);
    const double air_s = secondsFromSamples(air.now());
    const bool meets = slowest.count() <= bound && work.count() <= air_s;
    std::printf(
        "this machine: slowest frame render %.3f s (declared %.3f s), both stations' work "
        "%.1f s for %.1f s of air\n",
        slowest.count(), bound, work.count(), air_s);
    // The declarations are a Pi 5's: an optimized build outside them is a finding (the declaration
    // or the render cost is wrong), never a skip; only a debug or sanitizer build may be slower.
    CHECK(meets || !test::kMeasuringBuild);
    return meets;
}

// A run of A sending `file` to B in real time, A's renders stalled as `stall` says.
struct ThreadedRun {
    Watch watch;
    bool got = false;
    std::size_t underruns = 0;
    std::size_t dropped = 0;
};

ThreadedRun runThreaded(const std::vector<std::uint8_t>& file, std::optional<RenderStall> stall,
                        SampleTime& declared) {
    const std::array<sim::StationConfig, 2> configs{radio(), radio()};
    StationSettings sender = threaded("VE2ABC", configs[0], 1);
    declared = sender.frame_render_bound;
    sender.trace_capacity = 4096;
    sender.render_costs.stall = stall;
    if (stall && stall->cost == 0) sender.render_costs.stall->cost = 3 * declared;
    Card a(sender);
    Card b(threaded("W1AW", configs[1], 2));
    const std::array<sim::PairConfig, 2> pairs{
        {{.from = 0, .to = 1, .snr_db = 20.0}, {.from = 1, .to = 0, .snr_db = 20.0}}};
    const std::array<sim::CardClient*, 2> clients{&a, &b};
    sim::Air air(configs, pairs, clients, 3);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(wire::makeCallsign("W1AW").value_or(wire::Callsign{})));
    ThreadedRun run{.watch = {.bounds = {a.core.streamedFrameBound()},
                              .members = {},
                              .announced = {},
                              .late_keys = {}}};
    const auto began = std::chrono::steady_clock::now();
    while (air.now() < samplesFromSeconds(150.0) && !(run.watch.sent && run.watch.received)) {
        air.run(480);
        // The air at the wall clock's pace: the stations' threads get real time, no more.
        std::this_thread::sleep_until(began +
                                      std::chrono::duration<double>(secondsFromSamples(air.now())));
        run.watch.take(a.core, b.core);
    }
    std::vector<std::uint8_t> got;
    run.got = b.core.takeFile(got) && got == file;
    CHECK(!a.core.traceOverflowed());
    run.underruns = a.core.underruns() + b.core.underruns();
    run.dropped = a.core.droppedSamples() + b.core.droppedSamples();
    return run;
}

// Every key-down A sent reports where it was scheduled; one handed over late (the control thread
// behind the card) keys late, but never past the answer envelope.
void checkLateKeys(const Watch& watch) {
    CHECK(!watch.late_keys.empty());
    for (const SampleTime late : watch.late_keys)
        CHECK(late >= 0 && late <= wire::kMaxAnswerLateness);
}

std::vector<std::uint8_t> fileOfThreads();

// Measured once per run, for both tests; a test this build cannot run skips (ctest: not run).
bool machineMeetsItsDeclarations() {
    static const bool meets = meetsItsDeclarations(fileOfThreads());
    if (!meets) test::skip("this build is outside the stations' declared render and work bounds");
    return meets;
}

std::vector<std::uint8_t> fileOfThreads() {
    std::vector<std::uint8_t> file(3000);
    for (std::size_t i = 0; i < file.size(); ++i)
        file[i] = static_cast<std::uint8_t>(i * 7 + 3);
    return file;
}

}  // namespace

ULTRA_ISOLATED_TEST(aThreadedStallStopsOneBurstAndTheStationLearnsItInRealTime) {
    if (!machineMeetsItsDeclarations()) return;
    SampleTime declared = 0;
    const std::vector<std::uint8_t> file = fileOfThreads();
    const ThreadedRun run =
        runThreaded(file, RenderStall{.burst = 0, .frame = 0, .cost = 0}, declared);
    CHECK(run.watch.sent && run.watch.received && run.got);
    // The stall was measured and scheduled, then forgotten: the declaration, at least the stall,
    // and the declaration again.
    const std::vector<SampleTime>& bounds = run.watch.bounds;
    CHECK(bounds.size() >= 3 && bounds.front() == declared && bounds.back() == declared);
    CHECK(bounds.size() >= 2 && bounds[1] >= 3 * declared);
    // B heard no descriptor of the stopped burst; every burst it heard went whole.
    CHECK(!run.watch.members.empty() && run.watch.members == run.watch.announced);
    CHECK(run.underruns == 0 && run.dropped == 0);
    checkLateKeys(run.watch);
}

// A later member's render stalled 2 s on the card's clock, longer than the answer envelope
// (1.5 s) but inside the lead the earlier frames built: the burst is on the card before that render
// ends, so it starts on time and goes whole. Were it handed to Playout only once fully rendered,
// Playout would key it at once on arrival, past the envelope, and the transfer would still go: only
// the start shows it. The first burst answers the ConnectAck A had decided by Connected, so its
// not_before is no later and it must start within the envelope of it.
ULTRA_ISOLATED_TEST(aStalledLaterMemberLeavesTheBurstOnTime) {
    if (!machineMeetsItsDeclarations()) return;
    SampleTime declared = 0;
    const std::vector<std::uint8_t> file = fileOfThreads();
    const ThreadedRun run = runThreaded(
        file, RenderStall{.burst = 0, .frame = 4, .cost = SampleTime{2} * 48'000}, declared);
    CHECK(run.watch.sent && run.watch.received && run.got);
    CHECK(run.watch.connected >= 0 && run.watch.first_burst >= 0);
    CHECK(run.watch.first_burst <= run.watch.connected + wire::kMaxAnswerLateness);
    // The stall stopped nothing and moved nothing: one schedule, every burst whole.
    CHECK(run.watch.bounds.front() == declared);
    CHECK(!run.watch.members.empty() && run.watch.members == run.watch.announced);
    CHECK(run.underruns == 0 && run.dropped == 0);
    checkLateKeys(run.watch);
}

}  // namespace ultra::engine
