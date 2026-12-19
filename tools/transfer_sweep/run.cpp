#include "transfer_sweep/run.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "audio/playout.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/splitmix64.hpp"
#include "engine/station_core.hpp"
#include "phy/robust_family.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"
#include "transfer_sweep/write_timeline.hpp"
#include "wire/station.hpp"

namespace ultra::sweep {

namespace {

constexpr SampleTime kChunk = 4800;  // the air runs this long between looks at the events
// The call trace's room between looks: a chunk's records are a burst's members at most, so a lost
// record, which would leave the trace a different call's, is a fault.
constexpr std::size_t kTraceCapacity = 4096;

// One end's view of the transfer, from its events, on its own card's clock.
struct End {
    SampleTime connected_at = -1;
    SampleTime disconnected_at = -1;
    SampleTime received_at = -1;
    SampleTime sent_at = -1;
    SampleTime failed_at = -1;
    SampleTime last_decoded_at = -1;
    bool failed = false;
    bool call_failed = false;
    engine::TransferEnd why = engine::TransferEnd::None;  // the first TransferFailed's
    int keydowns = 0;
    std::array<FrameCount, phy::kRobustModulations.size()> frames{};  // a row per robust modem
    // The sender's ACK windows (AckHeard): every one, those with a word decoded, those answered.
    int ack_windows = 0;
    int ack_decoded = 0;
    int ack_answered = 0;
    int ack_late = 0;  // nothing decoded in a window set too late to search (start 0): a fault
    SampleTime last_answered_at = -1;
    int keydowns_since_answered = 0;
    std::vector<SampleTime> unanswered;        // decoded words that answered nothing: their starts
    std::vector<engine::StationEvent> events;  // every one, in poll order (the study's calls)
    std::vector<engine::CallTrace> traces;     // the station's call trace, in order

    void take(engine::StationCore& core, char station, std::vector<Record>* log) {
        std::array<engine::StationEvent, 16> polled{};
        while (const std::size_t n = core.poll(polled)) {
            for (const engine::StationEvent& event : std::span(polled).first(n)) {
                // Both the trace and the study omit the receiver's internal work.
                if (event.kind == engine::StationEventKind::DecodeWork) continue;
                if (log != nullptr) log->push_back(observe(event, station));
                file(event);
                events.push_back(event);
            }
        }
        std::array<engine::CallTrace, 64> records{};
        while (const std::size_t n = core.takeTraces(records)) {
            const auto batch = std::span(records).first(n);
            traces.insert(traces.end(), batch.begin(), batch.end());
        }
        if (core.traceOverflowed()) throw std::runtime_error("call trace overflowed");
    }

    void file(const engine::StationEvent& event) {
        using Kind = engine::StationEventKind;
        switch (event.kind) {
            case Kind::Connected:
                disconnected_at = -1;  // a renewed Connect can end an earlier exchange
                if (connected_at < 0) connected_at = event.at;
                break;
            case Kind::Disconnected:
                disconnected_at = event.at;
                break;
            case Kind::FileReceived:
                received_at = event.at;
                break;
            case Kind::FileSent:
                sent_at = event.at;
                break;
            case Kind::CallFailed:
                call_failed = true;
                [[fallthrough]];
            case Kind::TransferFailed:
                if (!failed) why = event.transfer_end;
                failed = true;
                failed_at = event.at;
                break;
            case Kind::FrameSent:
                ++keydowns;
                ++keydowns_since_answered;
                break;
            case Kind::AckHeard:
                ack(event);
                break;
            case Kind::FrameHeard:
                count(event);
                break;
            default:
                break;
        }
    }

    void count(const engine::StationEvent& event) {
        const bool decoded_frame = event.frame_kind == rx::RxEventKind::FrameDecoded;
        if (decoded_frame) last_decoded_at = event.at;
        const std::optional<std::size_t> row = phy::robustModemRow(event.modulation);
        if (!row) return;  // an OFDM frame
        ++frames.at(*row).found;
        if (decoded_frame) ++frames.at(*row).decoded;
    }

    void ack(const engine::StationEvent& event) {
        ++ack_windows;
        const bool decoded_word = event.frame_kind == rx::RxEventKind::FrameDecoded;
        ack_decoded += decoded_word ? 1 : 0;
        if (event.ack_answered) {
            ++ack_answered;
            last_answered_at = event.at;
            keydowns_since_answered = 0;
        } else if (decoded_word) {
            unanswered.push_back(event.evidence.start);
        } else if (event.evidence.start == 0) {
            ++ack_late;
        }
    }

    bool done() const { return failed || received_at >= 0 || sent_at >= 0; }
    // Not in a call: it hung up, or never connected.
    bool idle() const { return connected_at < 0 || disconnected_at >= 0; }
};

// An answerer that never accepted DATA can disconnect without TransferFailed.
// It cannot tell a lost file transfer from a call with no file (engine's linkLost).
bool finished(const End& sender, const End& peer) {
    return sender.done() && (sender.call_failed || peer.done() || peer.disconnected_at >= 0);
}

// The run's result from each end's events, each on its own card's clock (`ppm`: the sender's, the
// receiver's).
TransferResult resultOf(const End& sender, const End& receiver, const std::array<double, 2>& ppm,
                        bool file_matches) {
    TransferResult result;
    result.file_matches = file_matches;
    result.sender_sent = sender.sent_at >= 0;
    result.receiver_received = receiver.received_at >= 0;
    result.sender_failed = sender.failed;
    result.sender_call_failed = sender.call_failed;
    result.receiver_failed = receiver.failed;
    result.sender_end = sender.why;
    result.receiver_end = receiver.why;
    result.delivered = result.sender_sent && result.receiver_received && result.file_matches &&
                       !result.sender_failed && !result.receiver_failed;
    const double sender_ppm = ppm[0];
    const double receiver_ppm = ppm[1];
    result.connected_s =
        sender.connected_at < 0 ? 0.0 : airSeconds(sender.connected_at, sender_ppm);
    result.received_s =
        receiver.received_at < 0 ? 0.0 : airSeconds(receiver.received_at, receiver_ppm);
    result.sent_s = sender.sent_at < 0 ? 0.0 : airSeconds(sender.sent_at, sender_ppm);
    const auto seconds = [](SampleTime at, double card_ppm) {
        return at < 0 ? -1.0 : airSeconds(at, card_ppm);
    };
    result.sender_failed_s = seconds(sender.failed_at, sender_ppm);
    result.receiver_failed_s = seconds(receiver.failed_at, receiver_ppm);
    result.sender_last_decoded_s = seconds(sender.last_decoded_at, sender_ppm);
    result.receiver_last_decoded_s = seconds(receiver.last_decoded_at, receiver_ppm);
    result.sender_last_answered_s = seconds(sender.last_answered_at, sender_ppm);
    result.sender_ack_windows = sender.ack_windows;
    result.sender_ack_decoded = sender.ack_decoded;
    result.sender_ack_answered = sender.ack_answered;
    result.sender_ack_late = sender.ack_late;
    result.sender_keydowns_since_answered = sender.keydowns_since_answered;
    for (const SampleTime start : sender.unanswered)
        result.sender_unanswered_s.push_back(airSeconds(start, sender_ppm));
    result.sender_keydowns = sender.keydowns;
    result.receiver_keydowns = receiver.keydowns;
    result.receiver_frames = receiver.frames;
    return result;
}

// The call's span on the air: the later verdict, or the full timeout for an absent one (never the
// padding to the next look at the events). A receiver that never accepted DATA ends at its
// disconnect, on its own card's clock (`receiver_ppm`).
double elapsedS(const TransferResult& result, const End& sender, const End& receiver,
                double receiver_ppm, SampleTime limit) {
    if (!finished(sender, receiver)) return airSeconds(limit, 0.0);
    const double disconnected = !sender.call_failed && !receiver.done()
                                    ? airSeconds(receiver.disconnected_at, receiver_ppm)
                                    : 0.0;
    return std::max({result.sent_s, result.received_s, result.sender_failed_s,
                     result.receiver_failed_s, disconnected});
}

}  // namespace

std::vector<std::uint8_t> callFile(std::size_t bytes, std::uint64_t seed, std::size_t call) {
    std::uint64_t state = 0xF11E ^ seed;
    if (call > 0) {
        std::uint64_t tag = (std::uint64_t{0xCA11} << 48) ^ call;
        state ^= splitmix64Next(tag);  // The call's own stream (seed separation in run.hpp).
    }
    std::vector<std::uint8_t> file(bytes);
    for (std::uint8_t& byte : file)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56);
    return file;
}

double goodputBps(const TransferResult& result, std::size_t file_bytes) {
    const double span = result.sent_s - result.connected_s;
    if (!result.delivered || !(span > 0.0)) return 0.0;
    return 8.0 * static_cast<double>(file_bytes) / span;
}

std::vector<sim::StationConfig> configsOf(const TransferCell& cell, std::size_t stations) {
    std::vector<sim::StationConfig> configs;
    configs.reserve(stations);
    for (std::size_t i = 0; i < stations; ++i)
        configs.push_back(stationConfig(cell.radios, sideOf(i) == 0 ? -1.0 : 1.0));
    return configs;
}

sim::Air airOf(const TransferCell& cell, std::span<sim::CardClient* const> clients,
               std::uint64_t seed) {
    std::vector<sim::PairConfig> pairs;
    pairs.reserve(clients.size() * clients.size());
    for (std::size_t from = 0; from < clients.size(); ++from) {
        const PathSetting& path = cell.paths.at(sideOf(from));
        for (std::size_t to = 0; to < clients.size(); ++to)
            if (to != from)
                pairs.push_back({.from = from,
                                 .to = to,
                                 .snr_db = path.snr_db,
                                 .fading = cell.fading,
                                 .level = path.level});
    }
    return {configsOf(cell, clients.size()), pairs, clients, seed};
}

namespace {

bool callsIn(const Scene& scene, std::size_t station) {
    return std::ranges::any_of(scene.calls,
                               [station](const SceneCall& call) { return call.caller == station; });
}

// Every call has its verdicts and the stations are idle, or kIdleWithinS has passed since.
struct Settling {
    SampleTime verdicts_at = -1;

    bool over(const Scene& scene, std::span<const End> ends, SampleTime now) {
        const bool verdicts = std::ranges::all_of(scene.calls, [&ends](const SceneCall& call) {
            return finished(ends[call.caller], ends[call.callee]);
        });
        if (!verdicts) return false;
        if (verdicts_at < 0) verdicts_at = now;
        return std::ranges::all_of(ends, &End::idle) ||
               now - verdicts_at >= samplesOf(kIdleWithinS);
    }
};

// A scene's stations: their settings, and each as the air's card client.
struct SceneStations {
    std::vector<engine::StationSettings> settings;
    std::vector<std::unique_ptr<Station>> stations;
    std::vector<sim::CardClient*> clients;
};

SceneStations stationsOf(const TransferCell& cell, const Scene& scene,
                         std::span<const sim::StationConfig> configs, std::uint64_t seed) {
    SceneStations made;
    for (std::size_t i = 0; i < scene.callsigns.size(); ++i) {
        engine::StationSettings settings =
            stationSettings(scene.callsigns[i], configs[i], seed + i * 0x5EED);
        settings.data_rung = cell.first_rung;
        settings.ofdm_rate = cell.ofdm_rate;
        settings.receiver_commands = cell.receiver_commands;
        if (i == scene.calls.front().callee) settings.scripted_ofdm_wishes = cell.wishes;
        settings.short_attempts = cell.short_attempts.at(callsIn(scene, i) ? 0 : 1);
        settings.ofdm_window_cap = cell.ofdm_window_cap;
        settings.trace_capacity = kTraceCapacity;
        made.settings.push_back(settings);
        made.stations.push_back(std::make_unique<Station>(settings));
        made.clients.push_back(made.stations.back().get());
    }
    return made;
}

// Each station's run for the study's scoring: its events and every file it took.
std::vector<StationRun> stationRuns(SceneStations& scene, std::vector<End>& ends,
                                    std::span<const sim::StationConfig> configs) {
    std::vector<StationRun> runs(ends.size());
    for (std::size_t i = 0; i < runs.size(); ++i) {
        runs[i] = {.hash = wire::hashCallsign(scene.settings[i].callsign),
                   .short_attempts = scene.settings[i].short_attempts,
                   .clock_ppm = configs[i].card.clock_ppm,
                   .played_s = secondsFromSamples(scene.stations[i]->played_samples),
                   .input_latency = stationKeying(configs[i].keying, configs[i].card).input_latency,
                   .events = std::move(ends[i].events)};
        for (std::vector<std::uint8_t> taken; scene.stations[i]->core.takeFile(taken);)
            runs[i].taken.push_back(taken);
    }
    return runs;
}

std::vector<std::vector<std::uint8_t>> queueFiles(const Scene& scene, SceneStations& on_air,
                                                  std::size_t bytes, std::uint64_t seed,
                                                  FileSource& source) {
    std::vector<std::vector<std::uint8_t>> files;
    for (std::size_t k = 0; k < scene.calls.size(); ++k) {
        const SceneCall& call = scene.calls[k];
        const auto& file = files.emplace_back(source(bytes, seed, k));
        auto& caller = on_air.stations[call.caller]->core;
        if (file.size() != bytes || !caller.sendFile(file) ||
            !caller.call(on_air.settings[call.callee].callsign))
            throw std::runtime_error("station refused file or call");
    }
    return files;
}

AuditRadios auditRadios(const SceneStations& on_air, std::span<const sim::StationConfig> configs,
                        const sim::Air& air, std::size_t sender, std::size_t receiver) {
    const auto radio = [&](std::size_t i) {
        const auto period = static_cast<SampleTime>(configs[i].card.period_samples);
        const auto bound = audio::deafAfterBound(on_air.settings[i].keying, period);
        return RadioLog{air.spans(i), session::announcedDeafAfter(bound)};
    };
    return {radio(sender), radio(receiver), radioDelay(air, sender, receiver)};
}

}  // namespace

TransferResult runTransfer(const TransferCell& cell, std::uint64_t seed, std::vector<Record>* log,
                           RunAudit* audit, FileSource& source) {
    assert(cell.sender < 2);
    const Scene scene = sceneOf(cell.contention, cell.sender);
    const std::vector<sim::StationConfig> configs = configsOf(cell, scene.callsigns.size());
    SceneStations on_air = stationsOf(cell, scene, configs, seed);
    sim::Air air = airOf(cell, on_air.clients, seed);
    const auto files = queueFiles(scene, on_air, cell.file_bytes, seed, source);
    std::vector<End> ends(scene.callsigns.size());
    const SampleTime limit = samplesOf(cell.timeout_s);
    Settling settling;
    while (air.now() < limit && !settling.over(scene, ends, air.now())) {
        air.run(std::min(kChunk, limit - air.now()));  // never past the timeout
        for (std::size_t i = 0; i < ends.size(); ++i)
            ends[i].take(on_air.stations[i]->core, kSceneNames.at(i), log);
    }
    const std::size_t sender = scene.calls.front().caller;
    const std::size_t receiver = scene.calls.front().callee;
    const std::array<double, 2> ppm{configs[sender].card.clock_ppm,
                                    configs[receiver].card.clock_ppm};
    const std::vector<StationRun> runs = stationRuns(on_air, ends, configs);  // takes the files
    const bool matches = std::ranges::any_of(
        runs[receiver].taken, [&files](const auto& taken) { return taken == files.front(); });
    auto result = resultOf(ends[sender], ends[receiver], ppm, matches);
    result.start = callStart(cell.first_rung, runs[sender].events);
    result.receiver_trace = std::move(ends[receiver].traces);
    result.elapsed_s = elapsedS(result, ends[sender], ends[receiver], ppm[1], limit);
    for (std::size_t k = 0; k < scene.calls.size(); ++k)
        result.calls.push_back(studyCall(runs, scene.calls[k], files[k]));
    if (audit) {
        const auto& setup = result.calls.front();
        const auto mode =
            auditedSetup(setup, ends[sender].connected_at >= 0, result.receiver_received);
        audit->stream = encodedLayout(files.front(), mode);
        audit->sent_path = checkedPath(ends[sender].traces, runs[sender].events);
        const AuditCall call{{ends[sender].traces, ppm[0]},
                             {result.receiver_trace, ppm[1]},
                             audit->stream,
                             result.elapsed_s,
                             setup.identified_at};
        if (result.delivered && !completeDelivery(call))
            throw std::runtime_error("delivery does not cover the selected stream");
        const auto radios = auditRadios(on_air, configs, air, sender, receiver);
        const auto evidence = auditEvidence(call, radios, audit->limits, result.delivered);
        audit->result = auditResult(call, evidence);
        if (audit->timeline && !writeTimeline(*audit->timeline, call, evidence, sender))
            throw std::runtime_error("incomplete air timeline");
    }
    return result;
}

}  // namespace ultra::sweep
