#include "monitor/listened_air.hpp"

#include <algorithm>
#include <array>
#include <memory>
#include <span>
#include <utility>

#include "base/splitmix64.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "monitor/ear.hpp"
#include "rx/data_shape.hpp"
#include "sim/air.hpp"
#include "sweep_common/stations.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::monitor::test_air {

namespace {

constexpr std::array kCallsigns{"VE2ABC", "W1AW", "K1XYZ", "G0ABC"};
// Every radio's dial and sound card is its own; the listener's card runs 100 ppm off the first
// station's and 20 ppm off the second's.
constexpr std::array kDialHz{3.7, -3.6, 11.0, -8.0};
constexpr std::array kClockPpm{40.0, -40.0, 15.0, -5.0};
constexpr double kListenerDialHz = -21.0;
constexpr double kListenerClockPpm = -60.0;

class Listener : public sim::CardClient {
   public:
    bool period(std::span<const float> heard, std::span<float> played) override {
        all.insert(all.end(), heard.begin(), heard.end());
        std::ranges::fill(played, 0.0F);
        return false;
    }
    std::vector<float> all;
};

sim::StationConfig radio(double dial_hz, double clock_ppm) {
    sim::StationConfig config = sweep::stationConfig({}, 1.0);
    config.dial_error_hz = dial_hz;
    config.card.clock_ppm = clock_ppm;
    return config;
}

std::vector<std::uint8_t> fileOf(std::size_t bytes, std::uint64_t seed) {
    std::vector<std::uint8_t> file(bytes);
    for (std::uint8_t& byte : file)
        byte = static_cast<std::uint8_t>(splitmix64Next(seed) >> 56);
    return file;
}

struct Stations {
    std::vector<sim::StationConfig> configs;
    std::vector<std::unique_ptr<sweep::Station>> all;
    Listener listener;
    std::unique_ptr<sim::Air> air;
};

void build(const Scene& scene, std::size_t count, Stations& out) {
    for (std::size_t i = 0; i < count; ++i) {
        out.configs.push_back(radio(kDialHz[i], kClockPpm[i]));
        engine::StationSettings settings =
            sweep::stationSettings(kCallsigns[i], out.configs[i], scene.seed + i);
        settings.short_attempts = scene.short_attempts;
        settings.band = scene.band;
        if (scene.rung) settings.data_rung = *scene.rung;
        out.all.push_back(std::make_unique<sweep::Station>(settings));
    }
    out.configs.push_back(radio(kListenerDialHz, kListenerClockPpm));
    std::vector<sim::PairConfig> pairs;
    std::vector<sim::CardClient*> clients;
    for (std::size_t from = 0; from < count; ++from) {
        clients.push_back(out.all[from].get());
        for (std::size_t to = 0; to <= count; ++to)
            if (to != from)
                pairs.push_back({.from = from,
                                 .to = to,
                                 .snr_db = to == count ? scene.listener_snr_db : scene.snr_db,
                                 .fading = scene.fading});
    }
    clients.push_back(&out.listener);
    out.air = std::make_unique<sim::Air>(out.configs, pairs, clients, scene.seed);
}

// The callers' events of the `started` dials: each one's call as it connects, delivers and ends. An
// event is the caller's latest dial's. Returns how many calls ended.
std::size_t poll(const Scene& scene, std::size_t started, Stations& stations, Air& air) {
    std::size_t over = 0;
    std::array<engine::StationEvent, 64> events;
    for (std::size_t i = 0; i < stations.all.size(); ++i) {
        std::optional<std::size_t> latest;
        for (std::size_t d = 0; d < started; ++d)
            if (scene.dials[d].from == i) latest = d;
        const std::size_t count = stations.all[i]->core.poll(events);
        for (const engine::StationEvent& event : std::span(events).first(count)) {
            using Kind = engine::StationEventKind;
            if (event.kind == Kind::FileSent)
                for (SentCall& call : air.calls)
                    call.answered |= call.id.caller == event.peer && !call.answer.empty() &&
                                     call.id.callee == wire::hashCallsign(callsignOf(i));
            if (!latest || event.peer != air.calls[*latest].id.callee) continue;
            SentCall& call = air.calls[*latest];
            if (event.kind == Kind::Connected) call.id.seq = event.seq;
            if (event.kind == Kind::FileSent) ++call.files_sent;
            over += event.kind == Kind::Disconnected || event.kind == Kind::CallFailed;
        }
    }
    return over;
}

// Queues what a dial sends, both ways, and calls.
void start(const Dial& dial, const SentCall& call, Stations& stations) {
    engine::StationCore& caller = stations.all[dial.from]->core;
    for (const std::vector<std::uint8_t>& file : call.files)
        caller.queueItem(callsignOf(dial.to), {}, file);
    if (!call.answer.empty())
        stations.all[dial.to]->core.queueItem(callsignOf(dial.from), {}, call.answer);
    caller.call(callsignOf(dial.to), 1, !call.answer.empty());
}

// The caller of a call kept open ends it once both sent what they had.
void hangUpDone(const Scene& scene, Stations& stations, Air& air) {
    for (std::size_t d = 0; d < scene.dials.size(); ++d) {
        SentCall& call = air.calls[d];
        if (call.answer.empty() || call.hung_up || !call.delivered()) continue;
        call.hung_up = stations.all[scene.dials[d].from]->core.hangUp();
    }
}

}  // namespace

wire::Callsign callsignOf(std::size_t index) {
    return wire::makeCallsign(kCallsigns.at(index)).value_or(wire::Callsign{});
}

Air play(const Scene& scene) {
    Air out;
    std::size_t count = 0;
    for (std::size_t d = 0; d < scene.dials.size(); ++d) {
        const Dial& dial = scene.dials[d];
        count = std::max({count, dial.from + 1, dial.to + 1});
        out.calls.push_back({.id = {wire::hashCallsign(callsignOf(dial.from)),
                                    wire::hashCallsign(callsignOf(dial.to)), 0},
                             .files = {},
                             .answer = fileOf(dial.answer_bytes, scene.seed + 50 * (d + 1))});
        for (std::size_t i = 0; i < dial.items && dial.bytes > 0; ++i)
            out.calls.back().files.push_back(fileOf(dial.bytes, scene.seed + 100 * (d + 1) + i));
    }
    Stations stations;
    build(scene, count, stations);
    constexpr double kStepS = 0.1;
    constexpr int kTailSteps = 100;  // the last key-down's end, and the receivers' decision on it
    std::size_t next = 0;
    std::size_t over = 0;
    int tail = 0;
    for (int step = 0; step * kStepS < scene.max_s && tail < kTailSteps; ++step) {
        while (next < scene.dials.size() && step * kStepS >= scene.dials[next].at_s) {
            start(scene.dials[next], out.calls[next], stations);
            ++next;
        }
        stations.air->run(sweep::samplesOf(kStepS));
        over += poll(scene, next, stations, out);
        hangUpDone(scene, stations, out);
        if (over >= scene.dials.size()) ++tail;
    }
    out.heard = std::move(stations.listener.all);
    return out;
}

std::set<Frame> readWithKeys(const Air& air, Band band) {
    KeyRing keys;
    for (const SentCall& call : air.calls)
        for (std::size_t i = 0; i < kCallsigns.size(); ++i)
            if (wire::hashCallsign(callsignOf(i)) == call.id.callee)
                keys.learn({.seq = call.id.seq,
                            .from = call.id.callee,
                            .to = call.id.caller,
                            .body = wire::ConnectAck{.answerer = callsignOf(i),
                                                     .rung = kNoRung,
                                                     .codewords = 0,
                                                     .selection_snr_db = 0.0F,
                                                     .channel = {},
                                                     .deaf_after_ms = 0}},
                           0);
    Ear ear(band, keys);
    std::set<Frame> read;
    std::vector<rx::RxEvent> frames;
    std::vector<rx::AckEvent> acks;
    const auto take = [&] {
        for (const rx::RxEvent& event : frames) {
            if (event.kind != rx::RxEventKind::FrameDecoded) continue;
            const std::optional<PathKey> key = keys.ofData(wire::keyOfBlock(event.info));
            if (!key) continue;
            ear.noteSender(key->from(), event.evidence.start);
            keys.prove(*key);
            std::vector<std::uint8_t> content(wire::contentBytes(event.info.size()));
            wire::openInfoBlock(event.info, content);
            if (const auto frame = wire::parseData(content))
                read.emplace(key->call.seq, key->turn, frame->header.seq, frame->header.offset,
                             frame->payload.size());
        }
        frames.clear();
    };
    const std::span<const float> audio(air.heard);
    constexpr auto kStep = static_cast<std::size_t>(rx::RobustReceiver::kStepSamples);
    for (std::size_t at = 0; at < audio.size(); at += kStep) {
        ear.push(audio.subspan(at, std::min(kStep, audio.size() - at)), frames, acks);
        take();
    }
    const std::vector<float> quiet(kStep);
    while (ear.decidedThrough() < static_cast<SampleTime>(audio.size())) {
        ear.push(quiet, frames, acks);
        take();
    }
    return read;
}

std::size_t lostOf(const std::set<Frame>& readable, const Listened& listened) {
    return static_cast<std::size_t>(std::ranges::count_if(
        readable, [&](const Frame& frame) { return !listened.frames.contains(frame); }));
}

Listened listen(const std::vector<float>& audio, std::size_t piece,
                std::span<const wire::Callsign> remembered) {
    Monitor monitor;
    monitor.remember(remembered);
    Listened out;
    for (std::size_t at = 0; at < audio.size(); at += piece)
        monitor.push(std::span(audio).subspan(at, std::min(piece, audio.size() - at)), out.heard);
    monitor.finish(out.heard);
    for (const Call& call : monitor.calls())
        out.calls.push_back(call.record);
    for (const Heard& heard : out.heard) {
        if (const auto* item = std::get_if<ItemRead>(&heard.what))
            out.items.push_back(item->item.bytes);
        const auto* data = std::get_if<DataHeard>(&heard.what);
        if (data == nullptr) continue;
        const auto call = std::ranges::find(out.calls, heard.call, &CallRecord::number);
        CHECK(call != out.calls.end() && call->seq.has_value());
        if (call != out.calls.end())
            out.frames.emplace(call->seq.value_or(0), data->turn, data->header.seq,
                               data->header.offset, data->bytes);
    }
    return out;
}

}  // namespace ultra::monitor::test_air
