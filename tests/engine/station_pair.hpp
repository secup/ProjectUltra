#pragma once

// Two StationCores, Inline, over one simulated air (docs/design/engine.md, The data path): the
// fixture of the M3 transfer and teardown tests.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "audio/playout.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/member_points.hpp"
#include "engine/station_core.hpp"
#include "session/call_control.hpp"
#include "sim/keying.hpp"
#include "sim/receiver.hpp"
#include "sync/chirp.hpp"
#include "wire/station.hpp"

namespace ultra::engine::station_pair {

constexpr std::size_t kPeriod = 480;
constexpr double kPathGain = 0.2;
constexpr double kQuiet = 0.002;
// A caller's Station::noise_floor for a full first window: it reads its peer at some 8 dB, where
// QPSK is all it expects, so it does not open short (link.md, The opening).
inline constexpr double kNoClimbNoise = 0.08;
constexpr double kNoisy = 0.8;
constexpr SampleTime kLinkLost = samplesFromMs(180'000);
constexpr double kMonitorGain = 0.5;

inline wire::Callsign callsignOf(const char* text) {
    return wire::makeCallsign(text).value_or(wire::Callsign{});
}

inline StationSettings settingsFor(const char* callsign, std::uint64_t seed) {
    StationSettings settings{};
    // The transfer fixtures count a Connect and a ConnectAck before DATA. Short-call fixtures
    // select their own attempt count, including the station default.
    settings.short_attempts = 0;
    settings.callsign = callsignOf(callsign);
    settings.keying.method = audio::KeyingMethod::Ptt;
    settings.keying.input_latency = kPeriod;
    settings.keying.command_latency = 240;
    settings.keying.tx_delay = 480;
    settings.keying.ptt_tail = 100;
    settings.keying.rx_recovery = 960;
    settings.decode_bound = 4800;
    settings.seed = seed;
    // A fixed first rung: these pairs test what follows it. The pick has its own test
    // (test_station_connect_pick).
    settings.data_rung = session::kFirstDataRung;
    return settings;
}

// One station: its core and the air it keyed, by air time.
struct Station {
    StationCore core;
    audio::KeyingTiming keying;
    std::vector<float> air;
    std::vector<float> heard = std::vector<float>(kPeriod);
    std::vector<float> played = std::vector<float>(kPeriod);
    std::vector<StationEventKind> events;
    std::vector<SampleTime> times;            // each event's `at`
    std::vector<wire::StationHash> peers;     // each event's peer
    int sent = 0;                             // key-downs that left the air (FrameSent)
    std::vector<StationEvent> controls_sent;  // ControlSent, kept apart from `events`
    std::vector<StationEvent> identified;     // PeerIdentified, kept apart from `events`
    std::vector<StationEvent> connected;      // each Connected whole (its setup)
    std::vector<StationEvent> items;          // per-item sender and receiver receipts
    std::vector<SampleTime> sent_at;
    std::vector<std::uint32_t> data_frames_sent;  // each key-down's DATA frames, repeats included
    std::vector<RungCode> rungs_sent;             // each FrameSent's burst rung (kNoRung: no data)
    int answered = 0;                             // AckHeard events whose word answered the burst
    bool deaf_to_peer = false;                    // the path from the peer is cut
    double noise_floor = 0.0;                     // it hears no less noise than this RMS
    std::optional<sim::Receiver> radio;           // its receiving radio; none: the air as it is
    std::vector<TransferEnd> failed_why;          // each TransferFailed's reason
    std::vector<std::uint32_t> taken;             // ItemsTaken's counts
    std::vector<StationEvent> dials;              // every event with a dial number
    int decoded = 0;                              // frames heard and decoded (FrameHeard)
    std::vector<StationEvent> frames_heard;       // every FrameHeard, decoded or failed
    std::vector<StationEvent> work;               // DecodeWork, kept apart from `events`
    std::vector<StationEvent> too_long;           // each KeyDownTooLong whole (its span)
    bool looks = false;                           // its frontend takes the constellation
    std::vector<MemberPoints> constellations;     // each one taken
    std::vector<StationEvent> buffer = std::vector<StationEvent>(64);

    // A VOX radio: it keys on the audio, swallows its attack and hangs (the simulator's keying).
    std::optional<sim::Keying> vox;

    explicit Station(const StationSettings& settings) : core(settings), keying(settings.keying) {
        CHECK(validStationSettings(settings, kPeriod));  // the core only asserts it
        if (keying.method == audio::KeyingMethod::Vox)
            vox.emplace(sim::KeyingConfig{
                .mode = sim::KeyingMode::Vox,
                .vox_attack_s = static_cast<double>(keying.vox_attack) / kSampleRateHz,
                .vox_hang_s = static_cast<double>(keying.vox_hang) / kSampleRateHz,
                .rx_recovery_s = static_cast<double>(keying.rx_recovery) / kSampleRateHz});
    }

    float airAt(SampleTime t) const {
        const auto u = static_cast<std::size_t>(t);
        return t >= 0 && u < air.size() ? air[u] : 0.0F;
    }

    void capture(const Station& peer, SampleTime at, std::uint64_t& noise, double level) {
        for (std::size_t i = 0; i < kPeriod; ++i) {
            const SampleTime t = at + static_cast<SampleTime>(i) - keying.input_latency;
            const double r = static_cast<double>(splitmix64Next(noise) >> 11) * 0x1.0p-53 - 0.5;
            const double path = deaf_to_peer ? 0.0 : kPathGain;
            heard[i] = static_cast<float>(path * peer.airAt(t) + kMonitorGain * airAt(t) +
                                          std::max(level, noise_floor) * std::sqrt(12.0) * r);
            if (radio) heard[i] = radio->step(heard[i], false);
        }
    }

    void transmit(SampleTime at, bool ptt) {
        const auto from = static_cast<std::size_t>(at + keying.output_latency);
        air.resize(std::max(air.size(), from + kPeriod), 0.0F);
        for (std::size_t i = 0; i < kPeriod; ++i) {
            const bool on_air = vox ? vox->step(played[i], false).on_air : ptt;
            air[from + i] = on_air ? played[i] : 0.0F;
        }
    }

    void poll() {
        if (MemberPoints points; looks && core.takeConstellation(points))
            constellations.push_back(points);
        const std::size_t n = core.poll(buffer);
        for (std::size_t i = 0; i < n; ++i)
            if (buffer[i].kind == StationEventKind::FrameSent) {
                ++sent;
                sent_at.push_back(buffer[i].at);
                data_frames_sent.push_back(buffer[i].data_frames);
                rungs_sent.push_back(buffer[i].data_rung);
            }
        for (std::size_t i = 0; i < n; ++i) {
            answered += buffer[i].kind == StationEventKind::AckHeard && buffer[i].ack_answered;
            if (buffer[i].kind == StationEventKind::TransferFailed)
                failed_why.push_back(buffer[i].transfer_end);
            if (buffer[i].dial != 0) dials.push_back(buffer[i]);
            if (buffer[i].kind == StationEventKind::ItemsTaken) taken.push_back(buffer[i].items);
            decoded += buffer[i].kind == StationEventKind::FrameHeard &&
                       buffer[i].frame_kind == rx::RxEventKind::FrameDecoded;
            if (buffer[i].kind == StationEventKind::FrameHeard) frames_heard.push_back(buffer[i]);
            if (buffer[i].kind == StationEventKind::ControlSent) controls_sent.push_back(buffer[i]);
            if (buffer[i].kind == StationEventKind::Connected) connected.push_back(buffer[i]);
            if (buffer[i].kind == StationEventKind::FileSent ||
                buffer[i].kind == StationEventKind::FileReceived)
                items.push_back(buffer[i]);
            if (buffer[i].kind == StationEventKind::PeerIdentified) identified.push_back(buffer[i]);
            if (buffer[i].kind == StationEventKind::DecodeWork) work.push_back(buffer[i]);
            if (buffer[i].kind == StationEventKind::KeyDownTooLong) too_long.push_back(buffer[i]);
        }
        for (std::size_t i = 0; i < n; ++i)
            if (buffer[i].kind != StationEventKind::FrameHeard &&
                buffer[i].kind != StationEventKind::FrameSent &&
                buffer[i].kind != StationEventKind::ControlSent &&
                buffer[i].kind != StationEventKind::PeerIdentified &&
                buffer[i].kind != StationEventKind::DecodeWork) {
                events.push_back(buffer[i].kind);
                times.push_back(buffer[i].at);
                peers.push_back(buffer[i].peer);
            }
    }

    bool saw(StationEventKind kind) const {
        return std::find(events.begin(), events.end(), kind) != events.end();
    }

    // The first `kind` event's time, or -1.
    SampleTime timeOf(StationEventKind kind) const {
        const auto it = std::find(events.begin(), events.end(), kind);
        return it == events.end() ? -1 : times[static_cast<std::size_t>(it - events.begin())];
    }

    std::ptrdiff_t count(StationEventKind kind) const {
        return std::count(events.begin(), events.end(), kind);
    }
};

// A station whose calls carry data on one OFDM rung (M5 slice 1; wideband QPSK R1/2 by default).
inline StationSettings ofdmSettingsFor(const char* callsign, std::uint64_t seed,
                                       RungCode rung = RungCode{5}) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.data_rung = rung;
    return settings;
}

// The chirp ahead of each DATA burst the station keyed since the last take, in order, from its call
// trace (StationSettings::trace_capacity), which it empties.
inline std::vector<sync::ChirpLength> takeDataChirps(Station& station) {
    std::vector<sync::ChirpLength> chirps;
    std::vector<CallTrace> buffer(256);
    while (const std::size_t n = station.core.takeTraces(buffer))
        for (const CallTrace& row : std::span(buffer).first(n))
            if (row.kind == TraceKind::DataKeyDown) chirps.push_back(row.chirp);
    return chirps;
}

// The keyed transmissions in a station's air: [first, last] audible samples of each.
inline std::vector<std::pair<SampleTime, SampleTime>> transmissions(const Station& station) {
    std::vector<std::pair<SampleTime, SampleTime>> spans;
    // Silence longer than this separates two key-downs: within one, the longest is the chirp's
    // 4,800-sample gap between its sweeps (4,800 split a chirp in two).
    constexpr SampleTime kGap = 24000;
    for (std::size_t i = 0; i < station.air.size(); ++i) {
        if (station.air[i] == 0.0F) continue;
        const auto t = static_cast<SampleTime>(i);
        if (spans.empty() || t - spans.back().second > kGap)
            spans.emplace_back(t, t);
        else
            spans.back().second = t;
    }
    return spans;
}

// Count actual radiated samples. A short gap between jobs can make two jobs look like one.
inline std::size_t simultaneous(const Station& a, const Station& b) {
    std::size_t count = 0;
    for (std::size_t i = 0; i < std::min(a.air.size(), b.air.size()); ++i)
        count += a.air[i] != 0.0F && b.air[i] != 0.0F;
    return count;
}

inline std::vector<std::uint8_t> fileOf(std::size_t bytes, std::uint64_t seed) {
    std::vector<std::uint8_t> file(bytes);
    for (std::uint8_t& byte : file)
        byte = static_cast<std::uint8_t>(splitmix64Next(seed) >> 56);
    return file;
}

// The shared air: both stations' clocks from 0, and each one's noise.
struct Air {
    SampleTime at = 0;
    std::uint64_t noise_a;
    std::uint64_t noise_b;
    double level = kQuiet;  // runUntil's noise RMS at each capture, the peer heard at kPathGain
};

// Play the captured period after any channel impairments, then advance both stations together.
inline void playCaptured(Station& a, Station& b, Air& air) {
    a.transmit(air.at, a.core.period(a.heard, a.played));
    b.transmit(air.at, b.core.period(b.heard, b.played));
    // Both cores took this period: the air moves on before any return.
    air.at += static_cast<SampleTime>(kPeriod);
    a.poll();
    b.poll();
    CHECK(air.at == a.core.now() && air.at == b.core.now());
}

// One period on both stations.
inline void step(Station& a, Station& b, Air& air, double level) {
    a.capture(b, air.at, air.noise_a, level);
    b.capture(a, air.at, air.noise_b, level);
    playCaptured(a, b, air);
}

// After A connects: its first burst's first audible sample, the layout's sample 0 (its precursor).
inline SampleTime firstBurstStart(Station& a, Station& b, Air& air) {
    constexpr SampleTime kSecond = samplesFromMs(1000);
    while (!a.saw(StationEventKind::Connected) && air.at < 60 * kSecond)
        step(a, b, air, air.level);
    const SampleTime connected = air.at;
    SampleTime start = -1;
    while (start < 0 && air.at < connected + 10 * kSecond) {
        step(a, b, air, air.level);
        for (SampleTime t = connected; t < static_cast<SampleTime>(a.air.size()) && start < 0; ++t)
            if (a.airAt(t) != 0.0F) start = t;
    }
    return start;
}

// Runs both from where `air` left them, at `air.level`, until `done` holds with both settled, or
// `seconds` pass; returns the seconds this run took, or -1 if it never completed.
template <typename Done>
inline double runUntil(Station& a, Station& b, Air& air, double seconds, Done done) {
    const SampleTime start = air.at;
    const auto periods = static_cast<std::size_t>(seconds * kSampleRateHz / kPeriod);
    for (std::size_t p = 0; p < periods; ++p) {
        step(a, b, air, air.level);
        if (done() && a.core.settled() && b.core.settled())
            return static_cast<double>(air.at - start) / kSampleRateHz;
    }
    return -1.0;
}

// One transfer: until A's ends and B's call is down.
inline double run(Station& a, Station& b, double seconds, double level = kQuiet,
                  std::uint64_t seed = 0) {
    Air air{0, 11 + seed, 22 + seed, level};
    return runUntil(a, b, air, seconds, [&] {
        const bool a_done =
            a.saw(StationEventKind::FileSent) || a.saw(StationEventKind::TransferFailed);
        return a_done && b.saw(StationEventKind::Disconnected);
    });
}

// A's Disconnect (its last transmission) must not start while B is deaf after its last one: B
// announced a 2 s recovery.
inline void checkDisconnectWaitsForB(const Station& a, const Station& b, SampleTime b_deaf) {
    const std::vector<std::pair<SampleTime, SampleTime>> mine = transmissions(a);
    const std::vector<std::pair<SampleTime, SampleTime>> theirs = transmissions(b);
    CHECK(!mine.empty() && !theirs.empty());
    if (mine.empty() || theirs.empty()) return;
    const SampleTime disconnect = mine.back().first;
    // B's last transmission begun before it, overlapping or not.
    SampleTime b_last = -1;
    for (const auto& span : theirs)
        if (span.first < disconnect) b_last = span.second;
    CHECK(b_last > 0 && disconnect > b_last + b_deaf);
    // Nor did B key into it: an answer A did not wait for lands on its Disconnect.
    CHECK(std::none_of(theirs.begin(), theirs.end(), [&](const auto& span) {
        return span.first <= mine.back().second && span.second >= disconnect;
    }));
}

inline StationSettings slowToHear(const char* callsign, std::uint64_t seed) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.keying.rx_recovery = 96000;  // 2 s: a radio slow back to receive
    return settings;
}

}  // namespace ultra::engine::station_pair
