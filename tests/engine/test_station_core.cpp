// Two StationCores, Inline, on one audio wire: each one's played period is the other's heard
// period one period later, with a little noise. The whole station runs: receiver, session,
// playout; a CONNECT must open the call at both ends.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/splitmix64.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kPeriod = 480;
constexpr double kPathGain = 0.2;
constexpr double kNoise = 0.002;

wire::Callsign callsignOf(const char* text) {
    return wire::makeCallsign(text).value_or(wire::Callsign{});
}

StationSettings settingsFor(const char* callsign, std::uint64_t seed) {
    StationSettings settings{};
    settings.callsign = callsignOf(callsign);
    settings.keying.method = audio::KeyingMethod::Ptt;
    settings.keying.command_latency = 240;
    settings.keying.tx_delay = 480;
    settings.keying.ptt_tail = 100;
    settings.keying.rx_recovery = 960;
    settings.decode_bound = 4800;
    settings.seed = seed;
    return settings;
}

// One direction of the wire: path gain and uniform noise of the given RMS.
void carry(const std::vector<float>& sent, std::vector<float>& heard, std::uint64_t& noise) {
    for (std::size_t i = 0; i < sent.size(); ++i) {
        const double u = static_cast<double>(splitmix64Next(noise) >> 11) * 0x1.0p-53 - 0.5;
        heard[i] = static_cast<float>(kPathGain * sent[i] + kNoise * std::sqrt(12.0) * u);
    }
}

struct Outcome {
    std::vector<StationEventKind> a;
    std::vector<StationEventKind> b;
    SampleTime a_connected = -1;
    SampleTime b_connected = -1;
    int a_decoded = 0;  // frames each decoded
    int b_decoded = 0;
};

// Files one station's events into its side of the outcome.
void file(std::span<const StationEvent> events, std::vector<StationEventKind>& kinds,
          SampleTime& connected, int& decoded) {
    for (const StationEvent& event : events) {
        if (event.kind == StationEventKind::FrameHeard) {
            decoded += event.frame_kind == rx::RxEventKind::FrameDecoded ? 1 : 0;
            continue;
        }
        kinds.push_back(event.kind);
        if (event.kind == StationEventKind::Connected) connected = event.at;
    }
}

// Runs both stations `seconds` with A calling B at the start; their call events. With `hang_up`,
// A hangs up as soon as it is connected.
Outcome run(StationCore& a, StationCore& b, double seconds, bool hang_up = false) {
    std::vector<float> a_played(kPeriod), b_played(kPeriod), a_heard(kPeriod), b_heard(kPeriod);
    std::uint64_t noise = 99;
    Outcome outcome;
    std::vector<StationEvent> events(16);
    const auto periods = static_cast<std::size_t>(seconds * 48000.0 / kPeriod);
    for (std::size_t p = 0; p < periods; ++p) {
        carry(b_played, a_heard, noise);
        carry(a_played, b_heard, noise);
        (void)a.period(a_heard, a_played);
        (void)b.period(b_heard, b_played);
        const std::size_t na = a.poll(events);
        const bool was_connected = outcome.a_connected >= 0;
        file(std::span(events).first(na), outcome.a, outcome.a_connected, outcome.a_decoded);
        if (hang_up && !was_connected && outcome.a_connected >= 0) CHECK(a.hangUp());
        const std::size_t nb = b.poll(events);
        file(std::span(events).first(nb), outcome.b, outcome.b_connected, outcome.b_decoded);
        // Both connected and nothing more asked: the rest is silence.
        if (!hang_up && outcome.a_connected >= 0 && outcome.b_connected >= 0) break;
    }
    return outcome;
}

}  // namespace

ULTRA_TEST(twoStationsConnect) {
    StationCore a(settingsFor("VE2ABC", 1));
    StationCore b(settingsFor("W1AW", 2));
    CHECK(a.call(callsignOf("W1AW")));
    const Outcome outcome = run(a, b, 25.0);
    CHECK((outcome.a == std::vector{StationEventKind::Calling, StationEventKind::Connected}));
    CHECK((outcome.b == std::vector{StationEventKind::Connected}));
    // Each decoded the other's one frame: B the Connect (8.13 s on 16-FSK), A the ConnectAck. B
    // is connected once its answer is on the air, A once it decoded it: after both frames.
    CHECK(outcome.a_decoded == 1 && outcome.b_decoded == 1);
    CHECK(outcome.b_connected > 2 * SampleTime{390400} &&
          outcome.a_connected >= outcome.b_connected);
}

ULTRA_TEST(aStationNotTakingCallsStaysSilent) {
    StationCore a(settingsFor("VE2ABC", 1));
    StationSettings quiet = settingsFor("W1AW", 2);
    quiet.take_calls = false;
    StationCore b(quiet);
    CHECK(a.call(callsignOf("W1AW")));
    const Outcome outcome = run(a, b, 25.0);
    CHECK((outcome.a == std::vector{StationEventKind::Calling}));
    CHECK(outcome.b.empty());
}

ULTRA_TEST(aHangUpReachesThePeer) {
    // The short Disconnect goes through render, the air and B's receiver: B must decode it among
    // the four control shapes, after it hears again, and both stations end the call.
    StationCore a(settingsFor("VE2ABC", 1));
    StationCore b(settingsFor("W1AW", 2));
    CHECK(a.call(callsignOf("W1AW")));
    const Outcome outcome = run(a, b, 35.0, true);
    CHECK((outcome.a == std::vector{StationEventKind::Calling, StationEventKind::Connected,
                                    StationEventKind::Disconnected}));
    CHECK((outcome.b == std::vector{StationEventKind::Connected, StationEventKind::Disconnected}));
    CHECK(outcome.b_decoded == 2);  // the Connect and the Disconnect
}

ULTRA_TEST(callsCrossedOnTheAirAreSettledByTheBackoff) {
    // Both call at once: each is keyed through the other's Connect and hears none of it. The
    // back-off slots part them, and the call opens once, at both ends, within a few exchanges.
    for (std::uint64_t seed = 1; seed <= 2; ++seed) {
        StationCore a(settingsFor("VE2ABC", seed));
        StationCore b(settingsFor("W1AW", seed + 100));
        CHECK(a.call(callsignOf("W1AW")) && b.call(callsignOf("VE2ABC")));
        const Outcome outcome = run(a, b, 150.0);
        const auto connected = [](const std::vector<StationEventKind>& kinds) {
            return std::count(kinds.begin(), kinds.end(), StationEventKind::Connected);
        };
        CHECK(connected(outcome.a) == 1 && connected(outcome.b) == 1);
        CHECK(outcome.a.back() == StationEventKind::Connected);
        CHECK(outcome.b.back() == StationEventKind::Connected);
    }
}

}  // namespace ultra::engine
