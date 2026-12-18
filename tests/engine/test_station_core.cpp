// Two StationCores, Inline, over one simulated air. Each station's card plays into the air
// output_latency after its position, while its PTT is up (a VOX radio keys on the audio), and
// captures the air input_latency late - its own transmission too, as a radio's TX monitor gives
// it back, which only its deafness keeps out of its receiver. The whole station runs: receiver,
// session, playout.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kPeriod = 480;
constexpr SampleTime kLongFrame = 353536;  // dual chirp, 96 spread blocks and tail
constexpr double kPathGain = 0.2;
constexpr double kNoise = 0.002;
constexpr double kMonitorGain = 0.5;  // the station's own transmission, back through its monitor

wire::Callsign callsignOf(const char* text) {
    return wire::makeCallsign(text).value_or(wire::Callsign{});
}

StationSettings settingsFor(const char* callsign, std::uint64_t seed) {
    StationSettings settings{};
    settings.short_attempts = 0;  // these timing oracles start with the long Connect
    settings.callsign = callsignOf(callsign);
    settings.keying.method = audio::KeyingMethod::Ptt;
    settings.keying.input_latency = kPeriod;  // a capture is delivered a period after it began
    settings.keying.command_latency = 240;
    settings.keying.tx_delay = 480;
    settings.keying.ptt_tail = 100;
    settings.keying.rx_recovery = 960;
    settings.decode_bound = 4800;
    settings.seed = seed;
    return settings;
}

// One station on the air: what it put there, by air time.
struct OnAir {
    StationCore core;
    audio::KeyingTiming keying;
    std::vector<float> air;
    std::vector<bool> own;  // by air time: this station's transmitter carried audio
    std::vector<float> heard = std::vector<float>(kPeriod);
    std::vector<float> played = std::vector<float>(kPeriod);
    bool keyed_ever = false;  // the transmitter carried audio to the air
    bool ptt_ever = false;    // the PTT line went up

    explicit OnAir(const StationSettings& settings) : core(settings), keying(settings.keying) {}

    // Records the period just played at card position `at`.
    void transmit(SampleTime at, bool ptt) {
        const bool keyed = keying.method == audio::KeyingMethod::Vox || ptt;
        ptt_ever = ptt_ever || ptt;
        const auto from = static_cast<std::size_t>(at + keying.output_latency);
        air.resize(std::max(air.size(), from + kPeriod), 0.0F);
        own.resize(air.size(), false);
        for (std::size_t i = 0; i < kPeriod; ++i) {
            air[from + i] = keyed ? played[i] : 0.0F;
            own[from + i] = keyed && played[i] != 0.0F;
            keyed_ever = keyed_ever || (keyed && played[i] != 0.0F);
        }
    }
};

// A station's air at time t, or silence.
float airAt(const OnAir& station, SampleTime t) {
    const auto u = static_cast<std::size_t>(t);
    return t >= 0 && u < station.air.size() ? station.air[u] : 0.0F;
}

// The period `listener` captures at card position `at`: the air input_latency earlier, the
// peer's and its own.
void capture(OnAir& listener, const OnAir& speaker, SampleTime at, std::uint64_t& noise) {
    for (std::size_t i = 0; i < kPeriod; ++i) {
        const SampleTime t = at + static_cast<SampleTime>(i) - listener.keying.input_latency;
        const double r = static_cast<double>(splitmix64Next(noise) >> 11) * 0x1.0p-53 - 0.5;
        listener.heard[i] =
            static_cast<float>(kPathGain * airAt(speaker, t) + kMonitorGain * airAt(listener, t) +
                               kNoise * std::sqrt(12.0) * r);
    }
}

struct Outcome {
    std::vector<StationEventKind> a;
    std::vector<StationEventKind> b;
    SampleTime a_connected = -1;
    SampleTime b_connected = -1;
    int a_decoded = 0;  // frames each decoded
    int b_decoded = 0;
    std::vector<SampleTime> a_heard;  // the chirp start of every frame each found, in its stream
    std::vector<SampleTime> b_heard;
};

// Whether any frame `station` found starts on its own transmission: its deafness failed.
bool heardItself(const OnAir& station, const std::vector<SampleTime>& starts) {
    return std::any_of(starts.begin(), starts.end(), [&station](SampleTime start) {
        const SampleTime t = start - station.keying.input_latency;
        const auto u = static_cast<std::size_t>(t);
        return t >= 0 && u < station.own.size() && station.own[u];
    });
}

// Files one station's events into its side of the outcome.
void file(std::span<const StationEvent> events, std::vector<StationEventKind>& kinds,
          SampleTime& connected, int& decoded, std::vector<SampleTime>& heard) {
    for (const StationEvent& event : events) {
        if (event.kind == StationEventKind::FrameHeard) {
            heard.push_back(event.evidence.start);
            decoded += event.frame_kind == rx::RxEventKind::FrameDecoded ? 1 : 0;
            continue;
        }
        // Key-downs, identification and the receiver's work are counted elsewhere (connect_sweep,
        // the short-call tests, test_decode_work).
        if (event.kind == StationEventKind::FrameSent ||
            event.kind == StationEventKind::ControlSent ||
            event.kind == StationEventKind::PeerIdentified ||
            event.kind == StationEventKind::DecodeWork)
            continue;
        kinds.push_back(event.kind);
        if (event.kind == StationEventKind::Connected) connected = event.at;
    }
}

enum class Then : std::uint8_t {
    StopWhenConnected,
    AHangsUpWhenConnected,
    BHangsUpOnDecoding,  // as soon as B decodes a frame
    BHangsUpAt,          // after the period that ends at `hang_at`
    RunOn,
};

// Runs both stations up to `seconds`; their call events.
Outcome run(OnAir& a, OnAir& b, double seconds, Then then, SampleTime hang_at = -1) {
    // A capture cannot come before the period it was captured in has passed.
    CHECK(a.keying.input_latency >= static_cast<SampleTime>(kPeriod));
    CHECK(b.keying.input_latency >= static_cast<SampleTime>(kPeriod));
    std::uint64_t noise = 99;
    Outcome outcome;
    std::vector<StationEvent> events(16);
    const auto periods = static_cast<std::size_t>(seconds * kSampleRateHz / kPeriod);
    for (std::size_t p = 0; p < periods; ++p) {
        const auto at = static_cast<SampleTime>(p) * static_cast<SampleTime>(kPeriod);
        capture(a, b, at, noise);
        capture(b, a, at, noise);
        a.transmit(at, a.core.period(a.heard, a.played));
        b.transmit(at, b.core.period(b.heard, b.played));
        const bool a_was = outcome.a_connected >= 0;
        const int b_was = outcome.b_decoded;
        file(std::span(events).first(a.core.poll(events)), outcome.a, outcome.a_connected,
             outcome.a_decoded, outcome.a_heard);
        file(std::span(events).first(b.core.poll(events)), outcome.b, outcome.b_connected,
             outcome.b_decoded, outcome.b_heard);
        if (then == Then::AHangsUpWhenConnected && !a_was && outcome.a_connected >= 0)
            CHECK(a.core.hangUp());
        if (then == Then::BHangsUpOnDecoding && b_was == 0 && outcome.b_decoded > 0)
            CHECK(b.core.hangUp());
        if (then == Then::BHangsUpAt && at + static_cast<SampleTime>(kPeriod) == hang_at)
            CHECK(b.core.hangUp());
        const bool both = outcome.a_connected >= 0 && outcome.b_connected >= 0;
        if (then == Then::StopWhenConnected && both) break;
    }
    return outcome;
}

std::ptrdiff_t connections(const std::vector<StationEventKind>& kinds) {
    return std::count(kinds.begin(), kinds.end(), StationEventKind::Connected);
}

// A VOX station whose radio hangs 500 ms: its peers answer it late, on its announced deaf-after.
StationSettings slowVox(const char* callsign, std::uint64_t seed) {
    StationSettings vox = settingsFor(callsign, seed);
    vox.keying = audio::KeyingTiming{};
    vox.keying.method = audio::KeyingMethod::Vox;
    vox.keying.input_latency = kPeriod;
    vox.keying.vox_attack = 240;
    vox.keying.vox_hang = 24000;
    vox.keying.rx_recovery = 960;
    return vox;
}

// The first air time from `from` on which the station transmitted, or -1.
SampleTime firstOwn(const OnAir& station, std::size_t from) {
    for (std::size_t t = from; t < station.own.size(); ++t)
        if (station.own[t]) return static_cast<SampleTime>(t);
    return -1;
}

}  // namespace

ULTRA_TEST(twoStationsConnect) {
    OnAir a(settingsFor("VE2ABC", 1));
    OnAir b(settingsFor("W1AW", 2));
    CHECK(a.core.call(callsignOf("W1AW")));
    const Outcome outcome = run(a, b, 25.0, Then::StopWhenConnected);
    CHECK((outcome.a == std::vector{StationEventKind::Calling, StationEventKind::Connected}));
    CHECK((outcome.b == std::vector{StationEventKind::Connected}));
    // Each decoded the other's one frame: B the Connect (7.37 s on spread), A the ConnectAck. B
    // is connected once its answer is on the air, A once it decoded it: after both frames.
    CHECK(outcome.a_decoded == 1 && outcome.b_decoded == 1);
    CHECK(!heardItself(a, outcome.a_heard) && !heardItself(b, outcome.b_heard));
    CHECK(outcome.b_connected > 2 * kLongFrame && outcome.a_connected >= outcome.b_connected);
}

ULTRA_TEST(stationsOfUnequalDelaysConnectFirstTime) {
    // From Codex's review: an answerer with a 9600-sample output buffer and a long capture delay
    // answers late; the caller waits the protocol's envelope, not its own timing, so the first
    // ConnectAck still counts.
    // Several seeds: a caller that timed out draws back-off slot 0 or 1, and in slot 1 the late
    // answer arrives while its retry waits.
    for (std::uint64_t seed = 1; seed <= 4; ++seed) {
        OnAir a(settingsFor("VE2ABC", seed));
        StationSettings slow = settingsFor("W1AW", seed + 100);
        slow.keying.output_latency = 9600;
        slow.keying.input_latency = 4800;
        OnAir b(slow);
        CHECK(a.core.call(callsignOf("W1AW")));
        const Outcome outcome = run(a, b, 25.0, Then::StopWhenConnected);
        CHECK((outcome.a == std::vector{StationEventKind::Calling, StationEventKind::Connected}));
        CHECK((outcome.b == std::vector{StationEventKind::Connected}));
        CHECK(outcome.a_decoded == 1 && outcome.b_decoded == 1);  // no retry
        CHECK(!heardItself(a, outcome.a_heard) && !heardItself(b, outcome.b_heard));
    }
}

ULTRA_TEST(aStationNotTakingCallsStaysSilent) {
    OnAir a(settingsFor("VE2ABC", 1));
    StationSettings quiet = settingsFor("W1AW", 2);
    quiet.take_calls = false;
    OnAir b(quiet);
    CHECK(a.core.call(callsignOf("W1AW")));
    const Outcome outcome = run(a, b, 25.0, Then::RunOn);
    CHECK((outcome.a == std::vector{StationEventKind::Calling}));
    CHECK(outcome.b.empty() && !b.keyed_ever);
}

ULTRA_TEST(aHangUpReachesThePeer) {
    // The short Disconnect goes through render, the air and B's receiver: B must decode it among
    // the two control shapes, after it hears again, and both stations end the call. A's Ident
    // follows its Disconnect on the same key-down; B named itself in its ConnectAck and owes none.
    OnAir a(settingsFor("VE2ABC", 1));
    OnAir b(settingsFor("W1AW", 2));
    CHECK(a.core.call(callsignOf("W1AW")));
    const Outcome outcome = run(a, b, 35.0, Then::AHangsUpWhenConnected);
    CHECK((outcome.a == std::vector{StationEventKind::Calling, StationEventKind::Connected,
                                    StationEventKind::Disconnected}));
    CHECK((outcome.b == std::vector{StationEventKind::Connected, StationEventKind::Disconnected}));
    CHECK(outcome.b_decoded == 3);  // the Connect, the Disconnect and A's Ident
    CHECK(!heardItself(a, outcome.a_heard) && !heardItself(b, outcome.b_heard));
}

ULTRA_TEST(anAnswerNotYetKeyedDiesWithAHangUp) {
    // From Codex's review: A's VOX hangs 500 ms, so B's answer waits well after B decoded the
    // Connect. B hangs up in that wait: its answer must never reach the air, and A must not
    // connect. (A's retry, which B would answer anew, comes after the run.)
    OnAir a(slowVox("VE2ABC", 1));
    OnAir b(settingsFor("W1AW", 2));
    CHECK(a.core.call(callsignOf("W1AW")));
    const Outcome outcome = run(a, b, 14.0, Then::BHangsUpOnDecoding);
    CHECK(outcome.b_decoded == 1);
    CHECK(!b.ptt_ever && !b.keyed_ever);
    CHECK((outcome.a == std::vector{StationEventKind::Calling}));
}

ULTRA_TEST(anAnswerStartsOnTheAirWhenTheCallerHearsAgain) {
    // A's VOX hangs 500 ms: B decides well before A hears again, so its answer's start is set by
    // the rule alone - A's Connect's end on the air, A's announced deaf-after (24960) and G -
    // however late B's card delivers what it hears.
    OnAir a(slowVox("VE2ABC", 1));
    StationSettings late = settingsFor("W1AW", 2);
    late.keying.input_latency = 4800;
    OnAir b(late);
    CHECK(a.core.call(callsignOf("W1AW")));
    const Outcome outcome = run(a, b, 25.0, Then::StopWhenConnected);
    CHECK(connections(outcome.a) == 1 && connections(outcome.b) == 1);
    // A's chirp follows its VOX lead-in (attack + 10 ms); a chirp's first sample may be zero.
    const SampleTime connect = firstOwn(a, 0) + 240 + 480;
    const SampleTime answer = firstOwn(b, 0);
    const SampleTime due = connect + kLongFrame + 24960 + 480;
    CHECK(firstOwn(a, 0) >= 0 && answer > due - 64 && answer < due + 64);
}

ULTRA_TEST(aHangUpInTheLastPeriodBeforeKeyingStillWins) {
    // The answer is due after the VOX lead, CONNECT, the announced deaf time and guard.
    // PTT leads it by 720 samples. A hang-up just before the period containing that edge
    // must still stop it, one just after the period cannot.
    constexpr SampleTime kDue = 720 + kLongFrame + 24960 + 480;
    constexpr SampleTime kPeriodSamples = static_cast<SampleTime>(kPeriod);
    constexpr SampleTime kKeyPeriodEnd = ((kDue - 720) / kPeriodSamples + 1) * kPeriodSamples;
    OnAir a(slowVox("VE2ABC", 1));
    OnAir b(settingsFor("W1AW", 2));
    CHECK(a.core.call(callsignOf("W1AW")));
    const Outcome outcome = run(a, b, 14.0, Then::BHangsUpAt, kKeyPeriodEnd - kPeriodSamples);
    CHECK(outcome.b_decoded == 1);
    CHECK(!b.ptt_ever && !b.keyed_ever);
    CHECK((outcome.a == std::vector{StationEventKind::Calling}));
    // The boundary is exact: one period later the answer is keyed already, and goes.
    OnAir a2(slowVox("VE2ABC", 1));
    OnAir b2(settingsFor("W1AW", 2));
    CHECK(a2.core.call(callsignOf("W1AW")));
    (void)run(a2, b2, 14.0, Then::BHangsUpAt, kKeyPeriodEnd);
    CHECK(b2.ptt_ever && b2.keyed_ever);
}

ULTRA_TEST(callsCrossedOnTheAirAreSettledByTheBackoff) {
    // Both call at once: each is keyed through the other's Connect and hears none of it. The
    // back-off slots part them, and the call opens once, at both ends, within a few exchanges.
    for (std::uint64_t seed = 1; seed <= 2; ++seed) {
        OnAir a(settingsFor("VE2ABC", seed));
        OnAir b(settingsFor("W1AW", seed + 100));
        CHECK(a.core.call(callsignOf("W1AW")) && b.core.call(callsignOf("VE2ABC")));
        const Outcome outcome = run(a, b, 150.0, Then::StopWhenConnected);
        CHECK(connections(outcome.a) == 1 && connections(outcome.b) == 1);
        CHECK(!outcome.a.empty() && outcome.a.back() == StationEventKind::Connected);
        CHECK(!outcome.b.empty() && outcome.b.back() == StationEventKind::Connected);
        CHECK(!heardItself(a, outcome.a_heard) && !heardItself(b, outcome.b_heard));
    }
}

namespace {

struct Redial {
    int rises = 0;               // PTT rising edges
    int low_after_release = -1;  // periods PTT stayed down after the closing Ident
};

// A cancels a signature, then redials during its closing Ident. The Ident solicits no reply,
// so the redial really is due when PTT falls. Cancel it just after the release period.
Redial redialThroughTheRelease(bool cancel) {
    StationSettings caller = settingsFor("VE2ABC", 1);
    caller.short_attempts = 1;
    OnAir a(caller);
    StationSettings quiet = settingsFor("W1AW", 2);
    quiet.take_calls = false;
    OnAir b(quiet);
    CHECK(a.core.call(callsignOf("W1AW")));
    std::uint64_t noise = 7;
    Redial r;
    bool was = false;
    for (std::size_t p = 0; p < 5000 && r.rises < 3; ++p) {
        const auto at = static_cast<SampleTime>(p) * static_cast<SampleTime>(kPeriod);
        capture(a, b, at, noise);
        capture(b, a, at, noise);
        const bool ptt = a.core.period(a.heard, a.played);
        a.transmit(at, ptt);
        b.transmit(at, b.core.period(b.heard, b.played));
        r.rises += ptt && !was ? 1 : 0;
        if (ptt && !was && r.rises == 1) CHECK(a.core.hangUp());
        if (ptt && !was && r.rises == 2) CHECK(a.core.call(callsignOf("W1AW")));
        if (!ptt && was && r.rises == 2) {
            r.low_after_release = 0;
            if (cancel) CHECK(a.core.hangUp());
        }
        if (!ptt && r.rises == 2 && r.low_after_release >= 0) ++r.low_after_release;
        was = ptt;
    }
    return r;
}

}  // namespace

ULTRA_TEST(aRedialAfterAKeyDownDiesWithAHangUpInTheReleasePeriod) {
    // From Codex's review: PTT stays down for the period that starts at a release, and a hang-up
    // after that period must still stop a redial already due: session holds it until Playout can
    // key it. Not hung up, it keys after that one low period.
    CHECK(redialThroughTheRelease(true).rises == 2);
    const Redial kept = redialThroughTheRelease(false);
    CHECK(kept.rises == 3 && kept.low_after_release == 1);
}

}  // namespace ultra::engine
