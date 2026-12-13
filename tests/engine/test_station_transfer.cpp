// M3's data path end to end (docs/design/engine.md, The data path): two StationCores, Inline, over
// one simulated air, as test_station_core.cpp runs a call. A calls B with a file queued; B receives
// it whole and checked, A has it acknowledged, and the call ends.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "audio/playout.hpp"
#include "base/arq_limits.hpp"
#include "base/splitmix64.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kPeriod = 480;
constexpr double kPathGain = 0.2;
constexpr double kQuiet = 0.002;
constexpr double kNoisy = 0.8;
constexpr SampleTime kLinkLost = 180 * 48000;
constexpr double kMonitorGain = 0.5;

wire::Callsign callsignOf(const char* text) {
    return wire::makeCallsign(text).value_or(wire::Callsign{});
}

StationSettings settingsFor(const char* callsign, std::uint64_t seed) {
    StationSettings settings{};
    settings.callsign = callsignOf(callsign);
    settings.keying.method = audio::KeyingMethod::Ptt;
    settings.keying.input_latency = kPeriod;
    settings.keying.command_latency = 240;
    settings.keying.tx_delay = 480;
    settings.keying.ptt_tail = 100;
    settings.keying.rx_recovery = 960;
    settings.decode_bound = 4800;
    settings.seed = seed;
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
    std::vector<SampleTime> times;         // each event's `at`
    std::vector<wire::StationHash> peers;  // each event's peer
    int sent = 0;                          // key-downs that left the air (FrameSent)
    std::vector<SampleTime> sent_at;       // each one's frames' end
    int answered = 0;                      // AckHeard events whose word answered the burst
    bool deaf_to_peer = false;             // the path from the peer is cut
    std::vector<StationEvent> buffer = std::vector<StationEvent>(64);

    explicit Station(const StationSettings& settings) : core(settings), keying(settings.keying) {}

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
                                          level * std::sqrt(12.0) * r);
        }
    }

    void transmit(SampleTime at, bool ptt) {
        const auto from = static_cast<std::size_t>(at + keying.output_latency);
        air.resize(std::max(air.size(), from + kPeriod), 0.0F);
        for (std::size_t i = 0; i < kPeriod; ++i)
            air[from + i] = ptt ? played[i] : 0.0F;
    }

    void poll() {
        const std::size_t n = core.poll(buffer);
        for (std::size_t i = 0; i < n; ++i)
            if (buffer[i].kind == StationEventKind::FrameSent) {
                ++sent;
                sent_at.push_back(buffer[i].at);
            }
        for (std::size_t i = 0; i < n; ++i)
            answered += buffer[i].kind == StationEventKind::AckHeard && buffer[i].ack_answered;
        for (std::size_t i = 0; i < n; ++i)
            if (buffer[i].kind != StationEventKind::FrameHeard &&
                buffer[i].kind != StationEventKind::FrameSent) {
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

// The keyed transmissions in a station's air: [first, last] audible samples of each.
std::vector<std::pair<SampleTime, SampleTime>> transmissions(const Station& station) {
    std::vector<std::pair<SampleTime, SampleTime>> spans;
    // Silence longer than this separates two key-downs: within one, the longest is the chirp's
    // 4,800-sample gap between its sweeps (Codex on f6541dd6: 4,800 split a chirp in two).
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

std::vector<std::uint8_t> fileOf(std::size_t bytes, std::uint64_t seed) {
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
};

// One period on both stations.
void step(Station& a, Station& b, Air& air, double level) {
    a.capture(b, air.at, air.noise_a, level);
    b.capture(a, air.at, air.noise_b, level);
    a.transmit(air.at, a.core.period(a.heard, a.played));
    b.transmit(air.at, b.core.period(b.heard, b.played));
    // Both cores took this period: the air moves on before any return (Codex on 2af05a14).
    air.at += static_cast<SampleTime>(kPeriod);
    a.poll();
    b.poll();
}

// Runs both from where `air` left them until `done` holds with both settled, or `seconds` pass;
// returns the seconds this run took, or -1 if it never completed. `level`: the noise's RMS at each
// capture, the peer heard at kPathGain.
template <typename Done>
double runUntil(Station& a, Station& b, Air& air, double seconds, double level, Done done) {
    const SampleTime start = air.at;
    const auto periods = static_cast<std::size_t>(seconds * 48000.0 / kPeriod);
    for (std::size_t p = 0; p < periods; ++p) {
        step(a, b, air, level);
        CHECK(air.at == a.core.now() && air.at == b.core.now());
        if (done() && a.core.settled() && b.core.settled())
            return static_cast<double>(air.at - start) / 48000.0;
    }
    return -1.0;
}

// One transfer: until A's ends and B's call is down.
double run(Station& a, Station& b, double seconds, double level = kQuiet, std::uint64_t seed = 0) {
    Air air{0, 11 + seed, 22 + seed};
    return runUntil(a, b, air, seconds, level, [&] {
        const bool a_done =
            a.saw(StationEventKind::FileSent) || a.saw(StationEventKind::TransferFailed);
        return a_done && b.saw(StationEventKind::Disconnected);
    });
}

}  // namespace

ULTRA_TEST(aFileCrossesACleanChannel) {
    Station a(settingsFor("VE2ABC", 1));
    Station b(settingsFor("W1AW", 2));
    const std::vector<std::uint8_t> file = fileOf(150, 5);  // 3 frames
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    const double took = run(a, b, 400.0);
    CHECK(a.saw(StationEventKind::Connected) && b.saw(StationEventKind::Connected));
    CHECK(b.saw(StationEventKind::FileReceived));
    CHECK(a.saw(StationEventKind::FileSent) && !a.saw(StationEventKind::TransferFailed));
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
    // One verdict per ACK window, each answering: A keyed its bursts and its Disconnect beside the
    // call's Connect, and B keyed its ConnectAck and one ACK a burst.
    const std::ptrdiff_t acks = a.count(StationEventKind::AckHeard);
    CHECK(acks >= 1 && acks == a.answered && acks == b.sent - 1);
    // A hung up once its file was acknowledged: B's call ends on A's Disconnect, well before its
    // link-lost timer could (180 s), and a received file is never a failure.
    CHECK(b.saw(StationEventKind::Disconnected) && !b.saw(StationEventKind::TransferFailed));
    CHECK(took > 0.0 && took < 120.0);
}

ULTRA_TEST(aFileCrossesANoisyChannel) {
    // Delivery under noise (Codex on 0ae149fa: elapsed time is no proxy for the rung, so none is
    // claimed here): at this level the rate stays on 16-FSK and an occasional frame is lost, the
    // file goes over many turns, arrives whole, and both calls end cleanly. Seeds 1-6 passed at
    // this level when it was chosen; at 1.5x it the handshake itself fails.
    for (std::uint64_t seed = 1; seed <= 3; ++seed) {
        Station a(settingsFor("VE2ABC", seed));
        Station b(settingsFor("W1AW", seed + 10));
        const std::vector<std::uint8_t> file = fileOf(400, seed);  // 8 frames
        CHECK(a.core.sendFile(file));
        CHECK(a.core.call(callsignOf("W1AW")));
        CHECK(run(a, b, 900.0, kNoisy, seed) > 0.0);  // both ended and settled
        CHECK(a.count(StationEventKind::FileSent) == 1 && !a.saw(StationEventKind::TransferFailed));
        CHECK(a.saw(StationEventKind::Disconnected));
        CHECK(b.count(StationEventKind::FileReceived) == 1);
        CHECK(!b.saw(StationEventKind::TransferFailed) && b.saw(StationEventKind::Disconnected));
        std::vector<std::uint8_t> received;
        CHECK(b.core.takeFile(received) && received == file);
    }
}

ULTRA_TEST(aReceivedFileWaitsForRoomInTheTakeQueue) {
    // Codex on 90b2681a: five transfers to one station whose frontend takes nothing. Every file the
    // sender saw acknowledged is kept: FileReceived only once takeFile() has it to give.
    Station a(settingsFor("VE2ABC", 3));
    Station b(settingsFor("W1AW", 4));
    Air air{0, 31, 32};
    std::vector<std::vector<std::uint8_t>> files;
    for (std::ptrdiff_t k = 1; k <= 5; ++k) {
        files.push_back(fileOf(40, static_cast<std::uint64_t>(k)));
        CHECK(a.core.sendFile(files.back()));
        CHECK(a.core.call(callsignOf("W1AW")));
        CHECK(runUntil(a, b, air, 200.0, kQuiet, [&] {
                  return a.count(StationEventKind::FileSent) == k &&
                         b.count(StationEventKind::Disconnected) == k;
              }) > 0.0);
        CHECK(a.count(StationEventKind::FileSent) == k);
    }
    CHECK(b.count(StationEventKind::FileReceived) == 4);  // the queue holds four
    std::vector<std::uint8_t> received;
    for (std::size_t k = 0; k < 4; ++k)
        CHECK(b.core.takeFile(received) && received == files[k]);
    (void)runUntil(a, b, air, 1.0, kQuiet, [] { return false; });
    CHECK(b.count(StationEventKind::FileReceived) == 5);
    CHECK(b.core.takeFile(received) && received == files[4]);
    CHECK(!b.core.takeFile(received));
}

ULTRA_TEST(aSenderNeverAnsweredFailsWhenItsSendsRunOut) {
    // Codex on 90b2681a, fa270e85: once the call is up, nothing from B reaches A. A's first frame
    // goes in exactly kMaxSends bursts at the bottom rung (no rung below to step down to), then
    // planning finds its sends spent: one failure and one Disconnect, before link loss could fire.
    Station a(settingsFor("VE2ABC", 5));
    Station b(settingsFor("W1AW", 6));
    Air air{0, 41, 42};
    CHECK(a.core.sendFile(fileOf(100, 9)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, kQuiet, [&] { return a.saw(StationEventKind::Connected); }) >
          0.0);
    a.deaf_to_peer = true;
    CHECK(runUntil(a, b, air, 400.0, kQuiet, [&] {
              return a.saw(StationEventKind::TransferFailed) &&
                     a.saw(StationEventKind::Disconnected);
          }) > 0.0);
    const SampleTime connected = a.timeOf(StationEventKind::Connected);
    const SampleTime failed = a.timeOf(StationEventKind::TransferFailed);
    // In this one clean handshake every key-down between them is a DATA burst.
    const auto bursts = std::count_if(a.sent_at.begin(), a.sent_at.end(), [&](SampleTime end) {
        return end > connected && end <= failed;
    });
    CHECK(bursts == kMaxSends);
    CHECK(a.count(StationEventKind::AckHeard) == kMaxSends && a.answered == 0);
    CHECK(a.count(StationEventKind::TransferFailed) == 1);
    CHECK(a.count(StationEventKind::Disconnected) == 1 && !a.saw(StationEventKind::FileSent));
    // Link loss cannot fire before 180 s of air past B's ConnectAck (A's last evidence).
    CHECK(failed > 0 && failed < kLinkLost);
}

// A's Disconnect (its last transmission) must not start while B is deaf after its last one: B
// announced a 2 s recovery (Codex on 90b2681a, 2af05a14).
void checkDisconnectWaitsForB(const Station& a, const Station& b, SampleTime b_deaf) {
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

StationSettings slowToHear(const char* callsign, std::uint64_t seed) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.keying.rx_recovery = 96000;  // 2 s: a radio slow back to receive
    return settings;
}

ULTRA_TEST(theFinalDisconnectWaitsForTheAckersRecovery) {
    Station a(settingsFor("VE2ABC", 7));
    Station b(slowToHear("W1AW", 8));
    CHECK(a.core.sendFile(fileOf(150, 3)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(run(a, b, 400.0) > 0.0);
    CHECK(a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::FileReceived));
    checkDisconnectWaitsForB(a, b, audio::deafAfterBound(b.keying, kPeriod));
}

ULTRA_TEST(anOperatorHangUpMidTransferWaitsForTheAckersRecovery) {
    // The hang-up comes as B's first ACK leaves the air, its window still open at A.
    Station a(settingsFor("VE2ABC", 7));
    Station b(slowToHear("W1AW", 8));
    Air air{0, 11, 22};
    CHECK(a.core.sendFile(fileOf(400, 3)));
    CHECK(a.core.call(callsignOf("W1AW")));
    // B keys its ConnectAck, then its first ACK.
    CHECK(runUntil(a, b, air, 200.0, kQuiet, [&] { return b.sent >= 2; }) > 0.0);
    CHECK(a.core.hangUp());
    (void)runUntil(a, b, air, 200.0, kQuiet, [&] { return a.saw(StationEventKind::Disconnected); });
    (void)runUntil(a, b, air, 10.0, kQuiet, [] { return false; });  // the Disconnect on the air
    CHECK(!a.saw(StationEventKind::FileSent));
    checkDisconnectWaitsForB(a, b, audio::deafAfterBound(b.keying, kPeriod));
}

ULTRA_TEST(aHangUpAndRedialInTheFinalAcksStepLeaveTheNewCallAlone) {
    // Codex on 90b2681a: the final ACK's result is due in the step that also carries a hang-up and
    // a call to C. The same transfer run twice, identically: the first finds the period.
    const auto transfer = [](Station& a) {
        CHECK(a.core.sendFile(fileOf(150, 4)));
        CHECK(a.core.call(callsignOf("W1AW")));
    };
    SampleTime decided = -1;
    {
        Station a(settingsFor("VE2ABC", 9));
        Station b(settingsFor("W1AW", 10));
        Air air{0, 51, 52};
        transfer(a);
        while (!a.saw(StationEventKind::FileSent) && air.at < 200 * 48000)
            step(a, b, air, kQuiet);
        CHECK(a.saw(StationEventKind::FileSent));
        decided = air.at - static_cast<SampleTime>(kPeriod);  // the period that reported it
    }
    Station a(settingsFor("VE2ABC", 9));
    Station b(settingsFor("W1AW", 10));
    Air air{0, 51, 52};
    transfer(a);
    while (air.at < decided)
        step(a, b, air, kQuiet);
    CHECK(air.at == decided && !a.saw(StationEventKind::FileSent));
    const int sent_before = a.sent;
    CHECK(a.core.hangUp());
    CHECK(a.core.call(callsignOf("K1ABC")));
    (void)runUntil(a, b, air, 30.0, kQuiet, [] { return false; });
    const wire::StationHash c = wire::hashCallsign(callsignOf("K1ABC"));
    for (std::size_t i = 0; i < a.events.size(); ++i)
        CHECK(a.peers[i] != c || a.events[i] == StationEventKind::Calling);
    CHECK(a.count(StationEventKind::Calling) == 2 && a.count(StationEventKind::Disconnected) == 1);
    CHECK(a.events.back() == StationEventKind::Calling && a.peers.back() == c);
    CHECK(a.sent >= sent_before + 2);  // B's Disconnect, then C's Connect, on the air
    // Nothing of B's transfer after the redial.
    const auto redial = std::find(a.events.rbegin(), a.events.rend(), StationEventKind::Calling);
    CHECK(std::none_of(a.events.rbegin(), redial, [](StationEventKind kind) {
        return kind == StationEventKind::FileSent || kind == StationEventKind::TransferFailed;
    }));
}

ULTRA_TEST(anAnswerersLinkTimerRunsFromTheLatestAcceptedConnect) {
    // Codex on 90b2681a: A never hears B's ConnectAck and keeps calling; B answers each retry of
    // the call. B's call ends 180 s after the latest retry, not the first, and as no DATA came it
    // reports no failed transfer.
    Station a(settingsFor("VE2ABC", 11));
    Station b(settingsFor("W1AW", 12));
    Air air{0, 61, 62};
    a.deaf_to_peer = true;
    CHECK(a.core.call(callsignOf("W1AW")));
    (void)runUntil(a, b, air, 900.0, kQuiet, [&] {
        return a.saw(StationEventKind::CallFailed) && b.saw(StationEventKind::Disconnected);
    });
    CHECK(a.saw(StationEventKind::CallFailed) && b.saw(StationEventKind::Disconnected));
    const std::vector<std::pair<SampleTime, SampleTime>> calls = transmissions(a);
    CHECK(calls.size() >= 3);
    if (calls.size() < 3) return;
    // The last retry B heard before its call ended.
    const SampleTime ended = b.timeOf(StationEventKind::Disconnected);
    SampleTime latest = -1;
    for (const auto& span : calls)
        if (span.first < ended) latest = span.first;
    CHECK(ended > calls[1].first + kLinkLost);  // the first's timer would have ended it earlier
    CHECK(ended > latest + kLinkLost && ended < latest + kLinkLost + 5 * 48000);
    CHECK(!b.saw(StationEventKind::TransferFailed));
}

ULTRA_TEST(aHangUpWhileABurstIsOnTheAirWaitsForItsAnswer) {
    // Codex on f6541dd6: the operator hangs up while A's first DATA burst is on the air, its end
    // not yet reported. The Disconnect is held for that report, then waits for B's latest possible
    // ACK and its 2 s recovery: it never keys into B's answer.
    Station a(settingsFor("VE2ABC", 7));
    Station b(slowToHear("W1AW", 8));
    Air air{0, 71, 72};
    CHECK(a.core.sendFile(fileOf(400, 3)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, kQuiet, [&] { return a.saw(StationEventKind::Connected); }) >
          0.0);
    const int sent = a.sent;
    // Halfway into the burst: A's transmitter has carried it for a second, unreported.
    SampleTime keyed = 0;
    while (keyed < 48000 && air.at < 120 * 48000) {
        step(a, b, air, kQuiet);
        keyed = a.airAt(air.at - 1) != 0.0F ? keyed + static_cast<SampleTime>(kPeriod) : keyed;
    }
    CHECK(keyed >= 48000 && a.sent == sent);
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, 120.0, kQuiet, [&] {
              return a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    (void)runUntil(a, b, air, 5.0, kQuiet, [] { return false; });
    checkDisconnectWaitsForB(a, b, audio::deafAfterBound(b.keying, kPeriod));
    // B heard the Disconnect: its call ended long before its link-lost timer could end it.
    CHECK(b.timeOf(StationEventKind::Disconnected) <
          a.timeOf(StationEventKind::Connected) + kLinkLost);
}

}  // namespace ultra::engine
