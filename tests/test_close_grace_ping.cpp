// The close grace hears PINGs (BUG-DISCONNECT-GRACE-DEAF-TO-PING, INV-CLOSE-GRACE-PING-001).
//
// After the peer's DISCONNECT a station stays in the session for a grace, so that a peer which missed
// the DISCONNECT ACK can repeat its DISCONNECT and be answered. Its receiver stayed on the session's
// waveform in control-only receive, where no PING is ever detected, so a caller that redialled at once
// - a mail client connects once per exchange - waited the whole grace (24 s wideband, ~70 s after a
// 500 Hz session) plus a PING retry. A PING says its sender is idle (a peer still owed the ACK repeats
// DISCONNECT, it does not call): the station now hears PINGs during the grace too, ends the grace on
// one and answers it like any idle PING, on the PING's own bandwidth, while a repeated DISCONNECT is
// still re-acknowledged.
//
// A StationCore station (ModemEngine + ProtocolEngine, the GUI's and the TNC's shared core) answers a
// wideband or a 500 Hz caller; every frame it hears is built by the caller's own ModemEngine in the
// state that sends it. Then the bench half: the peer's repeated DISCONNECT (wideband OFDM, 500 Hz OFDM,
// MC-DPSK) at low SNR never ends a grace, though an idle decoder calls a wideband OFDM anchor a PING
// there (its LTS test has no power): only a PING whose payload absence is proven ends it.

#include "gui/modem/modem_engine.hpp"
#include "gui/modem/station_core.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/protocol_engine.hpp"
#include "ultra/dsp.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
using protocol::ConnectionState;
using protocol::WaveformMode;

namespace {

int failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

constexpr size_t kFs = 48000;
constexpr size_t kChunk = 960;  // 20 ms, the GUI's receive cadence

// A burst on the air: 0.5 s before it, `tail_s` after it, a faint noise floor under all of it.
std::vector<float> onAir(const std::vector<float>& burst, uint32_t seed, double tail_s = 3.0) {
    std::vector<float> air(kFs / 2, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.resize(air.size() + static_cast<size_t>(tail_s * kFs), 0.0f);
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(noise(rng));
    return air;
}

// The share of a burst's energy inside 1100-1900 Hz: the 500 Hz profile keeps nearly all of it there,
// the wideband one a third. Measured on the audio itself, independently of any decoder.
double narrowShare(const std::vector<float>& s) {
    FIRFilter band = FIRFilter::bandpass(401, 1100.0f, 1900.0f, static_cast<float>(kFs));
    double in = 0.0, total = 0.0;
    for (float x : s) {
        const float y = band.process(x);
        in += static_cast<double>(y) * y;
        total += static_cast<double>(x) * x;
    }
    return total > 0.0 ? in / total : 0.0;
}
bool narrowAudio(const std::vector<float>& s) { return !s.empty() && narrowShare(s) > 0.8; }
bool wideAudio(const std::vector<float>& s) { return !s.empty() && narrowShare(s) < 0.6; }

std::vector<float> pingFrom(bool narrowband) {
    ModemEngine caller;
    caller.setLogPrefix(narrowband ? "ALPHA-500" : "ALPHA");
    caller.setNarrowbandControl(narrowband);  // the operator's 500 Hz selection
    return caller.transmitPing();
}

std::vector<float> connectFrom(bool narrowband) {
    ModemEngine caller;
    caller.setLogPrefix(narrowband ? "ALPHA-500" : "ALPHA");
    caller.setNarrowbandControl(narrowband);
    return caller.transmit(v2::ConnectFrame::makeConnect(
                               "ALPHA", "BRAVO",
                               protocol::ModeCapabilities::ALL | protocol::ModeCapabilities::PHY_MASK_V1,
                               static_cast<uint8_t>(WaveformMode::AUTO))
                               .serialize());
}

// The peer's DISCONNECT as the closer keys it: a fresh engine in the session (a close goes behind the
// full anchor, as every DISCONNECT copy does).
std::vector<float> disconnectFrom(WaveformMode session) {
    ModemEngine closer;
    closer.setLogPrefix("ALPHA-close");
    closer.setLocalCallsign("ALPHA");
    closer.joinConnectedSession(session, Modulation::QPSK, CodeRate::R1_2);
    return closer.transmit(v2::ControlFrame::makeDisconnect("ALPHA", "BRAVO").serialize());
}

struct Keyed {
    std::vector<float> audio;
    std::string context;
    bool disconnect_control = false;
};

// The answering station: StationCore over its own ModemEngine and ProtocolEngine, as ultra_gui and
// ultra_tnc run it; its transmitter records what it keys.
struct Station {
    ModemEngine m;
    protocol::ProtocolEngine p;
    StationCore core;
    std::vector<Keyed> keyed;
    WaveformMode negotiated = WaveformMode::AUTO;

    Station() : core(m, p) {
        m.setLogPrefix("BRAVO");
        m.setLocalCallsign("BRAVO");
        m.setSynchronousMode(true);
        p.setLocalCallsign("BRAVO");
        StationFrontend fe;
        fe.queue_tx = [this](const std::vector<float>& samples, const char* context, bool,
                             bool disconnect_control) {
            keyed.push_back({samples, context ? context : "", disconnect_control});
            return true;
        };
        fe.tx_active = [] { return false; };
        fe.on_mode_negotiated = [this](WaveformMode mode) { negotiated = mode; };
        core.install(std::move(fe));
    }

    // The audio thread, the protocol tick and the station tick, 20 ms at a time.
    void hear(const std::vector<float>& air) {
        for (size_t i = 0; i < air.size(); i += kChunk) {
            m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
            m.processRxBuffer();
            p.tick(static_cast<uint32_t>(kChunk * 1000 / kFs));
            core.tick();
        }
    }
    void quiet(double seconds, uint32_t seed) { hear(onAir({}, seed, seconds)); }

    size_t count(bool (*match)(const Keyed&)) const {
        size_t n = 0;
        for (const auto& k : keyed) n += match(k) ? 1 : 0;
        return n;
    }
    static bool isCloseAck(const Keyed& k) { return k.disconnect_control; }
    static bool isPong(const Keyed& k) { return k.context == "PONG audio"; }
    const Keyed* lastPong() const {
        for (auto it = keyed.rbegin(); it != keyed.rend(); ++it) {
            if (isPong(*it)) return &*it;
        }
        return nullptr;
    }
};

// One call: PING -> PONG, CONNECT -> CONNECT_ACK, a session on the call's bandwidth.
bool answerCall(Station& b, bool narrowband, uint32_t seed, const std::string& tag) {
    const size_t before = b.keyed.size();
    b.hear(onAir(pingFrom(narrowband), seed));
    const Keyed* pong = b.lastPong();
    check(b.keyed.size() == before + 1 && pong != nullptr &&
              (narrowband ? narrowAudio(pong->audio) : wideAudio(pong->audio)),
          tag + ": the PING is answered with a " + (narrowband ? "narrowband" : "wideband") + " PONG");
    b.hear(onAir(connectFrom(narrowband), seed + 1, 6.0));
    const bool connected = b.p.getState() == ConnectionState::CONNECTED;
    const bool on_band = narrowband ? b.negotiated == WaveformMode::OFDM_NARROW
                                    : b.negotiated == WaveformMode::OFDM_CHIRP;
    check(connected && on_band, tag + ": the CONNECT becomes a session on " +
                                    (narrowband ? "OFDM_NARROW" : "OFDM_CHIRP"));
    return connected && on_band;
}

// A session on `session_narrow`'s bandwidth, the peer's DISCONNECT, a repeated DISCONNECT inside the
// grace, then a caller's PING on `caller_narrow`'s bandwidth and its CONNECT.
void graceAnswersPing(bool session_narrow, bool caller_narrow, uint32_t seed) {
    const std::string tag = std::string(session_narrow ? "500 Hz" : "wideband") + " session, " +
                            (caller_narrow ? "500 Hz" : "wideband") + " caller";
    std::printf("-- %s\n", tag.c_str());
    Station b;
    if (!answerCall(b, session_narrow, seed, tag)) return;
    const WaveformMode session = session_narrow ? WaveformMode::OFDM_NARROW : WaveformMode::OFDM_CHIRP;
    const auto disc = disconnectFrom(session);

    // The peer closes: acknowledged, and the grace starts with the idle receiver beside the session's.
    b.hear(onAir(disc, seed + 2));
    check(b.p.peerClosedGraceActive() && b.count(Station::isCloseAck) >= 1,
          tag + ": the peer's DISCONNECT is acknowledged and the grace runs");
    check(b.m.closeGraceReceiveActive(), tag + ": the idle receiver runs during the grace");
    const Keyed* first_ack = nullptr;
    for (const auto& k : b.keyed) {
        if (Station::isCloseAck(k)) {
            first_ack = &k;
            break;
        }
    }
    check(first_ack != nullptr &&
              (session_narrow ? narrowAudio(first_ack->audio) : wideAudio(first_ack->audio)),
          tag + ": the DISCONNECT ACK goes on the session's bandwidth");

    // The proactive copies run out; then the peer, which missed them all, repeats its DISCONNECT.
    b.quiet(6.0, seed + 3);
    const size_t acks_before = b.count(Station::isCloseAck);
    b.hear(onAir(disc, seed + 4, 0.5));
    check(b.count(Station::isCloseAck) == acks_before + 1 && b.p.peerClosedGraceActive(),
          tag + ": a repeated DISCONNECT in the grace is re-acknowledged, and the grace runs on "
                "(its anchor is not taken for a PING)");
    b.quiet(1.0, seed + 5);

    // A caller's PING: the grace ends at once and the PING is answered on its own bandwidth.
    const size_t pongs_before = b.count(Station::isPong);
    b.hear(onAir(pingFrom(caller_narrow), seed + 6));
    check(b.p.getState() == ConnectionState::DISCONNECTED && !b.p.closeGraceActive(),
          tag + ": the PING ends the grace");
    check(!b.m.closeGraceReceiveActive(), tag + ": the idle receiver stops with the grace");
    const Keyed* pong = b.lastPong();
    check(b.count(Station::isPong) == pongs_before + 1 && pong != nullptr &&
              (caller_narrow ? narrowAudio(pong->audio) : wideAudio(pong->audio)),
          tag + ": the PING is answered with a " + (caller_narrow ? "narrowband" : "wideband") +
              " PONG");

    // The caller's CONNECT: a new session on the caller's bandwidth.
    b.hear(onAir(connectFrom(caller_narrow), seed + 7, 6.0));
    const WaveformMode want = caller_narrow ? WaveformMode::OFDM_NARROW : WaveformMode::OFDM_CHIRP;
    check(b.p.getState() == ConnectionState::CONNECTED && b.negotiated == want,
          tag + ": the caller's CONNECT becomes a session on its bandwidth");
    b.p.abort();
}

// White noise for an in-band (50-2950 Hz) SNR over the burst's own in-band power.
std::vector<float> withNoise(const std::vector<float>& burst, double snr_db, uint32_t seed) {
    FIRFilter band = FIRFilter::bandpass(201, 50.0f, 2950.0f, static_cast<float>(kFs));
    double p = 0.0;
    size_t n = 0;
    for (float x : burst) {
        const float y = band.process(x);
        if (x != 0.0f) {
            p += static_cast<double>(y) * y;
            ++n;
        }
    }
    const double inband_signal = n ? p / static_cast<double>(n) : 0.0;
    const double inband_noise = inband_signal / std::pow(10.0, snr_db / 10.0);
    const double sigma = std::sqrt(inband_noise * (kFs / 2.0) / 2900.0);
    std::vector<float> air(kFs / 2, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.resize(air.size() + 3 * kFs, 0.0f);
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, sigma);
    for (auto& v : air) v += static_cast<float>(noise(rng));
    return air;
}

// What the grace's idle receiver makes of a frame at low SNR, against an idle station's verdict on the
// same audio: `gate` counts the PINGs that would end a grace, `idle` the PINGs an idle station calls.
struct Verdicts {
    int idle = 0;
    int gate = 0;
};
Verdicts graceVerdicts(const std::vector<float>& burst, double snr_db, int trials, uint32_t seed) {
    Verdicts v;
    for (int t = 0; t < trials; ++t) {
        ModemEngine rx;
        rx.setLogPrefix("BENCH");
        rx.setSynchronousMode(true);
        rx.setPingReceivedCallback([&](float) { ++v.idle; });
        rx.setCloseGracePingGate([&] {
            ++v.gate;
            return false;  // count only; the primary's own idle verdict stays separate
        });
        rx.setCloseGraceReceive(true);
        const auto air = withNoise(burst, snr_db, seed + static_cast<uint32_t>(t));
        for (size_t i = 0; i < air.size(); i += kChunk) {
            rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
            rx.processRxBuffer();
        }
    }
    return v;
}

void repeatedDisconnectNeverEndsAGrace() {
    std::printf("-- the peer's repeated DISCONNECT at low SNR, heard by the grace's idle receiver\n");
    struct Frame {
        const char* name;
        std::vector<float> audio;
    };
    const std::vector<Frame> frames = {
        {"wideband OFDM DISCONNECT", disconnectFrom(WaveformMode::OFDM_CHIRP)},
        {"500 Hz OFDM DISCONNECT", disconnectFrom(WaveformMode::OFDM_NARROW)},
        {"MC-DPSK DISCONNECT", disconnectFrom(WaveformMode::MC_DPSK)},
    };
    constexpr int kTrials = 8;
    for (const auto& f : frames) {
        for (const double snr : {-3.0, 0.0, 3.0, 6.0}) {
            const Verdicts v = graceVerdicts(f.audio, snr, kTrials, 700u + static_cast<uint32_t>(snr * 10));
            std::printf("   %-26s %+4.0f dB: idle station PINGs %d/%d, grace-ending PINGs %d/%d\n", f.name,
                        snr, v.idle, kTrials, v.gate, kTrials);
            char what[160];
            std::snprintf(what, sizeof(what), "%s at %+.0f dB never ends a grace", f.name, snr);
            check(v.gate == 0, what);
        }
    }
    // And a real PING ends one: always at 10 dB; the rate below is the reach of the proof.
    const auto wping = pingFrom(false);
    const auto nping = pingFrom(true);
    for (const double snr : {10.0, 3.0, 0.0, -3.0}) {
        const Verdicts w = graceVerdicts(wping, snr, kTrials, 900u + static_cast<uint32_t>(snr * 10));
        const Verdicts n = graceVerdicts(nping, snr, kTrials, 950u + static_cast<uint32_t>(snr * 10));
        std::printf("   PING %+4.0f dB: wideband grace-ending %d/%d (idle %d), 500 Hz %d/%d (idle %d)\n",
                    snr, w.gate, kTrials, w.idle, n.gate, kTrials, n.idle);
        if (snr >= 10.0) {
            check(w.gate == kTrials && n.gate == kTrials,
                  "a PING at 10 dB ends a grace, wideband and 500 Hz alike");
        }
    }
}

}  // namespace

// Two CTest entries: the station half (CloseGracePing) and, with --bench, the Monte-Carlo bench
// (CloseGracePingBench, 160 fresh receivers: label "slow", 26 min under ASan).
int main(int argc, char** argv) {
    const bool bench = argc > 1 && std::string(argv[1]) == "--bench";
    if (bench) {
        repeatedDisconnectNeverEndsAGrace();
    } else {
        graceAnswersPing(/*session_narrow=*/false, /*caller_narrow=*/false, 100);
        graceAnswersPing(/*session_narrow=*/false, /*caller_narrow=*/true, 200);
        graceAnswersPing(/*session_narrow=*/true, /*caller_narrow=*/false, 300);
    }
    const char* name = bench ? "CloseGracePingBench" : "CloseGracePing";
    std::printf("%s: %s\n", name, failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}
