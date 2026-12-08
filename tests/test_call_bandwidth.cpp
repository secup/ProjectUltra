// Call bandwidth (BUG-STICKY-NARROWBAND-DETECTION): the bandwidth a station answers on is a property
// of the CALL - decided by the chirp of the PING (or handshake frame) it heard - not of the station.
// One genuine 500 Hz caller made every later PING read narrowband until restart: the decoder's
// detected bandwidth could go NARROW but never back, the encoder's narrowband control frames were
// switched on per narrowband PING and never off, and the idle decoder kept the narrowband MC-DPSK
// waveform, whose search finds no wideband chirp (the deafness of BUG-FALSE-NARROWBAND-LOCK).
//
// Three stations stand in for a busy channel, each frame built by its own ModemEngine in the state
// that sends it: a 500 Hz caller (narrowband control, as the operator's 500 Hz selection sets it), a
// wideband caller, and the answering station under test - a bare ModemEngine (the PONG / CONNECT_ACK
// it would key) and a StationCore station (ModemEngine + ProtocolEngine, the GUI's and the TNC's
// shared core) that answers on its own.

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
void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what);
    if (!ok) ++failures;
}

constexpr size_t kFs = 48000;
constexpr size_t kChunk = 960;  // 20 ms, the GUI's receive cadence

// A burst on the air: 0.5 s before it, `tail_s` after it, a faint noise floor under all of it, heard
// at the receiving operator's audio gain (INV-RX-LEVEL-001: no receive decision reads a level).
std::vector<float> onAir(const std::vector<float>& burst, uint32_t seed, double tail_s = 3.0,
                         double rx_gain_db = 0.0) {
    std::vector<float> air(kFs / 2, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.resize(air.size() + static_cast<size_t>(tail_s * kFs), 0.0f);
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, 1e-3);
    const float gain = static_cast<float>(std::pow(10.0, rx_gain_db / 20.0));
    for (auto& v : air) v = gain * (v + static_cast<float>(noise(rng)));
    return air;
}

// The audio thread and the protocol tick, 20 ms at a time.
void hear(ModemEngine& rx, const std::vector<float>& air, protocol::ProtocolEngine* protocol = nullptr,
          StationCore* core = nullptr) {
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
        if (protocol) protocol->tick(static_cast<uint32_t>(kChunk * 1000 / kFs));
        if (core) core->tick();
    }
}

// The share of a burst's energy inside 1100-1900 Hz: the 500 Hz profile (chirp 1250-1750 Hz,
// carriers 1289-1711 Hz) keeps nearly all of it there, the wideband one (chirp 300-2700 Hz) a third.
// Measured on the audio itself, independently of any decoder.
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

// A fresh station that hears the burst: did its decoder take it as a narrowband chirp?
struct Probe {
    int pings = 0;
    bool narrow = false;
};
Probe heardByFreshStation(const std::vector<float>& burst, uint32_t seed) {
    ModemEngine rx;
    rx.setLogPrefix("PROBE");
    rx.setSynchronousMode(true);
    Probe p;
    rx.setPingReceivedCallback([&](float) {
        ++p.pings;
        p.narrow = rx.isNarrowbandDetected();
    });
    hear(rx, onAir(burst, seed));
    return p;
}

std::vector<float> narrowPing() {
    ModemEngine caller;
    caller.setLogPrefix("NARROW");
    caller.setNarrowbandControl(true);  // the operator's 500 Hz selection
    return caller.transmitPing();
}

std::vector<float> widePing() {
    ModemEngine caller;
    caller.setLogPrefix("WIDE");
    return caller.transmitPing();
}

Bytes connectFrom(const std::string& from) {
    return v2::ConnectFrame::makeConnect(from, "BRAVO",
                                         protocol::ModeCapabilities::ALL | protocol::ModeCapabilities::PHY_MASK_V1,
                                         static_cast<uint8_t>(WaveformMode::AUTO))
        .serialize();
}

std::vector<float> connectBurst(const std::string& from, bool narrowband) {
    ModemEngine caller;
    caller.setLogPrefix(from);
    caller.setNarrowbandControl(narrowband);
    return caller.transmit(connectFrom(from));
}

Bytes connectAckTo(const std::string& to) {
    return v2::ConnectFrame::makeConnectAck("BRAVO", to,
                                            static_cast<uint8_t>(WaveformMode::OFDM_CHIRP),
                                            Modulation::QPSK, CodeRate::R1_2, 20.0f, 0.1f, 4)
        .serialize();
}

// The answering engine: a narrowband PING, then a wideband one. Each PONG follows its PING.
void narrowThenWidePing(const std::vector<float>& nping, const std::vector<float>& wping,
                        double rx_gain_db) {
    std::printf("-- receive gain %+.0f dB\n", rx_gain_db);
    ModemEngine b;
    b.setLogPrefix("BRAVO");
    b.setLocalCallsign("BRAVO");
    b.setSynchronousMode(true);
    int pings = 0;
    bool last_narrow = false;
    b.setPingReceivedCallback([&](float) {
        ++pings;
        last_narrow = b.isNarrowbandDetected();
    });

    hear(b, onAir(nping, 11, 3.0, rx_gain_db));
    check(pings == 1 && last_narrow, "engine: the 500 Hz PING is heard as narrowband");
    const auto pong1 = b.transmitPong();
    check(narrowAudio(pong1), "engine: the PONG to the 500 Hz caller is narrowband");

    hear(b, onAir(wping, 12, 3.0, rx_gain_db));
    check(pings == 2, "engine: the wideband PING after a 500 Hz call is heard (not deaf)");
    check(pings == 2 && !last_narrow, "engine: the wideband PING is heard as wideband");
    const auto pong2 = b.transmitPong();
    check(wideAudio(pong2), "engine: the PONG to the wideband caller is wideband");
    const Probe p = heardByFreshStation(pong2, 13);
    check(p.pings == 1 && !p.narrow, "engine: a fresh station hears that PONG as wideband");

    // And back: the bandwidth follows each call, both ways.
    hear(b, onAir(nping, 14, 3.0, rx_gain_db));
    check(pings == 3 && last_narrow, "engine: a third (500 Hz) PING is narrowband again");
    check(narrowAudio(b.transmitPong()), "engine: ... and answered narrowband");
}

// The answering engine: a 500 Hz session, its end, then a wideband caller's PING and CONNECT.
void narrowSessionThenWideCaller(const std::vector<float>& nping, const std::vector<float>& wping) {
    ModemEngine b;
    b.setLogPrefix("BRAVO");
    b.setLocalCallsign("BRAVO");
    b.setSynchronousMode(true);
    int pings = 0;
    bool last_narrow = false;
    b.setPingReceivedCallback([&](float) {
        ++pings;
        last_narrow = b.isNarrowbandDetected();
    });
    int connects = 0;
    b.setRawDataCallback([&](const Bytes& data, bool) {
        if (data.size() >= 3 && static_cast<v2::FrameType>(data[2]) == v2::FrameType::CONNECT) {
            ++connects;
        }
    });

    hear(b, onAir(nping, 21));
    check(pings == 1 && last_narrow, "session: the 500 Hz PING is heard as narrowband");
    // The 500 Hz session, then its end as StationCore drives it at DISCONNECTED.
    b.joinConnectedSession(WaveformMode::OFDM_NARROW, Modulation::QPSK, CodeRate::R1_2);
    b.setConnected(false);
    b.setWaveformMode(WaveformMode::OFDM_CHIRP);
    b.setConnectWaveform(WaveformMode::MC_DPSK);

    hear(b, onAir(wping, 22));
    check(pings == 2 && !last_narrow,
          "session: after a 500 Hz session ends, a wideband PING is heard as wideband");
    check(wideAudio(b.transmitPong()), "session: ... and answered with a wideband PONG");

    hear(b, onAir(connectBurst("CHARLY", false), 23, 4.0));
    check(connects == 1, "session: the wideband caller's CONNECT is decoded");
    const auto ack = b.transmit(connectAckTo("CHARLY"));
    check(wideAudio(ack), "session: the CONNECT_ACK to the wideband caller is wideband");
}

// The whole station (StationCore + ProtocolEngine): it answers on its own.
void stationAnswersEachCallOnItsBandwidth(const std::vector<float>& nping,
                                          const std::vector<float>& wping) {
    ModemEngine m;
    m.setLogPrefix("BRAVO");
    m.setLocalCallsign("BRAVO");
    m.setSynchronousMode(true);
    protocol::ConnectionConfig cfg;
    protocol::ProtocolEngine p(cfg);
    p.setLocalCallsign("BRAVO");
    StationCore core(m, p);

    std::vector<std::vector<float>> keyed;
    WaveformMode negotiated = WaveformMode::AUTO;
    StationFrontend fe;
    fe.queue_tx = [&](const std::vector<float>& samples, const char*, bool, bool) {
        keyed.push_back(samples);
        return true;
    };
    fe.tx_active = [] { return false; };
    fe.on_mode_negotiated = [&](WaveformMode mode) { negotiated = mode; };
    core.install(std::move(fe));

    // The 500 Hz call: PING -> PONG, CONNECT -> CONNECT_ACK, a 500 Hz session.
    hear(m, onAir(nping, 31), &p, &core);
    check(keyed.size() == 1 && narrowAudio(keyed.back()),
          "station: the 500 Hz PING is answered with a narrowband PONG");
    hear(m, onAir(connectBurst("ALPHA", true), 32, 6.0), &p, &core);
    check(keyed.size() == 2 && narrowAudio(keyed.back()),
          "station: the 500 Hz CONNECT is answered with a narrowband CONNECT_ACK");
    check(p.getState() == ConnectionState::CONNECTED && negotiated == WaveformMode::OFDM_NARROW,
          "station: the 500 Hz call becomes an OFDM_NARROW session");
    p.abort();
    check(p.getState() == ConnectionState::DISCONNECTED, "station: the 500 Hz session ends");

    // The next call is wideband: so is every answer to it, and its session.
    const size_t before = keyed.size();
    hear(m, onAir(wping, 33), &p, &core);
    check(keyed.size() == before + 1 && wideAudio(keyed.back()),
          "station: the next (wideband) PING is answered with a wideband PONG");
    hear(m, onAir(connectBurst("CHARLY", false), 34, 4.0), &p, &core);
    check(keyed.size() == before + 2 && wideAudio(keyed.back()),
          "station: the wideband CONNECT is answered with a wideband CONNECT_ACK");
    check(p.getState() == ConnectionState::CONNECTED && negotiated != WaveformMode::OFDM_NARROW,
          "station: the wideband call's session is not OFDM_NARROW");
    p.abort();
}

// A CONNECT retry stays on the call's bandwidth (BUG-NARROW-CONNECT-RETRY-WIDEBAND): the M-FSK
// handshake frame exists only on the wideband profile, and a 500 Hz caller's retry is the 500 Hz DBPSK
// CONNECT again - until 2026-12-06 it left as a wideband 16-FSK frame. Then the half-open responder:
// its CONNECT_ACK faded at the caller, which repeats its CONNECT; the station, already in the 500 Hz
// session, hears the retry and replays the ACK on 500 Hz.
void connectRetryStaysOnTheCallBandwidth() {
    ModemEngine narrow_caller;
    narrow_caller.setLogPrefix("ALPHA");
    narrow_caller.setNarrowbandControl(true);
    const auto first = narrow_caller.transmit(connectFrom("ALPHA"));
    const auto retry = narrow_caller.transmit(connectFrom("ALPHA"));
    check(narrowAudio(first), "retry: the 500 Hz caller's first CONNECT is narrowband");
    check(narrowAudio(retry) && retry.size() == first.size(),
          "retry: its CONNECT retry is the same 500 Hz DBPSK frame (no wideband 16-FSK frame)");

    ModemEngine wide_caller;
    wide_caller.setLogPrefix("CHARLY");
    (void)wide_caller.transmit(connectFrom("CHARLY"));
    check(wideAudio(wide_caller.transmit(connectFrom("CHARLY"))),
          "retry: a wideband caller's CONNECT retry (the 16-FSK frame) is wideband");

    ModemEngine m;
    m.setLogPrefix("BRAVO");
    m.setLocalCallsign("BRAVO");
    m.setSynchronousMode(true);
    protocol::ConnectionConfig cfg;
    protocol::ProtocolEngine p(cfg);
    p.setLocalCallsign("BRAVO");
    StationCore core(m, p);
    std::vector<std::vector<float>> keyed;
    WaveformMode negotiated = WaveformMode::AUTO;
    StationFrontend fe;
    fe.queue_tx = [&](const std::vector<float>& samples, const char*, bool, bool) {
        keyed.push_back(samples);
        return true;
    };
    fe.tx_active = [] { return false; };
    fe.on_mode_negotiated = [&](WaveformMode mode) { negotiated = mode; };
    core.install(std::move(fe));

    hear(m, onAir(narrowPing(), 41), &p, &core);
    hear(m, onAir(first, 42, 6.0), &p, &core);
    check(p.getState() == ConnectionState::CONNECTED && negotiated == WaveformMode::OFDM_NARROW &&
              !keyed.empty() && narrowAudio(keyed.back()),
          "retry: the station answers the first CONNECT on 500 Hz and enters the 500 Hz session");
    const size_t acks = keyed.size();
    hear(m, onAir(retry, 43, 6.0), &p, &core);
    check(keyed.size() == acks + 1 && narrowAudio(keyed.back()),
          "retry: the half-open 500 Hz station replays its CONNECT_ACK on 500 Hz");
    check(p.getState() == ConnectionState::CONNECTED && negotiated == WaveformMode::OFDM_NARROW,
          "retry: ... and stays in the 500 Hz session");
    p.abort();
}

}  // namespace

int main(int argc, char** argv) {
    // `test_call_bandwidth [part]`: one part (audio, gain, session, station, retry) - CTest runs one
    // per process (tests/CMakeLists.txt CallBandwidth_<part>): under ASan the whole file took
    // 716-981 s against its 1200 s guard (CI 2026-12-08).
    const std::string only = argc > 1 ? argv[1] : "";
    bool matched = only.empty();
    auto part = [&](const char* name) {
        const bool on = only.empty() || only == name;
        matched = matched || on;
        return on;
    };
    const bool audio = part("audio"), gain = part("gain"), session = part("session"),
               station = part("station"), retry = part("retry");
    if (!matched) {
        std::printf("no part named \"%s\"\n", only.c_str());
        return 2;
    }
    const auto nping = narrowPing();
    const auto wping = widePing();
    // The audio measure itself, on the two callers' PINGs.
    if (audio) {
        check(narrowAudio(nping), "the 500 Hz caller's PING is narrowband audio");
        check(wideAudio(wping), "the wideband caller's PING is wideband audio");
    }
    if (gain) {
        for (const double rx_gain_db : {-40.0, 0.0, 10.0}) narrowThenWidePing(nping, wping, rx_gain_db);
    }
    if (session) narrowSessionThenWideCaller(nping, wping);
    if (station) stationAnswersEachCallOnItsBandwidth(nping, wping);
    if (retry) connectRetryStaysOnTheCallBandwidth();

    std::printf("%s\n", failures == 0 ? "CallBandwidth: PASS" : "CallBandwidth: FAIL");
    return failures == 0 ? 0 : 1;
}
