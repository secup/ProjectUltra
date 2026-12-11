// The close grace hears calls (BUG-DISCONNECT-GRACE-DEAF-TO-PING, INV-CLOSE-GRACE-CALL-001).
//
// After the peer's DISCONNECT a station stays in the session for a grace, so that a peer which missed
// the DISCONNECT ACK can repeat its DISCONNECT and be answered. Its receiver stayed on the session's
// waveform in control-only receive, where no call is ever detected, so a caller that redialled at once
// - a mail client connects once per exchange - waited the whole grace (24 s wideband, ~70 s after a
// 500 Hz session) plus a retry. A call says its sender is idle (a peer still owed the ACK repeats
// DISCONNECT, it does not call): the station hears calls during the grace too, ends the grace on a
// CRC-verified CONNECT addressed to it and answers it like any idle CONNECT, on the CONNECT's own
// bandwidth, while a repeated DISCONNECT is still re-acknowledged and a CONNECT to another station
// changes nothing. (Until 2026-12-10 a PING opened the call; its payload-absence verdict needed a
// Monte-Carlo bench to show the peer's DISCONNECT could not pass for one. A CONNECT carries its CRC
// and its destination, so that bench is gone with the PING.)
//
// A StationCore station (ModemEngine + ProtocolEngine, the GUI's and the TNC's shared core) answers a
// wideband or a 500 Hz caller; every frame it hears is built by the caller's own ModemEngine in the
// state that sends it.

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

std::vector<float> connectFrom(bool narrowband, const char* to = "BRAVO", const char* from = "ALPHA") {
    ModemEngine caller;
    caller.setLogPrefix(narrowband ? "ALPHA-500" : "ALPHA");
    caller.setNarrowbandControl(narrowband);  // the operator's 500 Hz selection
    return caller.transmit(v2::ConnectFrame::makeConnect(
                               from, to,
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
    // The fading reading each CONNECT reached the protocol with (NaN: unmeasured), in order.
    std::vector<float> connect_fading;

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
        ModemProtocolFrontendHooks hooks;
        hooks.before_rx_data = [this](const Bytes& data, float, float fading, SNRSource, bool, float) {
            const auto h = v2::parseHeader(data);
            if (h.valid && h.type == v2::FrameType::CONNECT) connect_fading.push_back(fading);
        };
        core.install(std::move(fe), std::move(hooks));
    }

    // The audio thread and the station tick (which ticks the protocol by the audio fed), 20 ms at a time.
    void hear(const std::vector<float>& air) {
        for (size_t i = 0; i < air.size(); i += kChunk) {
            m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
            m.processRxBuffer();
            core.tick();  // ticks the protocol on the station clock (the audio fed)
        }
    }
    void quiet(double seconds, uint32_t seed) { hear(onAir({}, seed, seconds)); }

    size_t count(bool (*match)(const Keyed&)) const {
        size_t n = 0;
        for (const auto& k : keyed) n += match(k) ? 1 : 0;
        return n;
    }
    static bool isCloseAck(const Keyed& k) { return k.disconnect_control; }
    // What the station keyed after the first `from` transmissions, its close's ACK copies left out
    // (the grace repeats them on its own clock, whatever else is on the air).
    std::vector<const Keyed*> answersSince(size_t from) const {
        std::vector<const Keyed*> out;
        for (size_t i = from; i < keyed.size(); ++i) {
            if (!isCloseAck(keyed[i])) out.push_back(&keyed[i]);
        }
        return out;
    }
};

// One call: CONNECT -> CONNECT_ACK on the call's bandwidth, a session on it.
bool answerCall(Station& b, bool narrowband, uint32_t seed, const std::string& tag) {
    const size_t before = b.keyed.size();
    b.hear(onAir(connectFrom(narrowband), seed + 1, 6.0));
    check(b.keyed.size() == before + 1 &&
              (narrowband ? narrowAudio(b.keyed.back().audio) : wideAudio(b.keyed.back().audio)),
          tag + ": the CONNECT is answered with a " + (narrowband ? "narrowband" : "wideband") +
              " CONNECT_ACK");
    check(!b.connect_fading.empty() && std::isfinite(b.connect_fading.back()),
          tag + ": the CONNECT reaches the protocol with its fading reading");
    const bool connected = b.p.getState() == ConnectionState::CONNECTED;
    const bool on_band = narrowband ? b.negotiated == WaveformMode::OFDM_NARROW
                                    : b.negotiated == WaveformMode::OFDM_CHIRP;
    check(connected && on_band, tag + ": the CONNECT becomes a session on " +
                                    (narrowband ? "OFDM_NARROW" : "OFDM_CHIRP"));
    return connected && on_band;
}

// A session on `session_narrow`'s bandwidth, the peer's DISCONNECT, a repeated DISCONNECT inside the
// grace, a CONNECT to another station, then a caller's CONNECT on `caller_narrow`'s bandwidth.
void graceAnswersCall(bool session_narrow, bool caller_narrow, uint32_t seed) {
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
          tag + ": a repeated DISCONNECT in the grace is re-acknowledged, and the grace runs on");
    b.quiet(0.5, seed + 5);

    // A third station calls a fourth: nothing changes here (a PING was every idle station's to
    // answer, BUG-PING-ANSWERED-BY-ANY-STATION). Short tails: two 500 Hz CONNECTs (~9 s each) must
    // both land inside a wideband session's 23.6 s grace.
    const size_t keyed_before = b.keyed.size();
    b.hear(onAir(connectFrom(caller_narrow, "DELTA", "CHARLY"), seed + 6, 1.0));
    check(b.p.peerClosedGraceActive() && b.answersSince(keyed_before).empty(),
          tag + ": a CONNECT to another station neither ends the grace nor is answered");

    // The caller's CONNECT: the grace ends at once and the CONNECT is answered on its own bandwidth,
    // a new session on the caller's bandwidth.
    const size_t before_call = b.keyed.size();
    const size_t connects_before = b.connect_fading.size();
    b.hear(onAir(connectFrom(caller_narrow), seed + 7, 6.0));
    // The idle receiver decoded it: it reaches the protocol with that decoder's fading reading, not
    // the session decoder's (reset by the close: unmeasured), BUG-IDLE-RECEIVER-CONNECT-NO-FADING.
    check(b.connect_fading.size() > connects_before && std::isfinite(b.connect_fading.back()),
          tag + ": the grace caller's CONNECT reaches the protocol with the idle receiver's fading reading");
    check(!b.p.closeGraceActive() && !b.m.closeGraceReceiveActive(),
          tag + ": the CONNECT ends the grace, and the idle receiver stops with it");
    const auto answers = b.answersSince(before_call);
    check(answers.size() == 1 &&
              (caller_narrow ? narrowAudio(answers[0]->audio) : wideAudio(answers[0]->audio)),
          tag + ": the CONNECT is answered with a " + (caller_narrow ? "narrowband" : "wideband") +
              " CONNECT_ACK");
    const WaveformMode want = caller_narrow ? WaveformMode::OFDM_NARROW : WaveformMode::OFDM_CHIRP;
    check(b.p.getState() == ConnectionState::CONNECTED && b.negotiated == want,
          tag + ": the caller's CONNECT becomes a session on its bandwidth");
    b.p.abort();
}

}  // namespace

int main() {
    graceAnswersCall(/*session_narrow=*/false, /*caller_narrow=*/false, 100);
    graceAnswersCall(/*session_narrow=*/false, /*caller_narrow=*/true, 200);
    graceAnswersCall(/*session_narrow=*/true, /*caller_narrow=*/false, 300);
    std::printf("CloseGraceCall: %s\n", failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}
