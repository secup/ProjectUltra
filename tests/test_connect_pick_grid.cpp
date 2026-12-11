// L7 slice 6 (docs/L7_RATE_CONTROL_DESIGN.md §4): the connect pick over a golden grid.
//
// Two real ProtocolEngines connect over a lossless frame channel. The responder holds a pooled,
// data-aided MC-DPSK reading of SNR s and fading f, a transmitter PAPR offset p, and a wideband or
// narrowband call. The grid records what the responder commits: the waveform, modulation, code
// rate, codewords per frame, and the latent controller's seed rung.
//
//   SNR -20 .. 30 dB in 0.5 dB steps x fading {0.05 AWGN, 0.50 fading} x {wide, 500 Hz}
//   x PAPR offset {0, 2.9 dB}
//
//   test_connect_pick_grid GOLDEN           check against GOLDEN (CTest ConnectPickGrid)
//   test_connect_pick_grid --print          print the grid (regenerates GOLDEN; strip CRs on Windows)
//
// The grid is in READING space (what the responder measured). The dial-to-reading map depends on
// the transmitter model: the GUI A/B points (AWGN dial 1/2/3, mac dev 2026-12-10) are checked
// separately in slice 8, on the GUI gate.

#include "protocol/protocol_engine.hpp"
#include "ultra/types.hpp"

#include <cstdio>
#include <fstream>
#include <iostream>
#include <queue>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::protocol;

namespace {

struct Pick {
    bool connected = false;
    WaveformMode waveform = WaveformMode::AUTO;
    Modulation mod = Modulation::AUTO;
    CodeRate rate = CodeRate::AUTO;
    int cw = -1;
    unsigned seed = 0;
};

Pick connectAt(float snr_db, float fading, bool narrow, float papr_db) {
    ConnectionConfig config;
    config.auto_accept = true;
    config.mode_capabilities = ModeCapabilities::ALL | ModeCapabilities::PHY_MASK_V1;
    ProtocolEngine a(config);
    ProtocolEngine b(config);
    a.setLocalCallsign("F1ABC");
    b.setLocalCallsign("F2DEF");
    if (narrow) b.setNarrowbandOverride(WaveformMode::OFDM_NARROW);
    b.setTxPaprOffsetDb(papr_db);
    b.setChannelQuality(snr_db, fading, SNRSource::MCDPSK_IN_BAND, /*data_aided=*/true);
    Pick p;
    b.setDataModeChangedCallback([&p](Modulation, CodeRate, int cw, float, float, int, int, bool) {
        if (p.cw < 0) p.cw = cw;
    });
    std::queue<Bytes> to_a, to_b;
    a.setTxDataCallback([&](const Bytes& d, bool) { to_b.push(d); });
    b.setTxDataCallback([&](const Bytes& d, bool) { to_a.push(d); });
    a.setTransmitToneBurstAckCallback([](const waveform::tone_burst_ack::ToneBurstAckPayload&, bool) {});
    b.setTransmitToneBurstAckCallback([](const waveform::tone_burst_ack::ToneBurstAckPayload&, bool) {});
    if (!a.connect("F2DEF")) return p;
    for (int i = 0; i < 50 && !(a.isConnected() && b.isConnected()); ++i) {
        while (!to_b.empty()) { b.onRxData(to_b.front()); to_b.pop(); }
        while (!to_a.empty()) { a.onRxData(to_a.front()); to_a.pop(); }
        a.tick(100);
        b.tick(100);
    }
    p.connected = a.isConnected() && b.isConnected();
    p.waveform = b.getNegotiatedMode();
    p.mod = b.getDataModulation();
    p.rate = b.getDataCodeRate();
    p.seed = b.connectLatentSeedRung();
    return p;
}

std::vector<std::string> grid() {
    std::vector<std::string> out;
    char line[200];
    for (int bw = 0; bw < 2; ++bw) {
        for (float fading : {0.05f, 0.50f}) {
            for (float papr : {0.0f, 2.9f}) {
                for (int k = -40; k <= 60; ++k) {
                    const float snr = 0.5f * static_cast<float>(k);
                    const Pick p = connectAt(snr, fading, bw == 1, papr);
                    std::snprintf(line, sizeof line, "%s fading=%.2f papr=%.1f snr=%5.1f -> %s%s %s %s cw=%d seed=%u",
                                  bw ? "500Hz" : "wide ", fading, papr, snr,
                                  p.connected ? "" : "NOT CONNECTED ", waveformModeToString(p.waveform),
                                  modulationToString(p.mod), codeRateToString(p.rate), p.cw, p.seed);
                    out.emplace_back(line);
                }
            }
        }
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: test_connect_pick_grid GOLDEN | --print\n";
        return 2;
    }
    const std::vector<std::string> got = grid();
    if (std::string(argv[1]) == "--print") {
        for (const auto& l : got) std::printf("%s\n", l.c_str());
        return 0;
    }
    std::ifstream in(argv[1]);
    if (!in) {
        std::cerr << "FAIL: no golden " << argv[1] << "\n";
        return 1;
    }
    std::vector<std::string> want;
    for (std::string l; std::getline(in, l);) {
        if (!l.empty() && l.back() == '\r') l.pop_back();
        if (!l.empty()) want.push_back(l);
    }
    int moved = 0;
    for (size_t i = 0; i < got.size() || i < want.size(); ++i) {
        const std::string g = i < got.size() ? got[i] : "(none)";
        const std::string w = i < want.size() ? want[i] : "(none)";
        if (g != w && moved++ < 20) std::cerr << "MOVED\n  pinned: " << w << "\n  now:    " << g << "\n";
    }
    if (moved) {
        std::cerr << "FAIL: " << moved << " of " << want.size() << " grid points moved\n";
        return 1;
    }
    std::cout << "ConnectPickGrid: " << got.size() << " points, IDENTICAL\n";
    return 0;
}
