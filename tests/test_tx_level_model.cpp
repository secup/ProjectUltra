// test_tx_level_model.cpp - ultra/tx_level.hpp's crest table against the encoder: a DBPSK CONNECT
// and a warm burst of every wideband OFDM rung, rendered by ModemEngine, each scaled to one peak as a
// radio's TX path does (radio::normalizeTxBurstForHardware), compared on their typical in-band level.
// Every entry must sit within kTableToleranceDb of the measurement; the output lists the values to
// re-read the table from when one moves. (The GUI's TxLevelModel, which turned the table into the
// connect pick's PAPR offset, was deleted 2026-12-11 with the offset: the pick reads the channel SNR.)

#include "gui/modem/modem_engine.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/waveform_selection.hpp"
#include "ultra/logging.hpp"
#include "ultra/tx_level.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;

namespace {

constexpr const char* kLocal = "VE2ABC";
constexpr const char* kPeer = "W1AW";
constexpr float kTableToleranceDb = 0.25f;
constexpr float kRadioPeak = 0.8f;

int failures = 0;

void check(bool ok, const std::string& what) {
    std::printf("%s: %s\n", ok ? "PASS" : "FAIL", what.c_str());
    if (!ok) ++failures;
}

float typicalDb(std::vector<float> x) {
    radio::normalizeTxBurstForHardware(x, kRadioPeak);
    return 20.0f * std::log10(radio::measureTxBurstInBandRms(x).in_band_typical_rms);
}

Bytes payloadBytes(size_t n, uint32_t seed) {
    Bytes b(n);
    uint32_t x = seed * 2654435761u + 12345u;
    for (auto& v : b) {
        x = x * 1664525u + 1013904223u;
        v = static_cast<uint8_t>(x >> 24);
    }
    return b;
}

void tableAgainstEncoder() {
    float handshake_db = 0.0f;
    {
        ModemEngine m;
        m.setLogPrefix("TXLEVEL");
        m.setLocalCallsign(kLocal);
        handshake_db = typicalDb(m.transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize()));
    }
    for (const auto& row : protocol::kWideCoherentLadder) {
        ModemEngine m;
        m.setLogPrefix("TXLEVEL");
        m.setLocalCallsign(kLocal);
        m.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, row.mod, row.rate);
        m.setCarrierLdpcInterleaver(true);
        m.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
        const int cw = m.getFixedFrameCodewords();
        const size_t cap = v2::getFixedFramePayloadCapacity(row.rate, cw);
        std::vector<Bytes> frames;
        for (uint16_t i = 0; i < 3; ++i) {
            frames.push_back(v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(1 + i),
                                                    payloadBytes(cap, 7u + i), row.rate, cw)
                                 .serialize());
        }
        m.transmitBurst(frames, 4);  // the second burst is the warm form most of a session sends
        const float measured = handshake_db - typicalDb(m.transmitBurst(frames, 4));
        const float table = tx_level::ofdmBelowHandshakeDb(row.mod, row.rate);
        check(std::isfinite(table) && std::fabs(measured - table) <= kTableToleranceDb,
              std::string("wide ") + modulationToString(row.mod) + " " + codeRateToString(row.rate) +
                  ": measured " + std::to_string(measured) + " dB, table " + std::to_string(table));
    }
}

}  // namespace

int main() {
    setLogLevel(LogLevel::ERROR);
    tableAgainstEncoder();
    std::printf("%s\n", failures == 0 ? "ALL PASS" : "FAILURES");
    return failures == 0 ? 0 : 1;
}
