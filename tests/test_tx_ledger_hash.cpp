// test_tx_ledger_hash.cpp - a decoded frame's bytes are the bytes its sender rendered (N4).
//
// The replay score (tools/replay_score.py) matches what a receiver decoded against its peer's TX
// ledger by the FNV-1a 64 of the frame's bytes (include/ultra/fnv1a.hpp). That holds only if the
// ledger records each frame as the receiver will deliver it: as it went on the air (the encoder
// stamps PHYSICAL_BURST_END on a burst's last frame) and, for a frame that travels compact and is
// rebuilt at the receiver, in its rebuilt form (an MC-DPSK session's DATA carries the session's
// codeword count, INV-MCDPSK-FRAME-001; a wideband OFDM session's DATA, INV-OFDM-FRAME-001). Each
// family is rendered by ModemEngine at a high SNR and decoded by a ModemEngine receiver; every
// delivered frame's hash must be in the sender's ledger, and every ledger frame must arrive.

#include "gui/modem/modem_engine.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/fnv1a.hpp"
#include "ultra/in_band.hpp"
#include "ultra/logging.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <set>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
using protocol::WaveformMode;

namespace {

constexpr const char* kLocal = "VE2ABC";
constexpr const char* kPeer = "W1AW";
constexpr float kNoiseRms = 0.3048f * 0.0316f;  // -30 dB re the modem reference RMS

int failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

std::vector<float> onAir(std::vector<float> burst, std::mt19937& rng) {
    radio::normalizeTxBurstForHardware(burst, 0.8f);
    const double frac = in_band::noiseBandwidthHz() / 24000.0;
    std::normal_distribution<float> g(0.0f, static_cast<float>(kNoiseRms / std::sqrt(frac)));
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.insert(air.end(), 240000, 0.0f);
    for (float& v : air) v += g(rng);
    return air;
}

// Every frame the receiver hands the protocol: one by one (setRawDataCallback) and the members of a
// burst group delivered as a unit (setBurstGroupCallback, the OFDM burst transport).
std::vector<Bytes> receive(ModemEngine& rx, const std::vector<float>& air) {
    std::vector<Bytes> out;
    rx.setRawDataCallback([&](const Bytes& d, bool) { out.push_back(d); });
    rx.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>& frames, bool, float, uint16_t,
                                 uint8_t, bool) { out.insert(out.end(), frames.begin(), frames.end()); });
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return out;
}

std::string hex(const Bytes& b) {
    std::string out;
    char buf[4];
    for (uint8_t v : b) {
        std::snprintf(buf, sizeof(buf), "%02x", v);
        out += buf;
    }
    return out;
}

void compare(const std::string& family, const std::vector<Bytes>& sent, const std::vector<Bytes>& got) {
    std::set<uint64_t> sent_hashes;
    for (const auto& f : sent) sent_hashes.insert(fnv1a64(f));
    std::set<uint64_t> got_hashes;
    int foreign = 0;
    for (const auto& f : got) {
        got_hashes.insert(fnv1a64(f));
        if (!sent_hashes.count(fnv1a64(f))) {
            ++foreign;
            std::printf("  %s: delivered %zu bytes (hash %s) the sender never rendered\n", family.c_str(),
                        f.size(), fnv1a64Hex(f).c_str());
        }
    }
    size_t arrived = 0;
    for (uint64_t h : sent_hashes) arrived += got_hashes.count(h);
    std::printf("%-28s rendered %zu, delivered %zu, matched %zu\n", family.c_str(), sent.size(),
                got.size(), arrived);
    if (foreign > 0 || arrived != sent_hashes.size()) {
        for (const auto& f : sent) std::printf("    sent      %s\n", hex(f).c_str());
        for (const auto& f : got) std::printf("    delivered %s\n", hex(f).c_str());
    }
    check(foreign == 0, family + ": every delivered frame hashes to a rendered one");
    check(arrived == sent_hashes.size(), family + ": every rendered frame arrives");
}

// An engine pair in a connected session on `mode` at `mod` / `rate` (the receiver's dual-listen
// decoders follow what arrives).
struct Pair {
    ModemEngine tx, rx;
    Pair(WaveformMode mode, Modulation mod, CodeRate rate) {
        tx.setLogPrefix("TX");
        tx.setLocalCallsign(kLocal);
        tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
        tx.setCarrierLdpcInterleaver(true);
        tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
        rx.setLogPrefix("RX");
        rx.setSynchronousMode(true);
        rx.setLocalCallsign(kPeer);
        rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
        rx.setCarrierLdpcInterleaver(true);
        rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
        if (mode == WaveformMode::MC_DPSK) {
            tx.crossConnectedWaveform(mode, mod, rate, 3, 8, 1024);
            rx.crossConnectedWaveform(mode, mod, rate, 3, 8, 1024);
        } else {
            tx.crossConnectedWaveform(mode, mod, rate, tx.getFixedFrameCodewords(), 0, 0);
            rx.crossConnectedWaveform(mode, mod, rate, tx.getFixedFrameCodewords(), 0, 0);
        }
    }
};

Bytes payload(size_t n, uint32_t seed) {
    Bytes b(n);
    uint32_t x = seed * 2654435761u + 12345u;
    for (auto& v : b) {
        x = x * 1664525u + 1013904223u;
        v = static_cast<uint8_t>(x >> 24);
    }
    return b;
}

}  // namespace

int main() {
    setLogLevel(std::getenv("LEDGER_VERBOSE") ? LogLevel::INFO : LogLevel::WARN);
    std::mt19937 rng(20261210);

    {  // A v2 control frame sent alone: the CONNECT, heard by an idle receiver.
        ModemEngine tx;
        tx.setLogPrefix("TX");
        tx.setLocalCallsign(kLocal);
        ModemEngine rx;
        rx.setLogPrefix("RX");
        rx.setSynchronousMode(true);
        rx.setLocalCallsign(kPeer);
        const Bytes f = v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize();
        const auto air = onAir(tx.transmit(f), rng);
        compare("CONNECT (v2, alone)", tx.lastTxLedgerForTesting(), receive(rx, air));
    }
    for (Modulation mod : {Modulation::MFSK16_FAST, Modulation::DQPSK}) {  // MC-DPSK compact DATA
        Pair p(WaveformMode::MC_DPSK, mod, CodeRate::R1_4);
        // Flagged as the protocol sends a message's fragments: MORE_FRAG, then FINAL on the last,
        // which also carries the turn-end marker (Connection::physicalTurnEndWireCopy). A burst
        // continuation listens on only after a MORE_FRAG frame (continueMCDPSKCompactBurst).
        auto fragment = [](uint16_t seq, const char* text, uint8_t flags) {
            auto f = v2::DataFrame::makeData(kLocal, kPeer, seq, text);
            f.flags |= flags;
            return f.serialize();
        };
        const std::vector<Bytes> sent = {
            fragment(7, "ledger one", v2::Flags::MORE_FRAG),
            fragment(8, "ledger two", v2::Flags::FINAL | v2::Flags::PHYSICAL_BURST_END)};
        const auto air = onAir(p.tx.transmitBurst(sent, 3), rng);
        check(p.tx.lastTxLedgerForTesting().size() == sent.size(), "the ledger has one line per frame");
        compare(std::string("MC-DPSK DATA burst ") + modulationToString(mod),
                p.tx.lastTxLedgerForTesting(), receive(p.rx, air));
    }
    {  // Wideband OFDM compact DATA in a burst
        Pair p(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        const int cw = p.tx.getFixedFrameCodewords();
        const size_t cap = v2::getFixedFramePayloadCapacity(CodeRate::R1_2, cw);
        std::vector<Bytes> sent;
        for (uint16_t s = 0; s < 3; ++s) {
            sent.push_back(v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(20 + s),
                                                  payload(cap, 5u + s), CodeRate::R1_2, cw)
                               .serialize());
        }
        const auto air = onAir(p.tx.transmitBurst(sent, 4), rng);
        check(p.tx.lastTxLedgerForTesting().size() == sent.size(), "the ledger has one line per frame");
        compare("OFDM DATA burst QPSK R1/2", p.tx.lastTxLedgerForTesting(), receive(p.rx, air));
    }

    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
