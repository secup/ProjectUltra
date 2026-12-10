// BUG-CONNECTED-DATAMODE-OVERTAKEN: a receiver set up in the station's order - waveform, PHY mask,
// CONNECTED, then the connect pick's data mode (StationAction: ConnectionState, Waveform, PhyMask,
// DataMode) - must decode at the pick. setConnected's work and the pick both post to the decoder;
// the decoder applies its requests at the top of processBuffer. Before the fix the idle data mode
// (DBPSK R1/4) the engine had queued on the descriptor channel was applied AFTER the connected
// mode, so the receiver ran QPSK R1/4 (DBPSK is no OFDM constellation) until a descriptor named
// the rung, and a first group whose descriptor was lost was demodulated at the wrong rate.
//
// Checks, for each of the two orders a station uses (pick after CONNECTED: the responder's and the
// initiator's journals; pick before: joinConnectedSession):
//   1. after one pass, the decoder runs the pick (getDecoderDataMode);
//   2. a lone QPSK R1/2 data frame with no burst descriptor decodes.

#include "gui/modem/modem_engine.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"

#include <atomic>
#include <cstdio>
#include <random>
#include <string>
#include <tuple>
#include <vector>

using namespace ultra;
using namespace ultra::gui;

namespace {

constexpr size_t kFs = 48000;
constexpr size_t kChunk = kFs / 50;

struct Outcome {
    Modulation mod = Modulation::AUTO;
    CodeRate rate = CodeRate::AUTO;
    int frames = 0;
};

Outcome runReceiver(bool pick_after_connected, const std::vector<float>& air, int cw) {
    ModemEngine rx;
    rx.setLogPrefix(pick_after_connected ? "RX-station-order" : "RX-pick-first");
    rx.setSynchronousMode(true);
    std::atomic<int> frames{0};
    rx.setRawDataCallback([&](const Bytes&) { frames.fetch_add(1); });
    if (pick_after_connected) {
        // applyStationAction: ConnectionState(CONNECTED), Waveform, PhyMask, DataMode.
        rx.setConnected(true);
        rx.setWaveformMode(protocol::WaveformMode::OFDM_CHIRP);
        rx.setCarrierLdpcInterleaver(true);
        rx.setDataMode(Modulation::QPSK, CodeRate::R1_2);
        rx.setFixedFrameCodewords(cw);
        rx.setHandshakeComplete(true);
    } else {
        rx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        rx.setCarrierLdpcInterleaver(true);
        rx.setFixedFrameCodewords(cw);
    }
    // One pass on the leading silence: the decoder applies what the session asked for.
    rx.feedAudio(air.data(), kChunk);
    rx.processRxBuffer();
    Outcome out;
    std::tie(out.mod, out.rate) = rx.getDecoderDataMode();
    for (size_t i = kChunk; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    out.frames = frames.load();
    return out;
}

}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    ModemEngine tx;
    tx.setLogPrefix("TX");
    tx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
    tx.setCarrierLdpcInterleaver(true);  // the session's PHY mask, as the receiver below
    const int cw = tx.getFixedFrameCodewords();
    std::vector<float> air(kFs, 0.0f);
    const std::string text = "lone first frame, no descriptor";
    const auto frame = tx.transmit(protocol::v2::makeFixedDataFrame(
                                       "ALPHA", "BRAVO", 1, Bytes(text.begin(), text.end()),
                                       CodeRate::R1_2, cw)
                                       .serialize());
    air.insert(air.end(), frame.begin(), frame.end());
    air.insert(air.end(), kFs, 0.0f);
    std::mt19937 rng(7);
    std::normal_distribution<double> noise(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(noise(rng));

    bool ok = true;
    for (bool station_order : {true, false}) {
        const Outcome o = runReceiver(station_order, air, cw);
        const bool at_pick = o.mod == Modulation::QPSK && o.rate == CodeRate::R1_2;
        const bool decoded = o.frames >= 1;
        std::printf("%s %s: decoder at %s %s after the first pass (pick QPSK R1/2); lone frame "
                    "%s\n",
                    (at_pick && decoded) ? "[PASS]" : "[FAIL]",
                    station_order ? "station order (pick after CONNECTED)"
                                  : "joinConnectedSession (pick first)",
                    modulationToString(o.mod), codeRateToString(o.rate),
                    decoded ? "decoded" : "NOT decoded");
        ok = ok && at_pick && decoded;
    }
    return ok ? 0 : 1;
}
