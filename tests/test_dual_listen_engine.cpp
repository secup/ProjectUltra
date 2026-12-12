// Dual-listen at the engine (docs/DUAL_LISTEN_DESIGN_2026_11_11.md): a receiver connected on one
// wideband waveform delivers what the sender sent on the other. The sender crosses the way a
// session's crossing callback does (ModemEngine::crossConnectedWaveform); the test stands in for the
// receiver's protocol: on the engine's waveform report it crosses too, as the binding's
// noteRxWaveform -> Connection::applyWaveformCrossing -> crossConnectedWaveform chain does. The
// report must come before the frame, and the frame must reach a receiver already on its waveform.

#include "gui/modem/modem_engine.hpp"
#include "protocol/connect_ack_tone.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "ota_channel_core/models.hpp"
#include "phy/core/snr_scale.hpp"

#include <atomic>
#include <cstdio>
#include <thread>
#include <cmath>
#include <random>
#include <cstdlib>
#include <string>
#include <vector>
#include <span>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
using protocol::WaveformMode;

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what);
    if (!ok) ++failures;
}

const std::string kMcText = "dual-listen: an MC-DPSK frame";
const std::string kOfdmText = "dual-listen: and an OFDM frame";

struct SenderAudio {
    std::vector<float> mcdpsk;
    std::vector<float> ofdm;
    int ofdm_cw = 0;
};

// ALPHA in a wideband session: down to MC-DPSK (the follow target, ROBUST_MID: DBPSK, 8 carriers,
// 1024 samples/symbol, 3 codewords, compact frames), one DATA frame; back up to OFDM, one frame.
SenderAudio senderAudio() {
    SenderAudio out;
    ModemEngine tx;
    tx.setLogPrefix("ALPHA");
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    tx.setMcDpskSessionAddresses(v2::hashCallsign("ALPHA"), v2::hashCallsign("BRAVO"));
    tx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);
    out.mcdpsk = tx.transmit(v2::DataFrame::makeData("ALPHA", "BRAVO", 1, kMcText).serialize());
    const int cw = protocol::connection_policy::recommendCWCount(Modulation::QPSK, CodeRate::R1_4,
                                                                 WaveformMode::OFDM_CHIRP);
    tx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4, cw, 0, 0);
    out.ofdm_cw = tx.getFixedFrameCodewords();
    out.ofdm = tx.transmit(v2::makeFixedDataFrame("ALPHA", "BRAVO", 2,
                                                  Bytes(kOfdmText.begin(), kOfdmText.end()),
                                                  CodeRate::R1_4, out.ofdm_cw)
                               .serialize());
    return out;
}

struct Heard {
    std::string text;
    WaveformMode receiver_waveform;
    bool fading_measured;  // what the protocol is told about the frame's fading index
};

std::string payloadText(const Bytes& frame) {
    auto parsed = v2::DataFrame::deserialize(frame);
    if (!parsed) return {};
    return std::string(parsed->payload.begin(), parsed->payload.end());
}

// BRAVO connected on OFDM; the sender's MC-DPSK frame, then its OFDM frame, through feedAudio and
// processRxBuffer 20 ms at a time (the GUI's synchronous receive loop).
// handshake_confirmed=false: a responder connected (it sent CONNECT_ACK) whose handshake is not yet
// confirmed by a frame from the initiator.
std::vector<Heard> receive(const SenderAudio& audio, std::vector<WaveformMode>& reports,
                           bool render_reads = false, bool handshake_confirmed = true) {
    ModemEngine rx;  // no callsign, no label: it hears every station (the CLI's prx does the same)
    rx.setSynchronousMode(true);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    if (!handshake_confirmed) rx.setHandshakeComplete(false);
    rx.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    std::vector<Heard> heard;
    rx.setRxWaveformObservedCallback([&](WaveformMode mode) {
        reports.push_back(mode);
        if (mode == WaveformMode::MC_DPSK) {
            rx.crossConnectedWaveform(mode, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);
        } else {
            rx.crossConnectedWaveform(mode, Modulation::QPSK, CodeRate::R1_4, audio.ofdm_cw, 0, 0);
        }
    });
    rx.setRawDataCallback([&](const Bytes& data, bool) {
        heard.push_back({payloadText(data), rx.getWaveformMode(), rx.hasFadingIndex()});
    });
    constexpr size_t kChunk = 960;
    const std::vector<float> silence(kChunk, 0.0f);
    auto feed = [&](const float* p, size_t n) {
        rx.feedAudio(p, n);
        rx.processRxBuffer();
    };
    auto feedAll = [&](const std::vector<float>& a) {
        for (size_t i = 0; i < a.size(); i += kChunk) {
            feed(a.data() + i, std::min(kChunk, a.size() - i));
        }
    };
    auto feedSilence = [&](size_t samples) {
        for (size_t i = 0; i < samples; i += kChunk) feed(silence.data(), kChunk);
    };
    // The GUI's render loop reads the constellation on its own thread while the decoder runs and
    // the session crosses waveforms (an unsynchronized render-thread read of the waveform's
    // demodulator crashes the GUI). Under the sanitizer build this is the race check.
    std::atomic<bool> stop{false};
    std::atomic<size_t> reads{0};
    std::thread render;
    if (render_reads) {
        render = std::thread([&] {
            while (!stop.load()) {
                const auto symbols = rx.getConstellationSymbols();
                (void)rx.getConstellationModulation();
                (void)symbols;
                reads.fetch_add(1);
            }
        });
    }
    feedSilence(24000);
    feedAll(audio.mcdpsk);
    feedSilence(48000);
    feedAll(audio.ofdm);
    feedSilence(3 * 48000);
    stop.store(true);
    if (render.joinable()) render.join();
    if (render_reads) {
        check(reads.load() > 0, "the render thread read the constellation throughout");
    }
    return heard;
}

// BUG-MCDPSK-FALSE-TAIL: a static crash (a QRN impulse) inside the silent inter-chirp gap - the
// burst's only noise reference - makes that reference read far above the noise floor. The in-band
// burst-tail test then read every continuation slot as noise and ended a 3-frame burst after frame
// 1 at any SNR (at -5 dB the reference's own 7.6 % spread did the same in one burst out of five).
// Frames 1 and 2 say a frame follows (MORE_FRAG without PHYSICAL_BURST_END), so 2 and 3 must decode.
std::vector<std::string> receiveBurstWithGapCrash() {
    ModemEngine tx;
    tx.setLogPrefix("ALPHA");
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    tx.setMcDpskSessionAddresses(v2::hashCallsign("ALPHA"), v2::hashCallsign("BRAVO"));
    tx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);
    std::vector<Bytes> frames;
    for (int i = 0; i < 3; ++i) {
        auto f = v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(i + 1),
                                         "burst frame " + std::to_string(i + 1));
        f.flags |= v2::Flags::MORE_FRAG;
        frames.push_back(f.serialize());
    }
    std::vector<float> burst = tx.transmitBurst(frames);
    size_t start = 0;
    while (start < burst.size() && std::abs(burst[start]) < 1e-6f) ++start;
    double sum = 0.0;
    size_t voiced = 0;
    for (size_t i = start; i < burst.size(); ++i) {
        if (std::abs(burst[i]) >= 1e-6f) {
            sum += burst[i] * burst[i];
            ++voiced;
        }
    }
    const double rms = std::sqrt(sum / static_cast<double>(std::max<size_t>(1, voiced)));
    // The inter-chirp gap is the burst's first silent run of 50 ms or more (it is 100 ms).
    size_t gap_begin = 0, gap_end = 0, run = 0;
    for (size_t i = start; i < burst.size(); ++i) {
        if (std::abs(burst[i]) < 1e-6f) {
            if (++run == 2400) gap_begin = i + 1 - run;
        } else {
            if (run >= 2400) {
                gap_end = i;
                break;
            }
            run = 0;
        }
    }
    check(gap_end > gap_begin + 2400, "the sender's burst has its silent inter-chirp gap");
    // White noise 5x the signal's RMS: ~12 % of it falls in the 50-2950 Hz test band, so the
    // reference reads ~3x the signal's in-band power.
    std::mt19937 rng(11);
    std::normal_distribution<double> crash(0.0, 5.0 * rms);
    for (size_t i = gap_begin; i < gap_end; ++i) burst[i] += static_cast<float>(crash(rng));

    ModemEngine rx;
    rx.setSynchronousMode(true);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    rx.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    rx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);
    std::vector<std::string> heard;
    rx.setRawDataCallback([&](const Bytes& data, bool) { heard.push_back(payloadText(data)); });
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.insert(air.end(), 4 * 48000, 0.0f);
    std::normal_distribution<double> bg(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(bg(rng));
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return heard;
}

// BUG-HANDSHAKE-CFO-SEED-STALE: setConnected seeds the session's decoders with the peer CFO, and it
// runs inside the delivery of the frame that completes the handshake. The engine saved each frame's
// CFO only after delivering it, so the seed was the frame BEFORE: the responder's PING, the
// initiator's PONG. A disconnected receiver hears a CONNECT_NAK at 3.0 Hz, then a CONNECT at 7.3 Hz;
// returns the peer CFO the engine held while the CONNECT was being delivered (NaN when the engine held
// none). BUG-PEER-CFO-ZERO-SENTINEL: with the CONNECT at 0 Hz the engine must still hold a measurement
// - a |cfo| > epsilon test treated a peer at 0 Hz as never measured, and its session had no reference.
float peerCfoWhileConnectIsDelivered(float connect_cfo_hz = 7.3f) {
    ModemEngine tx;  // not connected: the handshake profile
    tx.setLogPrefix("ALPHA");
    const auto nak = tx.transmit(v2::ControlFrame::makeConnectNak("ALPHA", "BRAVO").serialize());
    const auto connect =
        tx.transmit(v2::ConnectFrame::makeConnect("ALPHA", "BRAVO", 0xF0, 0xFF).serialize());
    auto shifted = [](const std::vector<float>& burst, float cfo_hz) {
        namespace occ = ultra::ota_channel_core;
        occ::ChannelConfig cfg;
        cfg.type = occ::ChannelType::PASSTHROUGH;
        cfg.cfo_hz = cfo_hz;
        occ::RngRoot root(0x5eedu);
        auto model = occ::createChannelModel(cfg, root, "handshake-cfo");
        std::vector<float> in(24000, 0.0f);
        in.insert(in.end(), burst.begin(), burst.end());
        in.insert(in.end(), 3 * 48000, 0.0f);
        std::vector<float> out;
        model->process(std::span<const float>(in.data(), in.size()), 0, out);
        return out;
    };
    std::vector<float> air = shifted(nak, 3.0f);
    const auto second = shifted(connect, connect_cfo_hz);
    air.insert(air.end(), second.begin(), second.end());
    std::mt19937 rng(29);
    std::normal_distribution<double> bg(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(bg(rng));

    ModemEngine rx;
    rx.setLogPrefix("BRAVO");
    rx.setSynchronousMode(true);
    float at_connect = NAN;
    rx.setRawDataCallback([&](const Bytes& data, bool) {
        if (data.size() >= 3 && static_cast<v2::FrameType>(data[2]) == v2::FrameType::CONNECT) {
            at_connect = rx.peerCfoKnownForTesting() ? rx.peerCfoHzForTesting() : NAN;
        }
    });
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return at_connect;
}

// H8: only a frame of this station's peer sets the peer CFO. BRAVO (callsign set: it filters by
// address) hears a stranger's CONNECT (CHARLY -> DELTA) at 3.0 Hz, then ALPHA's CONNECT to it at 7.3 Hz.
// Returns the peer CFO the engine held as each frame was decoded (the decode observer runs after the
// frame's CFO bookkeeping, before its delivery) and whether each was decoded at all (the check is
// vacuous otherwise). Until the fix the stranger's CONNECT set the peer CFO to 3.0 Hz, which seeds
// the listener at every crossing.
struct StrangerCfo {
    bool stranger_decoded = false;
    float after_stranger = NAN;
    bool caller_decoded = false;
    float after_caller = NAN;
};
StrangerCfo peerCfoAroundStrangerConnect() {
    auto connectFrom = [](const char* from, const char* to) {
        ModemEngine tx;  // not connected: the handshake profile
        tx.setLogPrefix(from);
        return tx.transmit(v2::ConnectFrame::makeConnect(from, to, 0xF0, 0xFF).serialize());
    };
    auto shifted = [](const std::vector<float>& burst, float cfo_hz) {
        namespace occ = ultra::ota_channel_core;
        occ::ChannelConfig cfg;
        cfg.type = occ::ChannelType::PASSTHROUGH;
        cfg.cfo_hz = cfo_hz;
        occ::RngRoot root(0x5eedu);
        auto model = occ::createChannelModel(cfg, root, "stranger-cfo");
        std::vector<float> in(24000, 0.0f);
        in.insert(in.end(), burst.begin(), burst.end());
        in.insert(in.end(), 3 * 48000, 0.0f);
        std::vector<float> out;
        model->process(std::span<const float>(in.data(), in.size()), 0, out);
        return out;
    };
    std::vector<float> air = shifted(connectFrom("CHARLY", "DELTA"), 3.0f);
    const auto caller = shifted(connectFrom("ALPHA", "BRAVO"), 7.3f);
    air.insert(air.end(), caller.begin(), caller.end());
    std::mt19937 rng(31);
    std::normal_distribution<double> bg(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(bg(rng));

    ModemEngine rx;
    rx.setLogPrefix("BRAVO");
    rx.setLocalCallsign("BRAVO");
    rx.setSynchronousMode(true);
    StrangerCfo out;
    const uint32_t charly = v2::hashCallsign("CHARLY");
    const uint32_t alpha = v2::hashCallsign("ALPHA");
    rx.setDecodeObserver([&](const DecodeResult& r) {
        const auto h = v2::parseHeader(r.frame_data);
        if (!r.success || !h.valid || h.type != v2::FrameType::CONNECT) return;
        const float held = rx.peerCfoKnownForTesting() ? rx.peerCfoHzForTesting() : NAN;
        if (h.src_hash == charly) {
            out.stranger_decoded = true;
            out.after_stranger = held;
        } else if (h.src_hash == alpha) {
            out.caller_decoded = true;
            out.after_caller = held;
        }
    });
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return out;
}

// INV-HANDSHAKE-TONE-ACK-001: a tone CONNECT_ACK carries no chirp and its CRC-verified offset is
// coarse (half a hypothesis step), so it seeds no session CFO: the peer's first chirp-anchored group
// measures it. (Until 2026-12-10 the PONG's chirp reading seeded it when the tone agreed; there is no
// PONG since the CONNECT opens the call.) Returns the peer CFO the engine holds after the tone (NaN:
// none).
float peerCfoAfterToneConnectAck(float tone_offset_hz, uint32_t symbol_ms) {
    ModemEngine rx;
    rx.setLogPrefix("ALPHA");
    rx.setSynchronousMode(true);
    rx.noteConnectAckToneHeard(tone_offset_hz, symbol_ms);
    return rx.peerCfoKnownForTesting() ? rx.peerCfoHzForTesting() : NAN;
}

// INV-HANDSHAKE-TONE-ACK-001: the initiator's wait for a tone CONNECT_ACK searches the +-100 Hz
// acquisition range (no chirp of the peer's has been heard: the CONNECT opens the call). BRAVO's tone
// CONNECT_ACK reaches ALPHA at 7.3 Hz; returns the heard tone's search prior and offset (NaN: not
// heard).
struct ToneConnectAckHeard {
    float prior_hz = NAN;
    float offset_hz = NAN;
};
ToneConnectAckHeard toneConnectAckSearch() {
    namespace tba = ultra::waveform::tone_burst_ack;
    ModemEngine rx;
    rx.setLogPrefix("ALPHA");
    rx.setSynchronousMode(true);
    ToneConnectAckHeard heard;
    rx.setToneBurstAckCallback([&](const tba::ToneBurstAckDetection& d) {
        heard.prior_hz = d.frequency_prior_hz;
        heard.offset_hz = d.frequency_offset_hz;
    });
    ModemEngine tx;
    tx.setLogPrefix("BRAVO");
    const uint16_t domain =
        v2::connectAckCrcDomain(v2::hashCallsign("ALPHA"), v2::hashCallsign("BRAVO"));
    std::vector<float> in(24000, 0.0f);
    const size_t tone_start = in.size();
    v2::ConnectAckTone word;
    word.waveform = WaveformMode::OFDM_CHIRP;
    word.modulation = Modulation::QPSK;
    word.code_rate = CodeRate::R1_2;
    word.cw_count = 3;
    const auto tone = tx.transmitConnectAckTone(
        v2::connectAckTonePayload(v2::packConnectAckWord(word)), 100, domain, false);
    in.insert(in.end(), tone.begin(), tone.end());
    in.insert(in.end(), 48000, 0.0f);
    namespace occ = ultra::ota_channel_core;
    occ::ChannelConfig cfg;
    cfg.type = occ::ChannelType::PASSTHROUGH;
    cfg.cfo_hz = 7.3f;
    occ::RngRoot root(0x70e6u);
    auto model = occ::createChannelModel(cfg, root, "tone-connect-ack");
    std::vector<float> air;
    model->process(std::span<const float>(in.data(), in.size()), 0, air);
    std::mt19937 rng(37);
    std::normal_distribution<double> bg(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(bg(rng));
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        // ALPHA has keyed its CONNECT and waits for the tone (the window outlasts it).
        if (i <= tone_start && tone_start < i + kChunk) rx.expectConnectAckTone(domain, 20000, false);
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return heard;
}

// BUG-MCDPSK-CONNECT-AFTER-DQPSK-PICK: a responder connected on a DQPSK session (4 codewords) has
// lost its CONNECT_ACK; the initiator repeats its CONNECT, which rides the handshake's DBPSK control
// profile (#72). The responder demodulated the repeat at its session constellation, never decoded
// it and never replayed the CONNECT_ACK (GUI ITU Good 0 dB seed 47: "Connect failed after 10
// attempts"). Returns whether the connected responder delivered the CONNECT.
bool connectedDqpskResponderHearsConnect() {
    ModemEngine initiator;  // not connected: the handshake profile
    initiator.setLogPrefix("ALPHA");
    const auto connect = v2::ConnectFrame::makeConnect("ALPHA", "BRAVO", 0xF0, 0xFF);
    std::vector<float> burst = initiator.transmit(connect.serialize());

    ModemEngine rx;
    rx.setLogPrefix("BRAVO");
    rx.setSynchronousMode(true);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    rx.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    rx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::DQPSK, CodeRate::R1_4, 4, 8, 1024);
    bool heard = false;
    rx.setRawDataCallback([&](const Bytes& data, bool) {
        if (data.size() >= 3 && static_cast<v2::FrameType>(data[2]) == v2::FrameType::CONNECT) {
            heard = true;
        }
    });
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.insert(air.end(), 4 * 48000, 0.0f);
    std::mt19937 rng(23);
    std::normal_distribution<double> bg(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(bg(rng));
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return heard;
}

// BUG-HALF-OPEN-FALLBACK-STALE-MFSK: a half-open responder (connected on OFDM_CHIRP, CONNECT_ACK sent,
// no frame from the initiator yet) hears the initiator's CONNECT RETRY - the 16-FSK handshake frame,
// what every wideband retry is. Its two decoders both read it: the MC-DPSK listener and the OFDM
// primary's half-open fallback. Returns the CONNECT deliveries (the connection replays the cached
// CONNECT_ACK once per peer transmission, ConnectionAdaptive).
struct HalfOpenHeard {
    int connects = 0;
    int mfsk = 0;
};
HalfOpenHeard halfOpenResponderHearsMfskConnectRetry() {
    ModemEngine initiator;  // not connected: the handshake profile
    initiator.setLogPrefix("ALPHA");
    const auto connect = v2::ConnectFrame::makeConnect("ALPHA", "BRAVO", 0xF0, 0xFF);
    (void)initiator.transmit(connect.serialize());  // the attempt's first CONNECT (DBPSK)
    std::vector<float> retry = initiator.transmit(connect.serialize());  // a retry: 16-FSK

    ModemEngine rx;
    rx.setLogPrefix("BRAVO");
    rx.setSynchronousMode(true);
    rx.setDataMode(Modulation::QPSK, CodeRate::R1_4);
    rx.setWaveformMode(WaveformMode::OFDM_CHIRP);
    rx.setConnected(true);  // handshake not complete: the responder is half-open
    rx.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    HalfOpenHeard heard;
    rx.setDecodeObserver([&](const DecodeResult& r) {
        if (r.success && r.frame_type == v2::FrameType::CONNECT) {
            ++heard.connects;
            if (r.handshake_mfsk) ++heard.mfsk;
        }
    });
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), retry.begin(), retry.end());
    air.insert(air.end(), 4 * 48000, 0.0f);
    std::mt19937 rng(31);
    std::normal_distribution<double> bg(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(bg(rng));
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return heard;
}

// INV-CALL-CANCEL-001: an initiator that cancels its call after the CONNECT went out keys one
// DISCONNECT from idle - the DBPSK control frame, on the handshake waveform. The target that answered
// the CONNECT is half-open (connected on OFDM_CHIRP, its CONNECT_ACK sent). Its half-open fallback
// decoded that DISCONNECT and dropped it as "not a CONNECT", so the target sat in the session until
// its 240 s release (TncScenarioSessions cancel, 2026-12-10). Returns the DISCONNECT deliveries.
int halfOpenResponderHearsCancelDisconnect() {
    ModemEngine initiator;  // idle: the call was cancelled
    initiator.setLogPrefix("ALPHA");
    const std::vector<float> disc =
        initiator.transmit(v2::ControlFrame::makeDisconnect("ALPHA", "BRAVO").serialize());

    ModemEngine rx;
    rx.setLogPrefix("BRAVO");
    rx.setSynchronousMode(true);
    rx.setDataMode(Modulation::QPSK, CodeRate::R1_4);
    rx.setWaveformMode(WaveformMode::OFDM_CHIRP);
    rx.setConnected(true);  // handshake not complete: the responder is half-open
    rx.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    int disconnects = 0;
    rx.setDecodeObserver([&](const DecodeResult& r) {
        if (r.success && r.frame_type == v2::FrameType::DISCONNECT) ++disconnects;
    });
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), disc.begin(), disc.end());
    air.insert(air.end(), 4 * 48000, 0.0f);
    std::mt19937 rng(31);
    std::normal_distribution<double> bg(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(bg(rng));
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return disconnects;
}

// BUG-LISTENER-KEEPS-SESSION-PROFILE: a session that connected on MC-DPSK Robust (DQPSK, 4 codewords)
// follows the sender up to OFDM - the MC-DPSK decoder flips to listener - and the sender's OFDM
// attempt fails: it falls back to the down-crossing target, ROBUST_MID (DBPSK, 3 codewords). The
// listener kept the session's Robust profile, sliced every fallback burst as a 4-codeword DQPSK frame
// and never decoded one (GUI ITU Good 5 dB seed 48: 330 s of fallback bursts found at 20 dB sync and
// lost, then a terminal ARQ failure). Returns the payloads heard, in order.
std::vector<std::string> robustSessionHearsFallbackAfterUpCrossing() {
    const std::string up_text = "the up-crossing's OFDM frame";
    const std::string down_text = "the fallback's MC-DPSK frame";
    ModemEngine tx;
    tx.setLogPrefix("ALPHA");
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    tx.setMcDpskSessionAddresses(v2::hashCallsign("ALPHA"), v2::hashCallsign("BRAVO"));
    const int cw = protocol::connection_policy::recommendCWCount(Modulation::QPSK, CodeRate::R1_4,
                                                                 WaveformMode::OFDM_CHIRP);
    tx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4, cw, 0, 0);
    const int ofdm_cw = tx.getFixedFrameCodewords();
    const auto up = tx.transmit(v2::makeFixedDataFrame("ALPHA", "BRAVO", 1,
                                                       Bytes(up_text.begin(), up_text.end()),
                                                       CodeRate::R1_4, ofdm_cw)
                                    .serialize());
    tx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);
    const auto down = tx.transmit(v2::DataFrame::makeData("ALPHA", "BRAVO", 2, down_text).serialize());

    ModemEngine rx;
    rx.setLogPrefix("BRAVO");
    rx.setSynchronousMode(true);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    rx.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    // The connect pick: MC-DPSK Robust.
    rx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::DQPSK, CodeRate::R1_4, 4, 8, 1024);
    rx.setRxWaveformObservedCallback([&](WaveformMode mode) {
        if (mode == WaveformMode::MC_DPSK) {
            rx.crossConnectedWaveform(mode, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);
        } else {
            rx.crossConnectedWaveform(mode, Modulation::QPSK, CodeRate::R1_4, ofdm_cw, 0, 0);
        }
    });
    std::vector<std::string> heard;
    rx.setRawDataCallback([&](const Bytes& data, bool) { heard.push_back(payloadText(data)); });
    // The fallback frame's physical SNR (the follow pick's evidence for the way back up).
    bool fallback_physical = false;
    float fallback_physical_db = 0.0f;
    rx.setDecodeObserver([&](const DecodeResult& r) {
        if (r.success && payloadText(r.frame_data) == down_text) {
            fallback_physical = r.has_physical_snr_db;
            fallback_physical_db = r.physical_snr_db;
        }
    });
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), up.begin(), up.end());
    air.insert(air.end(), 48000, 0.0f);
    air.insert(air.end(), down.begin(), down.end());
    air.insert(air.end(), 4 * 48000, 0.0f);
    std::mt19937 rng(31);
    std::normal_distribution<double> bg(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(bg(rng));
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    const bool ok = heard.size() == 2 && heard[0] == up_text && heard[1] == down_text;
    std::printf("Robust session, OFDM then the ROBUST_MID fallback: %zu frame(s) heard%s; "
                "fallback physical SNR %s (%.1f dB)\n",
                heard.size(), ok ? "" : " (expected both)",
                fallback_physical ? "measured" : "MISSING", fallback_physical_db);
    if (ok) {
        check(fallback_physical,
              "the flipped listener's fallback frame carries its physical SNR (the up-crossing's "
              "evidence)");
    }
    return heard;
}

// BUG-MCDPSK-FALLBACK-GEOMETRY-UNHEARD: the receiver commanded OFDM, the sender's first OFDM burst was
// lost, and the sender fell back to the follow's down target (ROBUST_MID: DBPSK, 3 codewords) - while
// the receiver, which never decoded that burst, still listened at the session's MC-DPSK geometry
// (Robust: DQPSK, 4 codewords) and decoded none of the 13 resends (GUI ITU Good 5 dB seed 49). Returns
// the frames heard and the geometries (codewords) the decoder reported.
struct FallbackHeard { std::vector<std::string> heard; std::vector<int> geometries; };
FallbackHeard robustSessionHearsFallbackWithoutTheOfdmBurst() {
    const std::string down_text = "the fallback's MC-DPSK frame";
    ModemEngine tx;
    tx.setLogPrefix("ALPHA");
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    tx.setMcDpskSessionAddresses(v2::hashCallsign("ALPHA"), v2::hashCallsign("BRAVO"));
    tx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);
    const auto down = tx.transmit(v2::DataFrame::makeData("ALPHA", "BRAVO", 2, down_text).serialize());

    ModemEngine rx;
    rx.setLogPrefix("BRAVO");
    rx.setSynchronousMode(true);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    rx.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    // The connect pick: MC-DPSK Robust; the session never left it (the OFDM burst was not heard).
    rx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::DQPSK, CodeRate::R1_4, 4, 8, 1024);
    FallbackHeard out;
    rx.setMcDpskGeometryCallback([&](int cw) { out.geometries.push_back(cw); });
    rx.setRawDataCallback([&](const Bytes& data, bool) { out.heard.push_back(payloadText(data)); });
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), down.begin(), down.end());
    air.insert(air.end(), 4 * 48000, 0.0f);
    std::mt19937 rng(37);
    std::normal_distribution<double> bg(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(bg(rng));
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    std::printf("Robust session that never saw the OFDM burst, ROBUST_MID fallback: %zu frame(s) "
                "heard, %zu geometry report(s)%s\n",
                out.heard.size(), out.geometries.size(),
                out.geometries.empty() ? "" : (" (cw " + std::to_string(out.geometries[0]) + ")").c_str());
    return out;
}

// BUG-PHYSICAL-REF-IDLE-FLOOR-CONTAMINATED: the MC-DPSK listener sits through the peer's OFDM traffic,
// which it cannot lock; learning that audio as "idle" put its noise floor at signal level, and the
// physical-SNR reference (max of the inter-chirp gap and that floor) then failed the 3 dB presence gate
// on the fallback frame - the up-crossing's evidence was gone for minutes (GUI Good 5 dB seed 49:
// 42 of 47 picks). The listener hears ~6 s of continuous OFDM at ~7 dB, then the sender's ROBUST_MID
// fallback frame; returns that frame's physical SNR (NAN when missing).
float listenerThroughOfdmSpellMeasuresFallbackPhysical() {
    ModemEngine tx;
    tx.setLogPrefix("ALPHA");
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    tx.setMcDpskSessionAddresses(v2::hashCallsign("ALPHA"), v2::hashCallsign("BRAVO"));
    const int cw = protocol::connection_policy::recommendCWCount(Modulation::QPSK, CodeRate::R1_4,
                                                                 WaveformMode::OFDM_CHIRP);
    tx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4, cw, 0, 0);
    const int ofdm_cw = tx.getFixedFrameCodewords();
    std::vector<Bytes> group;
    for (uint16_t seq = 10; seq < 16; ++seq) {
        group.push_back(v2::makeFixedDataFrame("ALPHA", "BRAVO", seq, Bytes(40, 0x6B),
                                               CodeRate::R1_4, ofdm_cw)
                            .serialize());
    }
    const auto ofdm = tx.transmitBurst(group);
    const std::string down_text = "the fallback after an OFDM spell";
    tx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);
    const auto down = tx.transmit(v2::DataFrame::makeData("ALPHA", "BRAVO", 2, down_text).serialize());

    // Noise for ~7 dB in-band SNR on the MC-DPSK burst (white: 2900/24000 of it in band).
    double p_sig = 0.0;
    size_t n_sig = 0;
    for (float v : down) {
        if (v != 0.0f) { p_sig += static_cast<double>(v) * v; ++n_sig; }
    }
    p_sig /= static_cast<double>(std::max<size_t>(1, n_sig));
    const double sigma = std::sqrt(p_sig / std::pow(10.0, 0.7) * 24000.0 / 2900.0);

    ModemEngine rx;
    rx.setLogPrefix("BRAVO");
    rx.setSynchronousMode(true);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    rx.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    rx.setRxWaveformObservedCallback([&](WaveformMode mode) {
        if (mode == WaveformMode::MC_DPSK) {
            rx.crossConnectedWaveform(mode, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);
        }
    });
    float physical = NAN;
    rx.setDecodeObserver([&](const DecodeResult& r) {
        if (r.success && payloadText(r.frame_data) == down_text && r.has_physical_snr_db) {
            physical = r.physical_snr_db;
        }
    });
    // The OFDM spell without its own lead-in/tail silences: continuous traffic, as on the air.
    std::vector<float> ofdm_active;
    for (float v : ofdm) if (v != 0.0f) ofdm_active.push_back(v);
    std::vector<float> air(48000, 0.0f);
    for (int rep = 0; rep < 2; ++rep) air.insert(air.end(), ofdm_active.begin(), ofdm_active.end());
    air.insert(air.end(), 2400, 0.0f);  // 50 ms: T/R turnaround
    air.insert(air.end(), down.begin(), down.end());
    air.insert(air.end(), 3 * 48000, 0.0f);
    std::mt19937 rng(41);
    std::normal_distribution<double> noise(0.0, sigma);
    for (auto& v : air) v += static_cast<float>(noise(rng));
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    std::printf("MC-DPSK listener through %.1f s of OFDM, fallback at ~7 dB: physical %s\n",
                static_cast<double>(2 * ofdm_active.size()) / 48000.0,
                std::isfinite(physical) ? (std::to_string(physical) + " dB").c_str() : "MISSING");
    return physical;
}

void checkGapCrashBurst(const char* path) {
    const auto heard = receiveBurstWithGapCrash();
    std::printf("static crash in the inter-chirp gap (%s frames): %zu of 3 frames\n", path,
                heard.size());
    check(heard.size() == 3 && heard[0] == "burst frame 1" && heard[1] == "burst frame 2" &&
              heard[2] == "burst frame 3",
          "a static crash in the gap does not end a burst whose frames say more follow");
}

// BUG-MCDPSK-TAIL-LOST-NO-ACK: a connected MC-DPSK burst of three frames whose third - the one
// carrying PHYSICAL_BURST_END - is lost (blanked to the background). The receiver delivers frames 1
// and 2, neither the turn's end, and must report the burst's end so the protocol acknowledges them;
// with the third frame on the air it reports nothing (the end-of-turn frame's own ACK answers).
struct TailLostOutcome {
    std::vector<bool> turn_complete;  // per delivered frame
    std::vector<int> tail_reports;    // frames delivered, per report
};

TailLostOutcome receiveBurstWithTailLost(bool lose_tail) {
    ModemEngine tx;
    tx.setLogPrefix("ALPHA");
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    tx.setMcDpskSessionAddresses(v2::hashCallsign("ALPHA"), v2::hashCallsign("BRAVO"));
    tx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);
    std::vector<Bytes> frames;
    for (int i = 0; i < 3; ++i) {
        auto f = v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(i + 1),
                                         "burst frame " + std::to_string(i + 1));
        f.flags |= (i < 2) ? v2::Flags::MORE_FRAG : v2::Flags::PHYSICAL_BURST_END;
        frames.push_back(f.serialize());
    }
    std::vector<float> burst = tx.transmitBurst(frames);
    if (lose_tail) {
        // The third frame's span: where a two-frame burst of the same frames ends, to the end.
        const std::vector<float> two = tx.transmitBurst({frames[0], frames[1]});
        auto lastVoiced = [](const std::vector<float>& s) {
            size_t i = s.size();
            while (i > 0 && std::abs(s[i - 1]) < 1e-6f) --i;
            return i;
        };
        const size_t end2 = lastVoiced(two);
        const size_t end3 = lastVoiced(burst);
        check(end3 > end2 + 48000 / 10, "the three-frame burst is one frame longer than the two");
        for (size_t i = end2; i < end3; ++i) burst[i] = 0.0f;
    }

    ModemEngine rx;
    rx.setSynchronousMode(true);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    rx.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    rx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);
    TailLostOutcome out;
    rx.setRawDataCallback([&](const Bytes&, bool turn_complete) {
        out.turn_complete.push_back(turn_complete);
    });
    rx.setMcDpskBurstTailLostCallback([&](int delivered) { out.tail_reports.push_back(delivered); });
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.insert(air.end(), 6 * 48000, 0.0f);
    std::mt19937 rng(23);
    std::normal_distribution<double> bg(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(bg(rng));
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return out;
}

void checkBurstTailLost() {
    const auto lost = receiveBurstWithTailLost(true);
    std::printf("burst with its end-of-turn frame lost: %zu frame(s) delivered, %zu tail report(s)%s\n",
                lost.turn_complete.size(), lost.tail_reports.size(),
                lost.tail_reports.empty() ? "" : (" of " + std::to_string(lost.tail_reports[0]) +
                                                  " frame(s)").c_str());
    check(lost.turn_complete.size() == 2 && !lost.turn_complete[0] && !lost.turn_complete[1],
          "frames 1 and 2 are delivered, neither the turn's end");
    check(lost.tail_reports.size() == 1 && lost.tail_reports[0] == 2,
          "the burst's end is reported once, with its two delivered frames");
    const auto whole = receiveBurstWithTailLost(false);
    check(whole.turn_complete.size() == 3 && whole.turn_complete[2] && whole.tail_reports.empty(),
          "a burst whose end-of-turn frame decodes reports no lost tail");
}

}  // namespace

// INV-SNR-READING-001: a frame reaches the protocol with its own SNR reading. A receiver on OFDM that
// hears an OFDM frame and then, through its listener decoder, an MC-DPSK frame (it does not cross:
// a control frame on the other waveform, or a frame before the protocol follows) gets each frame's
// reading tagged with the waveform it was read on. getStats() at the MC-DPSK delivery overlays the
// primary decoder's last OFDM reading (BUG-SNR-READING-OVERLAY): what the protocol read until
// 2026-12-11.
struct FrameReadingCase {
    std::vector<std::string> heard;
    std::vector<SnrReading> readings;
    std::vector<SNRSource> snapshot_sources;
};

FrameReadingCase readingTravelsWithFrame() {
    const SenderAudio audio = senderAudio();
    std::mt19937 rng(11);
    auto noisy = [&](const std::vector<float>& a, double snr_db) {
        double p = 0.0;
        size_t n = 0;
        for (float v : a) if (v != 0.0f) { p += static_cast<double>(v) * v; ++n; }
        p /= static_cast<double>(std::max<size_t>(1, n));
        std::normal_distribution<float> g(0.0f, static_cast<float>(
            std::sqrt(p / std::pow(10.0, snr_db / 10.0) * 24000.0 / 2900.0)));
        std::vector<float> out(a);
        for (float& v : out) v += g(rng);
        return out;
    };
    FrameReadingCase out;
    ModemEngine rx;
    rx.setLogPrefix("BRAVO");
    rx.setSynchronousMode(true);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    rx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4,
                              audio.ofdm_cw, 0, 0);
    rx.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    rx.setRxWaveformObservedCallback([](WaveformMode) {});  // the protocol does not follow (yet)
    rx.setRawDataCallback([&](const Bytes& data, bool, const SnrReading& reading) {
        out.heard.push_back(payloadText(data));
        out.readings.push_back(reading);
        out.snapshot_sources.push_back(rx.getStats().snr_source);
    });
    constexpr size_t kChunk = 960;
    auto feedAll = [&](const std::vector<float>& a) {
        for (size_t i = 0; i < a.size(); i += kChunk) {
            rx.feedAudio(a.data() + i, std::min(kChunk, a.size() - i));
            rx.processRxBuffer();
        }
    };
    const std::vector<float> silence(48000, 0.0f);
    feedAll(silence);
    feedAll(noisy(audio.ofdm, 15.0));
    feedAll(silence);
    feedAll(noisy(audio.mcdpsk, 10.0));
    feedAll(silence);
    feedAll(silence);
    return out;
}

void checkReadingTravelsWithFrame() {
    const auto c = readingTravelsWithFrame();
    for (size_t i = 0; i < c.heard.size(); ++i) {
        std::printf("frame %zu '%s': reading %.1f dB %s level=%s mod=%d; getStats() source=%s\n", i,
                    c.heard[i].c_str(), c.readings[i].db, snrSourceToString(c.readings[i].source),
                    readingLevelToString(c.readings[i].level), static_cast<int>(c.readings[i].mod),
                    snrSourceToString(c.snapshot_sources[i]));
    }
    check(c.heard.size() == 2 && c.heard[0] == kOfdmText && c.heard[1] == kMcText,
          "the OFDM frame, then the MC-DPSK frame through the listener decoder");
    if (c.heard.size() != 2) return;
    check(c.readings[0].source == SNRSource::OFDM_BROADBAND &&
              c.readings[0].level == ReadingLevel::Ofdm &&
              c.readings[0].mod == Modulation::QPSK && c.readings[0].rate == CodeRate::R1_4,
          "the OFDM frame's reading is an OFDM reading at its rung (QPSK R1/4)");
    check(c.readings[1].source == SNRSource::MCDPSK_IN_BAND &&
              c.readings[1].level == ReadingLevel::McDpskControl &&
              c.readings[1].mod == Modulation::MFSK16_FAST,
          "the MC-DPSK frame's reading is its own (16-FSK-F, on the control scale), not the "
          "primary decoder's last OFDM reading");
    check(c.readings[0].channel.estimated() && c.readings[1].channel.estimated(),
          "both frames carry their channel SNR (one scale)");
}

int main() {
    checkReadingTravelsWithFrame();
    checkGapCrashBurst("compact");
    checkBurstTailLost();
    {
        const float cfo = peerCfoWhileConnectIsDelivered();
        std::printf("peer CFO while the CONNECT is delivered: %.2f Hz (CONNECT at 7.30, NAK before it at 3.00)\n", cfo);
        check(std::isfinite(cfo) && std::abs(cfo - 7.3f) < 0.5f,
              "the session CFO seed is the handshake frame's own CFO, not the previous frame's");
        const float zero = peerCfoWhileConnectIsDelivered(0.0f);
        std::printf("peer CFO while a 0 Hz CONNECT is delivered: %.2f Hz\n", zero);
        check(std::isfinite(zero) && std::abs(zero) < 0.5f,
              "a peer measured at 0 Hz is a measurement: the session gets its CFO reference");
    }
    {
        const StrangerCfo st = peerCfoAroundStrangerConnect();
        std::printf("stranger's CONNECT (3.00 Hz): decoded=%d, peer CFO after it %.2f; "
                    "caller's CONNECT (7.30 Hz): decoded=%d, peer CFO %.2f\n",
                    st.stranger_decoded, st.after_stranger, st.caller_decoded, st.after_caller);
        check(st.stranger_decoded && !std::isfinite(st.after_stranger),
              "a stranger's CONNECT to another station sets no peer CFO (H8)");
        check(st.caller_decoded && std::isfinite(st.after_caller) &&
                  std::abs(st.after_caller - 7.3f) < 0.5f,
              "the caller's CONNECT to this station still seeds the peer CFO");
    }
    {
        check(!std::isfinite(peerCfoAfterToneConnectAck(7.3f, 200)) &&
                  !std::isfinite(peerCfoAfterToneConnectAck(7.3f, 12)),
              "the coarse tone CONNECT_ACK seeds no session CFO");
        const auto tone_heard = toneConnectAckSearch();
        std::printf("tone CONNECT_ACK: searched at %.2f Hz, heard at %.2f Hz\n",
                    tone_heard.prior_hz, tone_heard.offset_hz);
        // The acquisition range's hypotheses sit 1000 / (2 x 100 ms) = 5 Hz apart from 0 Hz: the
        // tone is heard on the nearest (5 Hz), within half a step of the link's 7.3 Hz.
        const float half_step_hz = 1000.0f / (4.0f * 100.0f);
        check(std::isfinite(tone_heard.offset_hz) &&
                  std::abs(tone_heard.offset_hz - 7.3f) <= half_step_hz + 0.01f &&
                  tone_heard.prior_hz == 0.0f,
              "the wait searches the acquisition range and hears the tone within half a step");
    }
    {
        const auto heard = robustSessionHearsFallbackAfterUpCrossing();
        check(heard.size() == 2 && heard[1] == "the fallback's MC-DPSK frame",
              "a session that started on MC-DPSK Robust hears the sender's ROBUST_MID fallback "
              "after following it up to OFDM");
    }
    {
        const auto fb = robustSessionHearsFallbackWithoutTheOfdmBurst();
        check(fb.heard.size() == 1 && fb.heard[0] == "the fallback's MC-DPSK frame",
              "a Robust session hears the sender's ROBUST_MID fallback without having seen the "
              "OFDM burst");
        check(fb.geometries.size() == 1 && fb.geometries[0] == 3,
              "and reports the peer's new geometry (3 codewords) so the session follows it");
    }
    {
        const float physical = listenerThroughOfdmSpellMeasuresFallbackPhysical();
        // The noise is set on the 16-FSK-F burst's own power (~7 dB); a 16-FSK physical SNR is
        // published on the DPSK scale, snr_scale::kMfskOverDbpskReadingDb under it
        // (BUG-MFSK-PHYSICAL-SNR-SCALE).
        const float on_burst = physical + snr_scale::kMfskOverDbpskReadingDb;
        check(std::isfinite(physical) && on_burst > 3.0f && on_burst < 11.0f,
              "a listener that sat through OFDM traffic measures the fallback frame's physical SNR "
              "(~7 dB on the burst, published on the DPSK scale)");
    }
    {
        const bool heard = connectedDqpskResponderHearsConnect();
        std::printf("connected DQPSK responder, repeated DBPSK CONNECT: %s\n",
                    heard ? "decoded" : "missed");
        check(heard, "a responder on a DQPSK session decodes the initiator's repeated CONNECT");
    }
    {
        const auto half_open = halfOpenResponderHearsMfskConnectRetry();
        std::printf("half-open responder, 16-FSK CONNECT retry: %d delivery(ies), %d as 16-FSK\n",
                    half_open.connects, half_open.mfsk);
        check(half_open.connects >= 1 && half_open.mfsk == half_open.connects,
              "a half-open responder hears the initiator's 16-FSK CONNECT retry");
        const int cancel_heard = halfOpenResponderHearsCancelDisconnect();
        std::printf("half-open responder, a cancelled call's DISCONNECT: %d delivery(ies)\n",
                    cancel_heard);
        check(cancel_heard >= 1,
              "a half-open responder hears the cancelled call's DISCONNECT (INV-CALL-CANCEL-001)");
    }
    const SenderAudio audio = senderAudio();
    check(!audio.mcdpsk.empty() && !audio.ofdm.empty(), "the sender produced both bursts");

    std::vector<WaveformMode> reports;
    const auto heard = receive(audio, reports, /*render_reads=*/true);
    check(heard.size() == 2, "dual-listen: both frames delivered");
    if (heard.size() == 2) {
        check(heard[0].text == kMcText && heard[0].receiver_waveform == WaveformMode::MC_DPSK,
              "the MC-DPSK frame reached a receiver already on MC-DPSK");
        check(heard[1].text == kOfdmText && heard[1].receiver_waveform == WaveformMode::OFDM_CHIRP,
              "the OFDM frame reached a receiver back on OFDM");
    }
    if (heard.size() == 2) {
        // The spell's MC-DPSK decoder never measured a fading index: its 0.0 is "unmeasured",
        // and the protocol must not read it as AWGN; the OFDM frame's LTS measured one.
        check(!heard[0].fading_measured && heard[1].fading_measured,
              "fading is unmeasured on the MC-DPSK frame, measured on the OFDM frame");
    }
    check(reports.size() == 2 && reports[0] == WaveformMode::MC_DPSK &&
              reports[1] == WaveformMode::OFDM_CHIRP,
          "each waveform reported once, before its frame");

    // BUG-LISTENER-WAITS-FOR-CONFIRMATION: a responder whose handshake is not confirmed yet (the
    // session started on OFDM and no OFDM frame got through) still hears the initiator's MC-DPSK
    // frame - the follow crossing that would confirm it. The listener used to wait for the
    // confirmation, so the crossing was never heard (half-open timeout after 240 s).
    std::vector<WaveformMode> pending_reports;
    const auto pending = receive(audio, pending_reports,
                                 /*render_reads=*/false, /*handshake_confirmed=*/false);
    std::printf("unconfirmed responder: %zu frame(s) heard\n", pending.size());
    check(!pending.empty() && pending[0].text == kMcText,
          "a responder awaiting handshake confirmation hears the initiator's MC-DPSK frame");

    std::printf("%s\n", failures == 0 ? "DualListenEngine: PASS" : "DualListenEngine: FAIL");
    return failures == 0 ? 0 : 1;
}
