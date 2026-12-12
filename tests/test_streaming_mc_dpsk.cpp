#include <thread>
#include <chrono>
#include <future>
#include "gui/modem/streaming_frame_policy.hpp"
#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ota_channel_core/channel.hpp"
#include "ota_channel_core/models.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "ultra/logging.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;

namespace {

std::vector<float> withSilence(const std::vector<float>& frame) {
    std::vector<float> audio;
    audio.resize(48000, 0.0f);  // 1s lead-in lets chirp search establish noise floor.
    audio.insert(audio.end(), frame.begin(), frame.end());
    audio.resize(audio.size() + 96000, 0.0f);  // trailing room for final decode.
    return audio;
}

bool feedInChunks(StreamingDecoder& decoder, const std::vector<float>& audio) {
    constexpr size_t kChunk = 4800;  // 100 ms audio chunks.
    for (size_t pos = 0; pos < audio.size(); pos += kChunk) {
        const size_t len = std::min(kChunk, audio.size() - pos);
        decoder.feedAudio(audio.data() + pos, len);
        decoder.processBuffer();
    }
    return decoder.hasFrame();
}

// A DATA frame rides the session's compact frame (INV-MCDPSK-FRAME-001): the encoder refuses
// MC-DPSK DATA outside a session, so both ends are given the session's addresses.
bool runLoopback(const char* name,
                 const MultiCarrierDPSKConfig& mc_config,
                 Modulation modulation,
                 const Bytes& serialized,
                 v2::FrameType expected_type,
                 bool awgn_channel = false,
                 float channel_snr_db = 20.0f) {
    const bool data_frame = expected_type == v2::FrameType::DATA;
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(mc_config);
    encoder.setDataMode(modulation, CodeRate::R1_4);
    encoder.setMcDpskCompactFrames(data_frame);

    auto samples = encoder.encodeFrame(serialized);
    if (samples.empty()) {
        std::cout << "FAIL: " << name << " encoder produced no samples\n";
        return false;
    }

    StreamingDecoder decoder;
    decoder.setLogPrefix("TEST");
    decoder.setMode(protocol::WaveformMode::MC_DPSK, true);
    decoder.setMCDPSKConfig(mc_config);
    // #72: handshake-negotiation frames (CONNECT/CONNECT_ACK) ride the fixed DBPSK
    // control profile — like OFDM's QPSK control profile — so they are peer-decodable
    // regardless of the negotiated DATA constellation. In production the receiver
    // decodes them while still at the default DBPSK control state (the data mode is
    // applied only AFTER the frame decodes). Mirror that: decode CONNECT at DBPSK.
    const bool handshake_frame = (expected_type == v2::FrameType::CONNECT ||
                                  expected_type == v2::FrameType::CONNECT_ACK);
    decoder.setDataMode(handshake_frame ? Modulation::DBPSK : modulation,
                        CodeRate::R1_4);
    if (data_frame) {
        decoder.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    }

    bool callback_seen = false;
    DecodeResult decoded;
    decoder.setFrameCallback([&](const DecodeResult& result) {
        if (result.success) {
            callback_seen = true;
            decoded = result;
        }
    });

    auto audio = withSilence(samples);
    if (awgn_channel) {
        ultra::ota_channel_core::SimulatedChannel channel;
        channel.setSeed(0x5a17u);
        channel.configure(channel_snr_db, ultra::ota_channel_core::ChannelType::AWGN);
        channel.transmitFromA(audio);
        audio = channel.receiveForB(audio.size());
    }
    feedInChunks(decoder, audio);

    while (decoder.hasFrame()) {
        auto result = decoder.getFrame();
        if (result.success) {
            callback_seen = true;
            decoded = result;
            break;
        }
    }

    if (!callback_seen) {
        std::cout << "FAIL: " << name << " streaming decoder did not recover MC-DPSK frame\n";
        return false;
    }
    if (decoded.frame_type != expected_type) {
        std::cout << "FAIL: " << name << " decoded frame type mismatch\n";
        return false;
    }

    if (data_frame) {
        const auto sent = v2::DataFrame::deserialize(serialized);
        const auto got = v2::DataFrame::deserialize(decoded.frame_data);
        if (!sent || !got || got->payload != sent->payload || got->seq != sent->seq ||
            got->src_hash != sent->src_hash || got->dst_hash != sent->dst_hash) {
            std::cout << "FAIL: " << name << " frame payload mismatch\n";
            return false;
        }
    }
    if (expected_type == v2::FrameType::CONNECT &&
        !v2::ConnectFrame::deserialize(decoded.frame_data)) {
        std::cout << "FAIL: " << name << " CONNECT frame did not parse\n";
        return false;
    }
    if (decoded.snr_source != SNRSource::MCDPSK_IN_BAND ||
        !std::isfinite(decoded.snr_db) || decoded.snr_db <= 1.0f) {
        std::cout << "FAIL: " << name << " MC-DPSK connected SNR invalid: "
                  << decoded.snr_db << " dB ("
                  << snrSourceToString(decoded.snr_source) << ")\n";
        return false;
    }
    std::cout << name << " MC-DPSK connected SNR="
              << decoded.snr_db << " dB ("
              << snrSourceToString(decoded.snr_source) << ")\n";

    return true;
}

// INV-RX-LEVEL-001: an idle receiver hears a caller's CONNECT 30 dB under the transmit level (a quiet
// sound-card input) - no receive decision reads a level. (A PING until 2026-12-10, when the CONNECT
// began to open the call.)
bool runLowAmplitudeConnect(const char* name,
                            const MultiCarrierDPSKConfig& mc_config,
                            const Bytes& connect_serialized,
                            float amplitude_scale) {
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(mc_config);
    encoder.setDataMode(Modulation::DBPSK, CodeRate::R1_4);

    auto samples = encoder.encodeFrame(connect_serialized);
    if (samples.empty()) {
        std::cout << "FAIL: " << name << " encoder produced no CONNECT samples\n";
        return false;
    }
    for (auto& s : samples) {
        s *= amplitude_scale;
    }

    StreamingDecoder decoder;
    decoder.setLogPrefix("TEST");
    decoder.setMode(protocol::WaveformMode::MC_DPSK, false);
    decoder.setMCDPSKConfig(mc_config);
    decoder.setDataMode(Modulation::DBPSK, CodeRate::R1_4);

    auto audio = withSilence(samples);
    feedInChunks(decoder, audio);

    bool connect_seen = false;
    while (decoder.hasFrame()) {
        auto result = decoder.getFrame();
        if (result.success && result.frame_type == v2::FrameType::CONNECT) {
            connect_seen = true;
            break;
        }
    }

    if (!connect_seen) {
        std::cout << "FAIL: " << name << " low-amplitude CONNECT was not decoded\n";
        return false;
    }

    return true;
}

// INV-MCDPSK-RATE-001: the sender changes constellation between bursts on the receiver's command,
// and a lost command leaves the receiver configured for another rung. A control frame (a turn token
// here; the session's DATA is compact and has its own rung search, "compact DQPSK burst at a DBPSK
// receiver") whose first codeword fails at the configured rung is re-demodulated at the other rungs
// (decodeMcDpskFrameAtOtherRung) and decodes. Until 2026-12-04 this was a 3-frame v2 DATA
// burst; the v2 DATA chain is gone, the retry serves control frames.
bool runControlFrameConstellationRetry(Modulation tx_mod, Modulation rx_configured) {
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    encoder.setDataMode(tx_mod, CodeRate::R1_4);
    // The frame must arrive byte-identical, payload included (a hand-written control list once let
    // a dead v2 DATA patch rewrite TURNOVER / TURN_REQUEST / FILE_CANCEL payload bytes).
    const Bytes sent = v2::ControlFrame::makeTurnRequest("ALPHA", "BRAVO").serialize();
    const auto samples = encoder.encodeFrame(sent);
    if (samples.empty()) {
        std::cout << "FAIL: constellation retry: encoder produced no samples\n";
        return false;
    }
    StreamingDecoder decoder;
    decoder.setLogPrefix("TEST");
    decoder.setMode(protocol::WaveformMode::MC_DPSK, true);
    decoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    decoder.setDataMode(rx_configured, CodeRate::R1_4);
    decoder.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    // The other rungs are tried BEFORE the receiver waits a 16-FSK frame's span (~7 s of audio) for
    // a lost 16-FSK data frame: 2.5 s of audio after the frame is enough (the wait-first order needed
    // ~8 s, every rung mismatch cost a turnaround that long).
    auto audio = withSilence(samples);
    audio.resize(audio.size() + 5 * 48000 / 2, 0.0f);
    feedInChunks(decoder, audio);
    bool got = false;
    while (decoder.hasFrame()) {
        const auto r = decoder.getFrame();
        const auto ctrl = v2::ControlFrame::deserialize(r.frame_data);
        if (r.success && ctrl && ctrl->type == v2::FrameType::TURN_REQUEST &&
            ctrl->src_hash == v2::hashCallsign("ALPHA") &&
            ctrl->dst_hash == v2::hashCallsign("BRAVO") && r.frame_data == sent) {
            got = true;
        }
    }
    const bool rung_ok = decoder.lastMcDpskRxModulation() == tx_mod;
    std::cout << (got && rung_ok ? "" : "FAIL: ") << "TURN_REQUEST at "
              << modulationToString(tx_mod) << " at a " << modulationToString(rx_configured)
              << " receiver: " << (got ? "decoded" : "lost") << " (recorded rung "
              << modulationToString(decoder.lastMcDpskRxModulation()) << ")\n";
    return got && rung_ok;
}

// MC-DPSK rate change: a frame the receiver cannot decode is reported, with the burst's
// constellation, so the receiver's rate controller sees the loss even when nothing is delivered.
bool runLostFrameReport() {
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    encoder.setDataMode(Modulation::DBPSK, CodeRate::R1_4);
    encoder.setFixedFrameCodewords(3);
    encoder.setMcDpskCompactFrames(true);
    std::vector<Bytes> serialized_frames;
    for (uint16_t i = 0; i < 3; ++i) {
        Bytes payload(50, static_cast<uint8_t>(0x20 + i));
        auto frame = v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(80 + i),
                                             payload, CodeRate::R1_4);
        frame.flags = static_cast<uint8_t>(
            v2::Flags::VERSION_V2 | (i + 1 < 3 ? v2::Flags::MORE_FRAG : v2::Flags::NONE));
        serialized_frames.push_back(frame.serialize());
    }
    auto samples = encoder.encodeBurstLight(serialized_frames);
    // Replace the last 30 % of the burst (inside the third frame) with noise of the same power:
    // energy where a frame is due, nothing decodable.
    double power = 0.0;
    for (float v : samples) power += static_cast<double>(v) * v;
    const float rms = static_cast<float>(std::sqrt(power / static_cast<double>(samples.size())));
    uint32_t lcg = 12345u;
    for (size_t i = samples.size() * 7 / 10; i < samples.size(); ++i) {
        lcg = lcg * 1664525u + 1013904223u;
        const float u = static_cast<float>((lcg >> 8) & 0xFFFF) / 65535.0f - 0.5f;
        samples[i] = u * rms * 3.46f;  // uniform, same RMS
    }

    StreamingDecoder decoder;
    decoder.setLogPrefix("TEST");
    decoder.setMode(protocol::WaveformMode::MC_DPSK, true);
    decoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    decoder.setDataMode(Modulation::DBPSK, CodeRate::R1_4);
    decoder.setFixedFrameCodewords(3);
    decoder.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    std::vector<int> lost;
    decoder.setMcDpskFrameLostCallback([&](int modulation) { lost.push_back(modulation); });
    feedInChunks(decoder, withSilence(samples));
    size_t decoded = 0;
    while (decoder.hasFrame()) {
        auto result = decoder.getFrame();
        if (result.success && v2::isDataFrame(result.frame_type)) ++decoded;
    }
    if (lost.empty() || decoded >= serialized_frames.size()) {
        std::cout << "FAIL: lost-frame report: " << lost.size() << " report(s), " << decoded
                  << " frame(s) decoded\n";
        return false;
    }
    for (int m : lost) {
        if (m != static_cast<int>(Modulation::DBPSK)) {
            std::cout << "FAIL: lost-frame report carried constellation " << m << "\n";
            return false;
        }
    }
    std::cout << "lost-frame report: " << decoded << " decoded, " << lost.size()
              << " loss report(s) at DBPSK\n";
    return true;
}

// Compact MC-DPSK DATA frames (protocol/mcdpsk_frame.hpp): a 3-frame burst of single-codeword
// frames; optionally the middle frame replaced by noise (frames 1 and 3 must still decode: the
// frame length is fixed, so a failure no longer ends the burst); optionally sent at DQPSK to a
// receiver configured for DBPSK.
// A sender that dropped to 16-FSK under a faster receiver: it does so only after its peer went silent
// (its second silent timeout in a row, or a TURN_REQUEST retry that then took the turn), so the
// receiver arms its 16-FSK look-ahead from its second consecutive failed burst start
// (StreamingDecoder::mcDpskMfskLookaheadWanted). Three 16-FSK bursts: at least the third decodes.
// rx_mod 16-FSK-F is a dual-listen listener's rung (ROBUST_MID, ModemEngine::configureListener):
// BUG-LISTENER-MFSK-LOOKAHEAD-AFTER-TURNOVER (a listener never armed it and lost every 16-FSK frame).
// listener: the decoder runs in the listener role (its lost first frames continue only on MC-DPSK
// training evidence, BUG-LISTENER-CONTINUES-FADED-ANCHOR).
bool runMfskBurstsAtReceiver(Modulation rx_mod, bool listener = false) {
    const uint32_t alpha = v2::hashCallsign("ALPHA");
    const uint32_t bravo = v2::hashCallsign("BRAVO");
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    encoder.setDataMode(Modulation::MFSK16, CodeRate::R1_4);
    encoder.setFixedFrameCodewords(3);
    encoder.setMcDpskCompactFrames(true);
    std::vector<float> air(48000, 0.0f);
    for (uint16_t b = 0; b < 3; ++b) {
        Bytes payload(52, static_cast<uint8_t>(0x21 + b));
        auto frame = v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(400 + b),
                                             payload, CodeRate::R1_4);
        const auto burst = encoder.encodeBurstLight({frame.serialize()});
        air.insert(air.end(), burst.begin(), burst.end());
        air.resize(air.size() + 4 * 48000, 0.0f);  // the ACK turn
    }
    air.resize(air.size() + 12 * 48000, 0.0f);
    StreamingDecoder decoder;
    decoder.setLogPrefix("TEST");
    decoder.setMode(protocol::WaveformMode::MC_DPSK, true);
    decoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    decoder.setDataMode(rx_mod, CodeRate::R1_4);
    decoder.setFixedFrameCodewords(3);
    decoder.setMcDpskSessionAddresses(bravo, alpha);
    decoder.setRealTimeAudio(true);
    decoder.setDualListenListener(listener);
    feedInChunks(decoder, air);
    std::vector<uint16_t> seqs;
    while (decoder.hasFrame()) {
        auto r = decoder.getFrame();
        if (!r.success || !v2::isDataFrame(r.frame_type)) continue;
        if (auto f = v2::DataFrame::deserialize(r.frame_data)) seqs.push_back(f->seq);
    }
    const bool ok = !seqs.empty() && seqs.back() == 402;
    std::cout << (ok ? "" : "FAIL: ") << "16-FSK bursts at a " << modulationToString(rx_mod)
              << " receiver: " << seqs.size()
              << " decoded" << (seqs.empty() ? "" : ", last seq ") << (seqs.empty() ? 0 : seqs.back())
              << "\n";
    return ok;
}

// BUG-MCDPSK-REBUILD-DROPS-MODULATION: a sender whose
// follow crossed OFDM -> MC-DPSK got its data mode (16-FSK-F) and THEN a carrier/symbol config of
// another bits-per-symbol; the config rebuilt the waveform at the config's constellation (DQPSK)
// while the encoder still called it 16-FSK-F. Every frame went out 11 dB too weak and the peer
// never decoded one. The rebuilt waveform must send the session's constellation: the same frame,
// sample for sample, as an encoder configured in the usual order.
bool runRebuildKeepsModulation() {
    auto frameFor = [](StreamingEncoder& e) {
        auto frame = v2::DataFrame::makeData("ALPHA", "BRAVO", 9, Bytes(52, 0x5A), CodeRate::R1_4);
        return e.encodeBurstLight({frame.serialize()});
    };
    StreamingEncoder reference;
    reference.setMode(protocol::WaveformMode::MC_DPSK);
    reference.setMCDPSKConfig(mc_dpsk_presets::robust());
    reference.setDataMode(Modulation::MFSK16_FAST, CodeRate::R1_4);
    reference.setFixedFrameCodewords(3);
    reference.setMcDpskCompactFrames(true);
    const auto want = frameFor(reference);

    // The crossing's order (Connection -> ModemEngine): config, waveform, data mode, then the
    // session profile's config again with another bits-per-symbol.
    StreamingEncoder crossing;
    crossing.setMode(protocol::WaveformMode::OFDM_CHIRP);
    crossing.setMCDPSKConfig(mc_dpsk_presets::robust_mid());
    crossing.setMode(protocol::WaveformMode::MC_DPSK);
    crossing.setDataMode(Modulation::MFSK16_FAST, CodeRate::R1_4);
    crossing.setMCDPSKConfig(mc_dpsk_presets::robust());
    crossing.setFixedFrameCodewords(3);
    crossing.setMcDpskCompactFrames(true);
    const auto got = frameFor(crossing);

    // And a narrowband/wideband control switch rebuilds it too.
    crossing.setNarrowbandControl(false);
    const auto got_after_control = frameFor(crossing);

    const bool ok = got.size() == want.size() && got_after_control.size() == want.size();
    std::cout << (ok ? "" : "FAIL: ") << "rebuilt MC-DPSK waveform keeps 16-FSK-F: " << got.size()
              << " / " << got_after_control.size() << " samples (want " << want.size() << ")\n";
    return ok;
}

// BUG-DISCONNECT-LOST-IN-FADE follow-up: the robust last DISCONNECT is a v2 CONTROL frame at 16-FSK-F
// on the listener's geometry; a connected MC-DPSK decoder configured exactly as the dual-listen
// listener (ModemEngine::configureListener: real-time audio, the listener role) must decode it, and
// within kListenerControlLatencyS of its end (a DISCONNECT / TURN_REQUEST retry follows 8 s after).
// faded: each OFDM frame faded past its dual chirp (BUG-LISTENER-CONTINUES-FADED-ANCHOR, TNC ITU Good
// 5 dB): noise ~10 dB under the frame replaces its LTS pair and payload, so the anchor test reads no
// pair, the training test no MC-DPSK training, and the lock fails as a weak MC-DPSK first frame.
constexpr double kListenerControlLatencyS = 4.0;
bool runControlFrameAtListener(Modulation tx_mod, float snr_db, int ofdm_frames_before = 0,
                               float cfo_hz = 0.0f, int gap_s = 3, bool faded = false) {
    const uint32_t alpha = v2::hashCallsign("ALPHA");
    const uint32_t bravo = v2::hashCallsign("BRAVO");
    MultiCarrierDPSKConfig mc = mc_dpsk_presets::robust();
    mc.num_carriers = 8;
    mc.samples_per_symbol = 1024;
    mc.bits_per_symbol = 1;
    StreamingEncoder encoder;
    encoder.setMCDPSKConfig(mc);
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setDataMode(tx_mod, CodeRate::R1_4);
    const Bytes frame = v2::ControlFrame::makeDisconnect("ALPHA", "BRAVO").serialize();
    const auto tx = encoder.encodeFrame(frame);
    std::vector<float> audio(48000, 0.0f);
    // The session's OFDM frames first: their dual chirps are the MC-DPSK chirps, so a listener
    // locks each one and fails it (what a listener does all session long).
    if (ofdm_frames_before > 0) {
        ModemConfig cfg;
        cfg.fft_size = 1024;
        cfg.num_carriers = 59;
        cfg.sample_rate = 48000;
        cfg.center_freq = 1500.0f;
        cfg.modulation = Modulation::QPSK;
        cfg.code_rate = CodeRate::R1_2;
        cfg.use_pilots = true;
        StreamingEncoder ofdm;
        ofdm.setMode(protocol::WaveformMode::OFDM_CHIRP);
        ofdm.setOFDMConfig(cfg);
        ofdm.setDataMode(Modulation::QPSK, CodeRate::R1_2);
        auto ctl = ofdm.encodeFrame(
            v2::ControlFrame::makeTurnRequest("ALPHA", "BRAVO").serialize());
        if (faded) {
            const size_t preamble = ofdm.getWaveform()->generatePreamble().size();
            const size_t symbol = static_cast<size_t>(ofdm.getWaveform()->getSamplesPerSymbol());
            size_t first = 0;
            while (first < ctl.size() && ctl[first] == 0.0f) ++first;
            const size_t chirp_end = first + preamble - 2 * symbol;  // the LTS pair starts here
            double power = 0.0;
            for (size_t i = first; i < ctl.size(); ++i) power += ctl[i] * ctl[i];
            const double rms = std::sqrt(power / static_cast<double>(ctl.size() - first));
            uint32_t lcg = 9157u;
            auto gauss = [&lcg]() {
                double acc = 0.0;
                for (int k = 0; k < 12; ++k) {
                    lcg = lcg * 1664525u + 1013904223u;
                    acc += static_cast<double>((lcg >> 8) & 0xFFFF) / 65535.0;
                }
                return acc - 6.0;
            };
            for (size_t i = chirp_end; i < ctl.size(); ++i) {
                ctl[i] = static_cast<float>(0.316 * rms * gauss());
            }
        }
        for (int i = 0; i < ofdm_frames_before; ++i) {
            audio.insert(audio.end(), ctl.begin(), ctl.end());
            audio.resize(audio.size() + static_cast<size_t>(gap_s) * 48000, 0.0f);
        }
    }
    audio.insert(audio.end(), tx.begin(), tx.end());
    const size_t tx_end = audio.size();
    audio.resize(audio.size() + 8 * 48000, 0.0f);
    ultra::ota_channel_core::SimulatedChannel channel;
    channel.setSeed(77);
    channel.configure(snr_db, ultra::ota_channel_core::ChannelType::AWGN);
    channel.transmitFromA(audio);
    auto rx = channel.receiveForB(audio.size());
    if (cfo_hz != 0.0f) {  // the dial offset a real link carries (the session's 7.3 Hz)
        ultra::ota_channel_core::ChannelConfig cfg;
        cfg.type = ultra::ota_channel_core::ChannelType::PASSTHROUGH;
        cfg.cfo_hz = cfo_hz;
        ultra::ota_channel_core::RngRoot root(0x77u);
        auto shift = ultra::ota_channel_core::createChannelModel(cfg, root, "cfo");
        std::vector<float> shifted;
        shift->process(std::span<const float>(rx.data(), rx.size()), 0, shifted);
        rx = std::move(shifted);
    }

    StreamingDecoder decoder;
    decoder.setLogPrefix("LISTENER");
    if (cfo_hz != 0.0f) decoder.setKnownCFO(cfo_hz);
    decoder.setMode(protocol::WaveformMode::MC_DPSK, /*connected=*/true);
    decoder.setMCDPSKConfig(mc);
    decoder.setDataMode(Modulation::MFSK16_FAST, CodeRate::R1_4);  // ROBUST_MID
    decoder.setFixedFrameCodewords(3);
    decoder.setMcDpskSessionAddresses(bravo, alpha);
    decoder.setRealTimeAudio(true);
    decoder.setDualListenListener(true);
    bool got = false;
    size_t fed_at_decode = 0;
    constexpr size_t kChunk = 4800;  // 100 ms, as feedInChunks
    for (size_t pos = 0; pos < rx.size(); pos += kChunk) {
        const size_t len = std::min(kChunk, rx.size() - pos);
        decoder.feedAudio(rx.data() + pos, len);
        decoder.processBuffer();
        while (decoder.hasFrame()) {
            const auto r = decoder.getFrame();
            const auto h = v2::parseHeader(r.frame_data);
            if (!got && r.success && h.valid && h.type == v2::FrameType::DISCONNECT) {
                got = true;
                fed_at_decode = pos + len;
            }
        }
    }
    const double latency_s =
        got ? (static_cast<double>(fed_at_decode) - static_cast<double>(tx_end)) / 48000.0 : -1.0;
    const bool prompt = got && latency_s <= kListenerControlLatencyS;
    // Every OFDM frame's chirp lock is dropped as an OFDM anchor: none counts as a failed MC-DPSK
    // first frame (the 16-FSK look-ahead and the lost-first-frame continuation key on those).
    // (A faded frame shows no anchor: its lock fails as an MC-DPSK first frame instead.)
    const size_t dropped = decoder.ofdmAnchorLocksDroppedForTesting();
    const bool anchors_ok = faded || dropped >= static_cast<size_t>(ofdm_frames_before);
    const bool ok = prompt && anchors_ok;
    std::cout << (ok ? "" : "FAIL: ") << "DISCONNECT at " << modulationToString(tx_mod)
              << " on the listener, AWGN " << snr_db << " dB after " << ofdm_frames_before
              << (faded ? " faded" : "") << " OFDM frame(s): "
              << (got ? "decoded " + std::to_string(latency_s).substr(0, 4) + " s after its end"
                      : std::string("lost"))
              << ", " << dropped << " OFDM anchor lock(s) dropped\n";
    return ok;
}

// corrupt_frame: the frame (0-based) replaced by noise of its own power (corrupt_middle = 1).
// Frame 0 lost (BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST): the burst continues at its fixed positions.
bool runCompactBurst(const char* name, Modulation tx_mod, bool corrupt_middle,
                     Modulation rx_mod = Modulation::DBPSK, uint16_t n_frames = 3,
                     int corrupt_frame = -1) {
    if (corrupt_middle) corrupt_frame = 1;
    const bool corrupt = corrupt_frame >= 0;
    const uint32_t alpha = v2::hashCallsign("ALPHA");
    const uint32_t bravo = v2::hashCallsign("BRAVO");
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    encoder.setDataMode(tx_mod, CodeRate::R1_4);
    encoder.setFixedFrameCodewords(3);
    encoder.setMcDpskCompactFrames(true);
    std::vector<Bytes> serialized_frames;
    for (uint16_t i = 0; i < n_frames; ++i) {
        Bytes payload(52);
        for (size_t j = 0; j < payload.size(); ++j) payload[j] = static_cast<uint8_t>(0x11 * (i + 1) + j);
        auto frame = v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(300 + i),
                                             payload, CodeRate::R1_4);
        frame.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG);
        serialized_frames.push_back(frame.serialize());
    }
    auto samples = encoder.encodeBurstLight(serialized_frames);
    // 3 x 648 air bits per frame (half for 16-FSK-F): on 8 carriers (DBPSK, DQPSK) or 4 bits per
    // symbol time (16-FSK).
    const size_t bits_per_symbol_time =
        protocol::connection_policy::mcDpskBitsPerSymbolTime(tx_mod, 8);
    const size_t air_bits =
        static_cast<size_t>(protocol::mcdpsk_frame::airBitsFor(3, tx_mod));
    const size_t frame_samples =
        ((air_bits + bits_per_symbol_time - 1) / bits_per_symbol_time) * 1024;
    if (samples.size() <= n_frames * frame_samples) {
        std::cout << "FAIL: " << name << ": burst shorter than three frames\n";
        return false;
    }
    if (corrupt && corrupt_frame == 0) {
        // A fade (BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST): the first frame 40 dB down, the burst
        // under white noise 10 dB below the frames' level per sample (~19 dB in-band: the frame reads
        // ~-21 dB), so it fails for lack of signal while its neighbours decode.
        const size_t start = samples.size() - static_cast<size_t>(n_frames) * frame_samples;
        double power = 0.0;
        for (size_t i = start; i < samples.size(); ++i) power += samples[i] * samples[i];
        const double rms = std::sqrt(power / static_cast<double>(samples.size() - start));
        for (size_t i = start; i < start + frame_samples; ++i) samples[i] *= 0.01f;  // -40 dB
        uint32_t lcg = 4242u;
        auto gauss = [&lcg]() {
            double acc = 0.0;
            for (int k = 0; k < 12; ++k) {
                lcg = lcg * 1664525u + 1013904223u;
                acc += static_cast<double>((lcg >> 8) & 0xFFFF) / 65535.0;
            }
            return acc - 6.0;  // ~N(0, 1)
        };
        samples = withSilence(samples);
        for (auto& v : samples) v += static_cast<float>(rms * 0.316 * gauss());  // -10 dB
    } else if (corrupt) {
        const size_t start = samples.size() - static_cast<size_t>(n_frames - corrupt_frame) * frame_samples;
        double power = 0.0;
        for (size_t i = start; i < start + frame_samples; ++i) power += samples[i] * samples[i];
        const float rms = static_cast<float>(std::sqrt(power / static_cast<double>(frame_samples)));
        uint32_t lcg = 777u;
        for (size_t i = start; i < start + frame_samples; ++i) {
            lcg = lcg * 1664525u + 1013904223u;
            samples[i] = (static_cast<float>((lcg >> 8) & 0xFFFF) / 65535.0f - 0.5f) * rms * 3.46f;
        }
    }

    StreamingDecoder decoder;
    decoder.setLogPrefix("TEST");
    decoder.setMode(protocol::WaveformMode::MC_DPSK, true);
    decoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    decoder.setDataMode(rx_mod, CodeRate::R1_4);
    decoder.setFixedFrameCodewords(3);
    decoder.setMcDpskSessionAddresses(bravo, alpha);
    int lost = 0;
    decoder.setMcDpskFrameLostCallback([&](int) { ++lost; });
    // Listen-before-ACK geometry: when each frame reaches the protocol, the decoder publishes
    // the burst's remaining air time (the next frame's end) until the window's last frame.
    std::vector<uint64_t> air_remaining_at_frame;
    decoder.setFrameCallback([&](const DecodeResult& r) {
        if (r.success && v2::isDataFrame(r.frame_type)) {
            air_remaining_at_frame.push_back(decoder.burstAirSamplesRemaining());
        }
    });
    feedInChunks(decoder, (corrupt && corrupt_frame == 0) ? samples : withSilence(samples));
    if (!corrupt && n_frames == 3 &&
        (air_remaining_at_frame.size() != 3 || air_remaining_at_frame[0] == 0 ||
         air_remaining_at_frame[1] == 0 || air_remaining_at_frame[2] != 0)) {
        std::cout << "FAIL: " << name << ": burst air end not published per frame (";
        for (auto v : air_remaining_at_frame) std::cout << v << " ";
        std::cout << ")\n";
        return false;
    }
    std::vector<uint16_t> seqs;
    while (decoder.hasFrame()) {
        auto result = decoder.getFrame();
        if (!result.success || !v2::isDataFrame(result.frame_type)) continue;
        auto frame = v2::DataFrame::deserialize(result.frame_data);
        if (!frame) continue;
        // Each frame reports the SNR the session's rate decisions use (as a v2 frame does).
        if (result.snr_source != SNRSource::MCDPSK_IN_BAND || !std::isfinite(result.snr_db)) {
            std::cout << "FAIL: " << name << ": frame " << frame->seq << " reports SNR source "
                      << snrSourceToString(result.snr_source) << "\n";
            return false;
        }
        const auto expect = v2::DataFrame::deserialize(serialized_frames[frame->seq - 300]);
        if (frame->seq < 300 || frame->seq >= 300 + n_frames || !expect || frame->payload != expect->payload ||
            frame->src_hash != alpha || frame->dst_hash != bravo) {
            std::cout << "FAIL: " << name << ": frame " << frame->seq << " does not match\n";
            return false;
        }
        seqs.push_back(frame->seq);
    }
    std::vector<uint16_t> want;
    for (uint16_t i = 0; i < n_frames; ++i) {
        if (!(corrupt && i == corrupt_frame)) want.push_back(static_cast<uint16_t>(300 + i));
    }
    if (seqs != want || (corrupt && lost != 1) || (!corrupt && lost != 0)) {
        std::cout << "FAIL: " << name << ": decoded " << seqs.size() << " frame(s), " << lost
                  << " loss report(s)\n";
        return false;
    }
    std::cout << name << ": " << seqs.size() << " frames decoded, " << lost << " loss\n";
    return true;
}

// Per-frame physical SNR (handoff §2, per-frame semantics): every frame of a compact burst reports
// the power ratio of ITS OWN span. The middle frame goes out 6 dB down; a receiver that re-publishes
// the first frame's training snapshot for the continuations (reading e.g. "physical
// 4.7 dB x3" on a 20 dB channel) reads all three alike. Also through the
// first-frame constellation retry (a DQPSK burst at a DBPSK receiver), whose re-demodulated first
// frame must keep its own reading.
bool runCompactBurstPhysicalPerFrame(Modulation tx_mod, Modulation rx_configured) {
    const char* name = tx_mod == rx_configured ? "per-frame physical SNR"
                                               : "per-frame physical SNR through the retry";
    const uint32_t alpha = v2::hashCallsign("ALPHA");
    const uint32_t bravo = v2::hashCallsign("BRAVO");
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    encoder.setDataMode(tx_mod, CodeRate::R1_4);
    encoder.setFixedFrameCodewords(3);
    encoder.setMcDpskCompactFrames(true);
    std::vector<Bytes> frames;
    for (uint16_t i = 0; i < 3; ++i) {
        auto frame = v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(700 + i),
                                             Bytes(48, static_cast<uint8_t>(0x30 + i)), CodeRate::R1_4);
        frame.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG);
        frames.push_back(frame.serialize());
    }
    auto samples = encoder.encodeBurstLight(frames);
    const int bits = tx_mod == Modulation::DBPSK ? 1 : 2;
    const size_t frame_samples =
        static_cast<size_t>(((3 * 648 + 8 * bits - 1) / (8 * bits)) * 1024);
    if (samples.size() <= 3 * frame_samples) {
        std::cout << "FAIL: " << name << ": burst shorter than three frames\n";
        return false;
    }
    for (size_t i = samples.size() - 2 * frame_samples; i < samples.size() - frame_samples; ++i) {
        samples[i] *= 0.5f;  // the middle frame 6.02 dB down
    }
    auto audio = withSilence(samples);
    ultra::ota_channel_core::SimulatedChannel channel;
    channel.setSeed(0x2718u);
    channel.configure(20.0f, ultra::ota_channel_core::ChannelType::AWGN);
    channel.transmitFromA(audio);
    audio = channel.receiveForB(audio.size());

    StreamingDecoder decoder;
    decoder.setLogPrefix("TEST");
    decoder.setMode(protocol::WaveformMode::MC_DPSK, true);
    decoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    decoder.setDataMode(rx_configured, CodeRate::R1_4);
    decoder.setFixedFrameCodewords(3);
    decoder.setMcDpskSessionAddresses(bravo, alpha);
    feedInChunks(decoder, audio);
    std::vector<float> physical(3, NAN);
    while (decoder.hasFrame()) {
        auto result = decoder.getFrame();
        if (!result.success || !v2::isDataFrame(result.frame_type)) continue;
        auto frame = v2::DataFrame::deserialize(result.frame_data);
        if (!frame || frame->seq < 700 || frame->seq > 702) continue;
        if (result.has_physical_snr_db) physical[frame->seq - 700] = result.physical_snr_db;
    }
    std::cout << name << ": physical " << physical[0] << " / " << physical[1] << " / "
              << physical[2] << " dB\n";
    for (float p : physical) {
        if (!std::isfinite(p)) {
            std::cout << "FAIL: " << name << ": a decoded frame carries no physical SNR\n";
            return false;
        }
    }
    // Frames 1 and 3 share the channel; frame 2 is 6 dB down (the noise reference is the burst's).
    if (std::fabs(physical[0] - physical[2]) > 2.0f || physical[2] - physical[1] < 4.0f ||
        physical[2] - physical[1] > 8.0f || physical[0] < 15.0f) {
        std::cout << "FAIL: " << name << ": readings are not each frame's own\n";
        return false;
    }
    return true;
}

// MC-DPSK rate change: the up-step's evidence. A compact DBPSK burst through AWGN; the receiver
// re-decodes the first frame with 4x the in-band noise. At 20 dB that still decodes (DQPSK would);
// at -4 dB DBPSK decodes but the 4x-noise copy does not (DQPSK would not).
bool runMarginTest(float snr_db, bool expect_margin) {
    const uint32_t alpha = v2::hashCallsign("ALPHA");
    const uint32_t bravo = v2::hashCallsign("BRAVO");
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    encoder.setDataMode(Modulation::MFSK16_FAST, CodeRate::R1_4);
    encoder.setFixedFrameCodewords(3);
    encoder.setMcDpskCompactFrames(true);
    std::vector<Bytes> frames;
    for (uint16_t i = 0; i < 2; ++i) {
        auto frame = v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(500 + i),
                                             Bytes(40, static_cast<uint8_t>(0x5A + i)), CodeRate::R1_4);
        frame.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG);
        frames.push_back(frame.serialize());
    }
    auto audio = withSilence(encoder.encodeBurstLight(frames));
    ultra::ota_channel_core::SimulatedChannel channel;
    channel.setSeed(0x3141u);
    channel.configure(snr_db, ultra::ota_channel_core::ChannelType::AWGN);
    channel.transmitFromA(audio);
    audio = channel.receiveForB(audio.size());

    StreamingDecoder decoder;
    decoder.setLogPrefix("TEST");
    decoder.setMode(protocol::WaveformMode::MC_DPSK, true);
    decoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    decoder.setDataMode(Modulation::MFSK16_FAST, CodeRate::R1_4);
    decoder.setFixedFrameCodewords(3);
    decoder.setMcDpskSessionAddresses(bravo, alpha);
    std::vector<int> margins;
    decoder.setMcDpskMarginCallback([&](bool m) { margins.push_back(m ? 1 : 0); });
    feedInChunks(decoder, audio);
    size_t decoded = 0;
    while (decoder.hasFrame()) {
        auto result = decoder.getFrame();
        if (result.success && v2::isDataFrame(result.frame_type)) ++decoded;
    }
    if (decoded == 0 || margins.size() != 1 || (margins[0] == 1) != expect_margin) {
        std::cout << "FAIL: margin test at " << snr_db << " dB: " << decoded << " decoded, "
                  << margins.size() << " margin report(s), first="
                  << (margins.empty() ? -1 : margins[0]) << "\n";
        return false;
    }
    std::cout << "margin test at " << snr_db << " dB: " << decoded << " decoded, margin "
              << (margins[0] ? "yes" : "no") << "\n";
    return true;
}

bool runContinuousBurstLoopback() {
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(mc_dpsk_presets::level8());
    encoder.setDataMode(Modulation::DQPSK, CodeRate::R1_4);
    encoder.setMcDpskCompactFrames(true);

    const std::vector<size_t> payload_sizes{32, 50, 50};
    std::vector<Bytes> serialized_frames;
    for (uint16_t i = 0; i < 3; ++i) {
        Bytes payload(payload_sizes[i]);
        for (size_t j = 0; j < payload.size(); ++j) {
            payload[j] = static_cast<uint8_t>(0x30 + i * 17 + j);
        }
        auto frame = v2::DataFrame::makeData("ALPHA", "BRAVO",
                                             static_cast<uint16_t>(40 + i),
                                             payload, CodeRate::R1_4);
        frame.flags = static_cast<uint8_t>(
            v2::Flags::VERSION_V2 |
            (i + 1 < 3 ? v2::Flags::MORE_FRAG : v2::Flags::NONE));
        serialized_frames.push_back(frame.serialize());
    }

    auto samples = encoder.encodeBurstLight(serialized_frames);
    if (samples.empty()) {
        std::cout << "FAIL: continuous burst encoder produced no samples\n";
        return false;
    }

    StreamingDecoder decoder;
    decoder.setLogPrefix("TEST");
    decoder.setMode(protocol::WaveformMode::MC_DPSK, true);
    decoder.setMCDPSKConfig(mc_dpsk_presets::level8());
    decoder.setDataMode(Modulation::DQPSK, CodeRate::R1_4);
    decoder.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));

    auto audio = withSilence(samples);
    feedInChunks(decoder, audio);

    std::vector<Bytes> decoded_frames;
    while (decoder.hasFrame()) {
        auto result = decoder.getFrame();
        if (result.success && v2::isDataFrame(result.frame_type)) {
            decoded_frames.push_back(result.frame_data);
        }
    }

    if (decoded_frames.size() != serialized_frames.size()) {
        std::cout << "FAIL: continuous burst decoded " << decoded_frames.size()
                  << " frames, expected " << serialized_frames.size() << "\n";
        return false;
    }

    // The wire copy of an MC-DPSK turn marks its LAST frame PHYSICAL_BURST_END (the ACK of
    // that frame must carry completed-turn provenance — BUG-MCDPSK-ACK-DROPPED); the ARQ's
    // logical frames are unchanged.
    const auto expected_wire = streaming_frame_policy::preparePhysicalBurstFrames(
        serialized_frames, /*stamp_physical_end=*/true);
    for (size_t i = 0; i < serialized_frames.size(); ++i) {
        const auto want = v2::DataFrame::deserialize(expected_wire[i]);
        const auto got = v2::DataFrame::deserialize(decoded_frames[i]);
        if (!want || !got || got->payload != want->payload || got->seq != want->seq ||
            got->flags != want->flags) {
            std::cout << "FAIL: continuous burst frame " << i << " mismatch\n";
            return false;
        }
        const bool marked = (decoded_frames[i][3] & v2::Flags::PHYSICAL_BURST_END) != 0;
        if (marked != (i + 1 == serialized_frames.size())) {
            std::cout << "FAIL: continuous burst frame " << i
                      << (marked ? " carries" : " lacks") << " the turn-end marker\n";
            return false;
        }
    }

    return true;
}

// MC-DPSK DATA goes on the air only as the session's compact frame. Until 2026-12-04 a DATA frame
// outside a session, or one larger than the compact frame, went out as a v2 codeword chain (the
// only producer of the deleted per-codeword repair path); now the encoder refuses it (no samples,
// so no bare preamble either), alone or in a burst. Control frames are not DATA: unaffected.
bool runEncoderRefusesDataOutsideCompact() {
    auto data = [](size_t payload_bytes, uint16_t seq) {
        auto f = v2::DataFrame::makeData("ALPHA", "BRAVO", seq, Bytes(payload_bytes, 0x5A),
                                         CodeRate::R1_4);
        f.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG);
        return f.serialize();
    };
    auto encoderFor = [](bool session) {
        auto e = std::make_unique<StreamingEncoder>();
        e->setMode(protocol::WaveformMode::MC_DPSK);
        e->setMCDPSKConfig(mc_dpsk_presets::robust());
        e->setDataMode(Modulation::DQPSK, CodeRate::R1_4);
        e->setFixedFrameCodewords(3);
        e->setMcDpskCompactFrames(session);
        return e;
    };
    const size_t capacity = protocol::mcdpsk_frame::payloadCapacity(3, CodeRate::R1_4);
    bool ok = true;
    auto expect = [&](bool cond, const char* what) {
        if (!cond) {
            std::cout << "FAIL: encoder refusal: " << what << "\n";
            ok = false;
        }
    };
    auto sessionless = encoderFor(false);
    expect(sessionless->encodeFrame(data(20, 1)).empty(),
           "DATA outside a session (no addresses) is refused");
    expect(sessionless->encodeBurstLight({data(20, 1), data(20, 2)}).empty(),
           "a burst of DATA outside a session is refused");
    expect(!sessionless->encodeFrame(v2::ControlFrame::makeAck("ALPHA", "BRAVO", 1).serialize())
                .empty(),
           "a control frame outside a session still encodes");
    auto session = encoderFor(true);
    expect(!session->encodeFrame(data(capacity, 1)).empty(),
           "a session DATA frame at the compact capacity encodes");
    expect(session->encodeFrame(data(capacity + 1, 1)).empty(),
           "a session DATA frame one byte over the compact capacity is refused");
    expect(session->encodeBurstLight({data(capacity, 1), data(capacity + 1, 2)}).empty(),
           "a burst holding an oversized session DATA frame is refused");
    if (ok) {
        std::cout << "encoder refusal: sessionless and oversized MC-DPSK DATA refused (capacity "
                  << capacity << " bytes)\n";
    }
    return ok;
}

// mfsk_retry: the initiator's repeat is a CONNECT RETRY, which on the wideband profile is the 16-FSK
// handshake frame (ModemEngine: every CONNECT after an attempt's first; handshake_mfsk.hpp) - the
// only frame a half-open responder ever hears again. The fallback read DBPSK only and never
// recovered one (BUG-HALF-OPEN-FALLBACK-STALE-MFSK).
bool runConnectedOFDMHalfOpenConnectFallback(bool mfsk_retry = false) {
    const auto mc_config = mc_dpsk_presets::robust_mid();
    auto connect_frame = v2::ConnectFrame::makeConnect(
        "ALPHA", "BRAVO",
        static_cast<uint8_t>(protocol::WaveformMode::OFDM_CHIRP),
        static_cast<uint8_t>(Modulation::QPSK),
        static_cast<uint8_t>(CodeRate::R1_2));

    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(mc_config);
    encoder.setDataMode(Modulation::DBPSK, CodeRate::R1_4);
    encoder.setHandshakeMfskOnce(mfsk_retry);
    const auto samples = encoder.encodeFrame(connect_frame.serialize());
    if (samples.empty()) {
        std::cout << "FAIL: half-open fallback encoder produced no samples\n";
        return false;
    }
    if (encoder.lastFrameWasHandshakeMfsk() != mfsk_retry) {
        std::cout << "FAIL: half-open fallback fixture sent the wrong handshake framing\n";
        return false;
    }
    const char* framing = mfsk_retry ? "16-FSK retry" : "DBPSK";

    // Reproduce the rig's responder state: CONNECT decoded, CONNECT_ACK sent,
    // primary RX already lifted to OFDM, but no authoritative peer frame has
    // confirmed that the ACK arrived.  The initiator therefore repeats CONNECT
    // on the fixed MC-DPSK handshake PHY.
    StreamingDecoder decoder;
    decoder.setLogPrefix("HALFOPEN");
    decoder.setMCDPSKConfig(mc_config);
    decoder.setMode(protocol::WaveformMode::OFDM_CHIRP, true);
    ModemConfig ofdm = presets::balanced();
    ofdm.modulation = Modulation::QPSK;
    ofdm.code_rate = CodeRate::R1_2;
    ofdm.use_pilots = true;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                 ofdm, Modulation::QPSK, CodeRate::R1_2);
    decoder.applyPendingConfigForTesting();
    decoder.setHandshakeConfirmationPending(true);
    decoder.expectFullOFDMAnchorOnce();

    int connect_callbacks = 0;
    bool physical_turn_complete = false;
    bool decoded_as_mfsk = false;
    SNRSource routed_snr = SNRSource::SYNC_QUALITY;
    decoder.setFrameCallback([&](const DecodeResult& result) {
        if (result.success && result.frame_type == v2::FrameType::CONNECT) {
            ++connect_callbacks;
            physical_turn_complete = result.physical_turn_complete;
            routed_snr = result.snr_source;
            decoded_as_mfsk = result.handshake_mfsk;
        }
    });
    int false_group_callbacks = 0;
    decoder.setBurstGroupCallback(
        [&](uint16_t, const std::vector<Bytes>&, bool, float, uint16_t,
            uint8_t, bool) { ++false_group_callbacks; });

    auto audio = withSilence(samples);
    feedInChunks(decoder, audio);

    int queued_connects = 0;
    while (decoder.hasFrame()) {
        auto result = decoder.getFrame();
        if (result.success && result.frame_type == v2::FrameType::CONNECT) {
            ++queued_connects;
        }
    }

    if (connect_callbacks != 1 || queued_connects != 1) {
        std::cout << "FAIL: half-open fallback (" << framing << ") delivered callbacks="
                  << connect_callbacks << " queued=" << queued_connects << "\n";
        return false;
    }
    if (decoded_as_mfsk != mfsk_retry) {
        std::cout << "FAIL: half-open fallback decoded the " << framing << " CONNECT as "
                  << (decoded_as_mfsk ? "16-FSK" : "DBPSK") << "\n";
        return false;
    }
    if (!physical_turn_complete) {
        std::cout << "FAIL: half-open fallback did not prove physical turn end\n";
        return false;
    }
    if (routed_snr != SNRSource::NONE) {
        std::cout << "FAIL: half-open MC fallback leaked SNR into OFDM adaptation\n";
        return false;
    }
    float physical_mean_db = 0.0f;
    float physical_spread_db = 0.0f;
    const size_t physical_samples =
        decoder.physicalSnrStats(physical_mean_db, physical_spread_db);
    if (physical_samples != 0 ||
        decoder.hasLastOFDMBroadbandSNREstimate() ||
        std::abs(decoder.getLastFadingIndex()) > 1e-6f) {
        std::cout << "FAIL: half-open MC fallback retained speculative OFDM "
                  << "measurements (physical_n=" << physical_samples
                  << " ofdm="
                  << (decoder.hasLastOFDMBroadbandSNREstimate() ? 1 : 0)
                  << " fading=" << decoder.getLastFadingIndex() << ")\n";
        return false;
    }
    if (false_group_callbacks != 0) {
        std::cout << "FAIL: half-open fallback emitted " << false_group_callbacks
                  << " synthetic OFDM group outcome(s)\n";
        return false;
    }
    if (!decoder.expectsFullOFDMAnchorForTesting()) {
        std::cout << "FAIL: half-open fallback did not re-arm real OFDM anchor\n";
        return false;
    }

    // The replayed ACK can itself fade.  The responder remains half-open and
    // must recover a later duplicate with the same cache-only mechanism while
    // preserving the original measurement baseline across retries.
    feedInChunks(decoder, audio);
    int repeated_queued_connects = 0;
    while (decoder.hasFrame()) {
        auto result = decoder.getFrame();
        if (result.success && result.frame_type == v2::FrameType::CONNECT) {
            ++repeated_queued_connects;
        }
    }
    const size_t repeated_physical_samples =
        decoder.physicalSnrStats(physical_mean_db, physical_spread_db);
    if (connect_callbacks != 2 || repeated_queued_connects != 1 ||
        repeated_physical_samples != 0 ||
        decoder.hasLastOFDMBroadbandSNREstimate() ||
        false_group_callbacks != 0 ||
        !decoder.expectsFullOFDMAnchorForTesting()) {
        std::cout << "FAIL: repeated half-open CONNECT (" << framing << ") did not remain "
                  << "reactive/measurement-clean (callbacks=" << connect_callbacks
                  << " queued=" << repeated_queued_connects
                  << " physical_n=" << repeated_physical_samples
                  << " groups=" << false_group_callbacks << ")\n";
        return false;
    }

    return true;
}

}  // namespace

// BUG-LISTENER-LOCKS-OFDM-CHIRP: in a wideband OFDM session the dual-listen MC-DPSK decoder (set up as
// ModemEngine::configureListener sets it) locks the peer's OFDM group-start anchor - its dual chirp is the
// MC-DPSK profile's. The lock is an OFDM anchor (an LTS pair, no MC-DPSK training) and is dropped at its
// first slice; a robust MC-DPSK control frame 1 s after the anchor is then decoded. Until 2026-12-06
// the decoder staged toward a CONNECT-sized span on every anchor and shed ~4.9 s of audio.
bool runConnectedMcDpskDropsOfdmAnchor() {
    const auto rung = protocol::connection_policy::ladderRungForId(protocol::LadderRungId::ROBUST_MID);
    MultiCarrierDPSKConfig mc = mc_dpsk_presets::robust_mid();
    mc.num_carriers = 8;
    mc.samples_per_symbol = 1024;
    mc.bits_per_symbol = 1;

    ModemConfig cfg = presets::balanced();
    cfg.modulation = Modulation::QPSK;
    cfg.code_rate = CodeRate::R1_2;
    cfg.use_pilots = true;
    StreamingEncoder ofdm;
    ofdm.setMode(protocol::WaveformMode::OFDM_CHIRP);
    ofdm.setOFDMConfig(cfg);
    ofdm.setDataMode(Modulation::QPSK, CodeRate::R1_2);
    ofdm.forceNextFrameFullPreamble();
    const auto anchor = ofdm.encodeFrameLight(v2::ControlFrame::makeAck("ALPHA", "BRAVO", 7).serialize());

    StreamingEncoder robust;
    robust.setMode(protocol::WaveformMode::MC_DPSK);
    robust.setMCDPSKConfig(mc);
    robust.setDataMode(rung.modulation, rung.code_rate);
    const auto control = robust.encodeFrame(v2::ControlFrame::makeAck("ALPHA", "BRAVO", 9).serialize());
    if (anchor.empty() || control.empty()) {
        std::cout << "FAIL: OFDM-anchor fixture produced no audio\n";
        return false;
    }

    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), anchor.begin(), anchor.end());
    air.resize(air.size() + 48000, 0.0f);  // 1 s: the peer's next key-down
    air.insert(air.end(), control.begin(), control.end());
    air.resize(air.size() + 4 * 48000, 0.0f);
    std::mt19937 rng(1206);
    std::normal_distribution<float> noise(0.0f, 2e-3f);
    for (auto& v : air) v += noise(rng);

    StreamingDecoder listener;
    listener.setLogPrefix("MC-LISTENER");
    listener.setMode(protocol::WaveformMode::MC_DPSK, /*connected=*/true);
    listener.setMCDPSKConfig(mc);
    listener.setDataMode(rung.modulation, rung.code_rate);
    listener.setFixedFrameCodewords(rung.cw_count);
    int robust_acks = 0, anchor_frames = 0;
    listener.setFrameCallback([&](const DecodeResult& r) {
        if (!r.success) return;
        const auto h = v2::parseHeader(r.frame_data);
        if (h.valid && h.seq == 9) ++robust_acks;
        if (h.valid && h.seq == 7) ++anchor_frames;
    });
    feedInChunks(listener, air);
    while (listener.hasFrame()) (void)listener.getFrame();
    if (robust_acks != 1 || anchor_frames != 0) {
        std::cout << "FAIL: after an OFDM anchor the robust frame was decoded " << robust_acks
                  << "x (want 1), the anchor's frame " << anchor_frames << "x (want 0)\n";
        return false;
    }
    if (listener.ofdmAnchorLocksDroppedForTesting() < 1) {
        std::cout << "FAIL: the connected MC-DPSK decoder did not drop the OFDM anchor's lock\n";
        return false;
    }
    std::cout << "PASS: a connected MC-DPSK decoder drops an OFDM anchor's lock and hears the next "
                 "robust frame\n";
    return true;
}

// BUG-LISTENER-GATE-HOLDS-MCDPSK-ACK: in an MC-DPSK session the dual-listen OFDM decoder locks the
// MC-DPSK burst's dual chirp and arms its provisional air gate (the longest OFDM turn after an
// anchor). Only the OFDM decoder ever cleared it, so every MC-DPSK end-of-turn ACK waited out the
// gate's budget (TNC ITU Good 8 dB seed 511: ~6 s of a 14.8 s one-frame round). The MC-DPSK decoder's
// completed turn now clears it (ModemEngine -> notePeerTurnCompletedElsewhere).
bool runListenerGateClearedByCompletedTurn(bool clear_on_turn_end = true, int feed_pause_ms = 0) {
    const uint32_t alpha = v2::hashCallsign("ALPHA");
    const uint32_t bravo = v2::hashCallsign("BRAVO");
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    encoder.setDataMode(Modulation::DQPSK, CodeRate::R1_4);
    encoder.setFixedFrameCodewords(3);
    encoder.setMcDpskCompactFrames(true);
    std::vector<Bytes> frames;
    for (uint16_t i = 0; i < 3; ++i) {
        Bytes payload(52);
        for (size_t j = 0; j < payload.size(); ++j) payload[j] = static_cast<uint8_t>(0x11 * (i + 1) + j);
        auto frame = v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(300 + i),
                                             payload, CodeRate::R1_4);
        frame.flags = static_cast<uint8_t>(
            v2::Flags::VERSION_V2 | (i == 2 ? v2::Flags::PHYSICAL_BURST_END : v2::Flags::MORE_FRAG));
        frames.push_back(frame.serialize());
    }
    const auto audio = withSilence(encoder.encodeBurstLight(frames));

    // The session's MC-DPSK decoder (primary) ...
    StreamingDecoder mc;
    mc.setLogPrefix("MC-PRIMARY");
    mc.setMode(protocol::WaveformMode::MC_DPSK, true);
    mc.setMCDPSKConfig(mc_dpsk_presets::robust());
    mc.setDataMode(Modulation::DQPSK, CodeRate::R1_4);
    mc.setFixedFrameCodewords(3);
    mc.setMcDpskSessionAddresses(bravo, alpha);
    // ... and the OFDM listener, as ModemEngine::configureListener sets it up.
    ModemConfig cfg;
    cfg.fft_size = 1024;
    cfg.num_carriers = 59;
    cfg.sample_rate = 48000;
    cfg.center_freq = 1500.0f;
    cfg.modulation = Modulation::QPSK;
    cfg.code_rate = CodeRate::R1_4;
    cfg.use_pilots = true;
    StreamingDecoder listener;
    listener.setLogPrefix("OFDM-LISTENER");
    listener.setBurstTransportRxEnabled(true);
    listener.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, cfg, Modulation::QPSK,
                                  CodeRate::R1_4);
    listener.expectFullOFDMAnchorOnce();
    // The engine's wiring (modem_dual_listen.cpp): the chirp hint, and the completed turn.
    // INV-RX-LOCK-ORDER-001: the hint is sent with mc's own ring lock released. A probe thread takes
    // that lock (burstAirSamplesRemaining) while the callback runs: under the lock it waits until the
    // callback returns (the two decoders' opposite lock orders, a latent deadlock of the audio feed).
    int hints = 0, hints_under_lock = 0;
    std::vector<std::thread> probes;
    mc.setChirpLockCallback([&](size_t ago) {
        ++hints;
        auto taken = std::make_shared<std::promise<void>>();
        std::future<void> done = taken->get_future();
        probes.emplace_back([&mc, taken] {
            (void)mc.burstAirSamplesRemaining();
            taken->set_value();
        });
        if (done.wait_for(std::chrono::seconds(2)) != std::future_status::ready) ++hints_under_lock;
        listener.noteExternalChirpAnchor(ago);
    });
    uint64_t held_at_turn_end = 0;
    bool turn_end = false;
    mc.setFrameCallback([&](const DecodeResult& r) {
        if (!(r.success && r.physical_turn_complete)) return;
        turn_end = true;
        held_at_turn_end = listener.burstAirSamplesRemaining();
        if (clear_on_turn_end) listener.notePeerTurnCompletedElsewhere();
    });
    constexpr size_t kChunk = 4800;
    uint64_t after = 0;
    // A receiver keeps hearing audio after the turn: keep feeding silence (up to 20 s) so a decode
    // running slower than the feed (ASAN/UBSAN CI: 2 s of trailing room was not enough, turn_end=0)
    // still reaches the turn's end. The check itself is unchanged.
    const std::vector<float> silence(kChunk, 0.0f);
    const size_t feed_limit = audio.size() + 200 * kChunk;
    for (size_t pos = 0; pos < feed_limit; pos += kChunk) {
        const bool in_audio = pos < audio.size();
        const size_t len = in_audio ? std::min(kChunk, audio.size() - pos) : kChunk;
        const float* src = in_audio ? audio.data() + pos : silence.data();
        mc.feedAudio(src, len);
        listener.feedAudio(src, len);
        mc.processBuffer();
        listener.processBuffer();
        // A feed that falls behind real time (ASAN CI, a decode backlog): every chunk of the
        // turn arrives feed_pause_ms of wall time after the last. Late audio is not absent audio -
        // the decoders must not drop the frames they wait for.
        if (feed_pause_ms > 0 && in_audio) {
            std::this_thread::sleep_for(std::chrono::milliseconds(feed_pause_ms));
        }
        if (turn_end) {
            after = listener.burstAirSamplesRemaining();  // the ACK's decision, right after
            break;
        }
    }
    for (std::thread& t : probes) t.join();
    const bool ok = turn_end && held_at_turn_end > 0 && (clear_on_turn_end ? after == 0 : after > 0) &&
                    hints > 0 && hints_under_lock == 0;
    std::cout << (ok ? "" : "FAIL: ") << "OFDM listener gate on an MC-DPSK turn"
              << (clear_on_turn_end ? "" : " (not cleared)")
              << (feed_pause_ms > 0 ? " (feed 5x behind real time)" : "") << ": turn_end=" << turn_end << ", "
              << held_at_turn_end << " samples held at the turn's end, " << after << " after; "
              << hints << " chirp hint(s), " << hints_under_lock << " sent under the ring lock\n";
    return ok;
}

// The fading index's two terms (measurement only, StreamingDecoder::getLastFadingComponents): a
// CONNECT - the DBPSK frame and the 16-FSK retry - decoded through the production decoder publishes
// both, they sum to the published index, and on AWGN neither term reads as fading.
//
// static_shape: the received audio also passes a STATIC frequency-selective response, y = x + 0.5 x[n - 10]
// (gain 1.4 at 500 Hz falling to 0.5 at ~2400 Hz, 10 samples: no inter-symbol spill) - a receiver's IF filter, a still two-path
// channel. A fixed gain cannot make a carrier's power vary in time: the temporal term must stay at the
// AWGN level. 16-FSK sends one tone per symbol, so about the frame mean the tones' gains read as time
// variation (0.07-0.11 behind a real IF filter until INV-MFSK-TONE-TEMPORAL-001, 2026-12-11).
//
// notch_carrier: one DPSK carrier removed (a second-order notch at its frequency, ~25 Hz wide, applied
// six times), at 0 dB: its signal power estimate is noise. INV-MCDPSK-TEMPORAL-MEASURED-001: the carrier is
// not measured and carries no CV; before, its 1/a2 pole read 10-40.
bool runFadingComponents(bool mfsk, const Bytes& serialized, bool static_shape = false,
                         bool notch_carrier = false) {
    const std::string name = std::string(mfsk ? "fading components (16-FSK CONNECT)"
                                              : "fading components (DBPSK CONNECT)") +
                             (static_shape ? " behind a static ripple" : "") +
                             (notch_carrier ? " with one carrier notched out" : "");
    auto cfg = mc_dpsk_presets::level8();
    cfg.samples_per_symbol = 1024;
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(cfg);
    encoder.setDataMode(Modulation::DBPSK, CodeRate::R1_4);
    encoder.setHandshakeMfskOnce(mfsk);
    auto audio = withSilence(encoder.encodeFrame(serialized));
    if (encoder.lastFrameWasHandshakeMfsk() != mfsk) {
        std::cout << "FAIL: " << name << " encoder did not send the requested frame\n";
        return false;
    }
    ultra::ota_channel_core::SimulatedChannel channel;
    channel.setSeed(0x5a18u);
    channel.configure(notch_carrier ? 0.0f : 20.0f, ultra::ota_channel_core::ChannelType::AWGN);
    channel.transmitFromA(audio);
    audio = channel.receiveForB(audio.size());
    if (static_shape) {
        std::vector<float> y(audio.size());
        for (size_t n = 0; n < audio.size(); ++n) y[n] = audio[n] + (n >= 10 ? 0.5f * audio[n - 10] : 0.0f);
        audio.swap(y);
    }
    if (notch_carrier) {
        const double f0 = cfg.getCarrierFreqs()[3], fs = 48000.0, q = f0 / 25.0;
        const double w0 = 2.0 * 3.14159265358979323846 * f0 / fs, alpha = std::sin(w0) / (2.0 * q), a0 = 1.0 + alpha;
        const double b0 = 1.0 / a0, b1 = -2.0 * std::cos(w0) / a0, b2 = 1.0 / a0;
        const double a1 = -2.0 * std::cos(w0) / a0, a2 = (1.0 - alpha) / a0;
        for (int pass = 0; pass < 6; ++pass) {
            double x1 = 0, x2 = 0, y1 = 0, y2 = 0;
            for (float& v : audio) {
                const double x0 = v, y0 = b0 * x0 + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
                x2 = x1; x1 = x0; y2 = y1; y1 = y0;
                v = static_cast<float>(y0);
            }
        }
    }

    StreamingDecoder decoder;
    decoder.setLogPrefix("TEST");
    decoder.setMode(protocol::WaveformMode::MC_DPSK, false);  // the idle responder hears the CONNECT cold
    decoder.setMCDPSKConfig(cfg);
    decoder.setDataMode(Modulation::DBPSK, CodeRate::R1_4);
    float f0 = 0.0f, t0 = 0.0f;
    if (decoder.getLastFadingComponents(f0, t0)) {
        std::cout << "FAIL: " << name << " components valid before any frame\n";
        return false;
    }
    feedInChunks(decoder, audio);
    bool connect_seen = false;
    while (decoder.hasFrame()) {
        const auto r = decoder.getFrame();
        if (r.success && v2::isConnectFrame(r.frame_type)) connect_seen = true;
    }
    float frequency = -1.0f, temporal = -1.0f;
    if (!connect_seen || !decoder.hasLastFadingIndex() ||
        !decoder.getLastFadingComponents(frequency, temporal)) {
        std::cout << "FAIL: " << name << " connect=" << connect_seen
                  << " index=" << decoder.hasLastFadingIndex() << " (no components)\n";
        return false;
    }
    const float index = decoder.getLastFadingIndex();
    // AWGN 20 dB from the bare encoder: frequency ~0.002 and temporal ~0.03 (DBPSK), both ~0.001-0.003
    // (16-FSK). Through the production TX chain (TX filter, control clip, peak level) the index reads
    // ~0.04 / 0.003 (tools/lowsnr_floor --connect; the ~0.09 once read there was the tool's own receive
    // FIR). 0.13 is the AWGN class boundary. Behind the static ripple the frequency term reads the shape
    // (any value); the temporal term stays at the AWGN level: 16-FSK < 0.02, DBPSK < 0.06.
    const float temporal_max = static_shape ? (mfsk ? 0.02f : 0.06f) : 0.13f;
    const bool shaped = static_shape || notch_carrier;  // the frequency term reads the shape
    if (!std::isfinite(temporal) ||
        std::fabs(frequency + temporal - index) > 1e-4f || frequency < 0.0f || temporal < 0.0f ||
        (!shaped && frequency >= 0.13f) || temporal >= temporal_max) {
        std::cout << "FAIL: " << name << " frequency " << frequency << " + temporal " << temporal
                  << " vs index " << index << "\n";
        return false;
    }
    std::cout << "PASS: " << name << " frequency " << frequency << " + temporal " << temporal
              << " = index " << index << "\n";
    return true;
}

int main() {
    setLogLevel(std::getenv("TEST_LOG") ? LogLevel::INFO : LogLevel::ERROR);

    const Bytes payload = {
        0x55, 0x4c, 0x54, 0x52, 0x41, 0x20, 0x4d, 0x43,
        0x44, 0x50, 0x53, 0x4b, 0x20, 0x4f, 0x4b
    };
    auto data_frame = v2::DataFrame::makeData("ALPHA", "BRAVO", 7, payload, CodeRate::R1_4);
    const Bytes data_serialized = data_frame.serialize();
    auto connect_frame = v2::ConnectFrame::makeConnect(
        "ALPHA", "BRAVO", static_cast<uint8_t>(protocol::WaveformMode::MC_DPSK),
        static_cast<uint8_t>(Modulation::DBPSK), static_cast<uint8_t>(CodeRate::R1_4));
    const Bytes connect_serialized = connect_frame.serialize();

    if (!runLoopback("standard data", mc_dpsk_presets::level8(), Modulation::DQPSK,
                     data_serialized, v2::FrameType::DATA)) return 1;
    if (!runLoopback("standard connect", mc_dpsk_presets::level8(), Modulation::DQPSK,
                     connect_serialized, v2::FrameType::CONNECT)) return 1;
    if (!runLoopback("standard awgn12 data", mc_dpsk_presets::level8(), Modulation::DQPSK,
                     data_serialized, v2::FrameType::DATA, true, 12.0f)) return 1;
    if (!runLoopback("robust_low data", mc_dpsk_presets::robust_low(), Modulation::DBPSK,
                     data_serialized, v2::FrameType::DATA)) return 1;
    if (!runLoopback("robust_low connect", mc_dpsk_presets::robust_low(), Modulation::DBPSK,
                     connect_serialized, v2::FrameType::CONNECT)) return 1;
    if (!runLoopback("robust_mid data", mc_dpsk_presets::robust_mid(), Modulation::DBPSK,
                     data_serialized, v2::FrameType::DATA)) return 1;
    if (!runLoopback("robust_mid connect", mc_dpsk_presets::robust_mid(), Modulation::DBPSK,
                     connect_serialized, v2::FrameType::CONNECT)) return 1;
    if (!runLoopback("robust data", mc_dpsk_presets::robust(), Modulation::DQPSK,
                     data_serialized, v2::FrameType::DATA)) return 1;
    if (!runLoopback("robust connect", mc_dpsk_presets::robust(), Modulation::DQPSK,
                     connect_serialized, v2::FrameType::CONNECT)) return 1;
    if (!runFadingComponents(false, connect_serialized)) return 1;
    if (!runFadingComponents(true, connect_serialized)) return 1;
    if (!runFadingComponents(false, connect_serialized, true)) return 1;
    if (!runFadingComponents(true, connect_serialized, true)) return 1;
    if (!runFadingComponents(false, connect_serialized, false, true)) return 1;
    if (!runEncoderRefusesDataOutsideCompact()) return 1;
    if (!runContinuousBurstLoopback()) return 1;
    if (!runControlFrameConstellationRetry(Modulation::DQPSK, Modulation::DBPSK)) return 1;
    if (!runControlFrameConstellationRetry(Modulation::DQPSK, Modulation::MFSK16_FAST)) return 1;
    // (A DATA burst at another constellation than the receiver's: "compact DQPSK burst at a DBPSK
    // receiver" below.)
    if (!runLostFrameReport()) return 1;
    if (!runListenerGateClearedByCompletedTurn(false)) return 1;  // the defect, reproduced
    if (!runListenerGateClearedByCompletedTurn(true)) return 1;
    // The ASAN CI failure (turn_end=0, nothing held): a feed 5x behind real time (the first
    // frame's 7.1 s wait took > its 9.1 s wall-clock budget, three times over).
    if (!runListenerGateClearedByCompletedTurn(true, 500)) return 1;
    if (!runCompactBurst("compact burst", Modulation::DBPSK, false)) return 1;
    if (!runCompactBurst("compact burst, middle frame lost", Modulation::DBPSK, true)) return 1;
    if (!runCompactBurst("compact burst, first frame lost", Modulation::DBPSK, false,
                         Modulation::DBPSK, 3, /*corrupt_frame=*/0)) return 1;
    if (!runCompactBurst("compact DQPSK burst at a DBPSK receiver", Modulation::DQPSK, false)) return 1;
    // 16-FSK, the bottom rung: at a receiver commanded there (its peek must cover a
    // 486-symbol frame), and at a DBPSK receiver (the sender's timeout dropped it one rung: the
    // first frame fails in the DPSK-sized window and the receiver waits for a 16-FSK span).
    // A 16-FSK frame (3 codewords) is 10.4 s on air: the timing-derived window is one frame.
    const uint16_t mfsk_window = static_cast<uint16_t>(
        protocol::connection_policy::mcDpskWindowSizeForTiming(
            protocol::connection_policy::mcDpskFrameTiming(Modulation::MFSK16, 8, 1024, 3)));
    if (!runCompactBurst("compact 16-FSK burst at a 16-FSK receiver", Modulation::MFSK16, false,
                         Modulation::MFSK16, mfsk_window)) return 1;
    if (!runMfskBurstsAtReceiver(Modulation::DBPSK)) return 1;
    if (!runMfskBurstsAtReceiver(Modulation::MFSK16_FAST, /*listener=*/true)) return 1;
    if (!runRebuildKeepsModulation()) return 1;
    if (!runControlFrameAtListener(Modulation::MFSK16_FAST, 6.0f)) return 1;
    runControlFrameAtListener(Modulation::MFSK16_FAST, 3.0f);
    runControlFrameAtListener(Modulation::MFSK16_FAST, 0.0f);
    runControlFrameAtListener(Modulation::MFSK16_FAST, -3.0f);
    if (!runControlFrameAtListener(Modulation::MFSK16_FAST, 3.0f, 4)) return 1;
    runControlFrameAtListener(Modulation::MFSK16_FAST, 3.0f, 0, 7.3f);
    runControlFrameAtListener(Modulation::MFSK16_FAST, 3.0f, 4, 7.3f);
    // BUG-LISTENER-MFSK-LOOKAHEAD-BLIND: two OFDM chirps 1 s apart armed the 16-FSK look-ahead, whose
    // 10.5 s window covered the MC-DPSK frame behind them. Their locks are dropped as OFDM anchors,
    // so they no longer count as failed first frames (and a listener keeps the look-ahead: a peer
    // that took the turn may send 16-FSK, BUG-LISTENER-MFSK-LOOKAHEAD-AFTER-TURNOVER).
    if (!runControlFrameAtListener(Modulation::MFSK16_FAST, 3.0f, 2, 7.3f, 1)) return 1;
    // BUG-LISTENER-CONTINUES-FADED-ANCHOR + BUG-MCDPSK-REWIND-SHED (TNC ITU Good 5 dB): an OFDM frame
    // faded past its chirp fails as a weak MC-DPSK first frame. The listener held its stages (7 s)
    // and continued it as a burst (three more frame slots); the load-shed then threw away the
    // rewound span with the robust DISCONNECT behind it.
    if (!runControlFrameAtListener(Modulation::MFSK16_FAST, 3.0f, 1, 7.3f, 2, /*faded=*/true)) return 1;
    runControlFrameAtListener(Modulation::MFSK16_FAST, 3.0f, 1, 7.3f, 5, /*faded=*/true);
    // Three faded OFDM frames 1 s apart: on a listener they never count toward the 16-FSK look-ahead
    // (two would arm it, and its 10.5 s wait on the third would hold the DISCONNECT behind it).
    if (!runControlFrameAtListener(Modulation::MFSK16_FAST, 3.0f, 3, 7.3f, 1, /*faded=*/true)) return 1;
    // 16-FSK-F, the middle rung: half-length frames at its own receiver, under a DQPSK
    // receiver (the sender dropped one rung on a timeout; the DQPSK receiver's peek covers its
    // frame), and DQPSK above it (a probe the receiver commanded but has not configured yet).
    const uint16_t fast_window = static_cast<uint16_t>(
        protocol::connection_policy::mcDpskWindowSizeForTiming(
            protocol::connection_policy::mcDpskFrameTiming(Modulation::MFSK16_FAST, 8, 1024, 3)));
    if (!runCompactBurst("compact 16-FSK-F burst at a 16-FSK-F receiver", Modulation::MFSK16_FAST,
                         false, Modulation::MFSK16_FAST, fast_window)) return 1;
    if (!runCompactBurst("compact 16-FSK-F burst, middle frame lost", Modulation::MFSK16_FAST,
                         true, Modulation::MFSK16_FAST, fast_window)) return 1;
    if (!runCompactBurst("compact 16-FSK-F burst at a DQPSK receiver", Modulation::MFSK16_FAST,
                         false, Modulation::DQPSK, fast_window)) return 1;
    if (!runCompactBurst("compact DQPSK burst at a 16-FSK-F receiver", Modulation::DQPSK, false,
                         Modulation::MFSK16_FAST)) return 1;
    if (!runCompactBurstPhysicalPerFrame(Modulation::DBPSK, Modulation::DBPSK)) return 1;
    if (!runCompactBurstPhysicalPerFrame(Modulation::DQPSK, Modulation::DBPSK)) return 1;
    if (!runMarginTest(20.0f, true)) return 1;
    if (!runMarginTest(-4.0f, false)) return 1;
    if (!runConnectedOFDMHalfOpenConnectFallback()) return 1;
    if (!runConnectedOFDMHalfOpenConnectFallback(/*mfsk_retry=*/true)) return 1;
    if (!runConnectedMcDpskDropsOfdmAnchor()) return 1;
    if (!runLowAmplitudeConnect("robust low-amplitude connect", mc_dpsk_presets::robust(),
                                connect_serialized, 0.030f)) return 1;

    std::cout << "Streaming MC-DPSK loopback: PASS\n";
    return 0;
}
