/**
 * ProjectUltra CLI - High-Speed HF Sound Modem
 *
 * ptx and prx run ModemEngine, the modem object the GUI and the TNC run. ptx builds each frame
 * with ModemEngine::transmit() in the state a session sends it from. prx plays the whole
 * recording into one ModemEngine receiver per station state that could have sent a frame of it
 * (idle MC-DPSK, connected MC-DPSK, connected OFDM at each rung), through feedAudio() and
 * processRxBuffer() like the GUI's synchronous receive loop, each set up with
 * joinConnectedSession(). Without -w / -m / -r it then runs the monitor station over the recording
 * too and adds the frames only it decoded: a session's OFDM DATA needs a receiver that follows the
 * session, which a receiver joined from the first sample is not (BUG-PRX-NO-SESSION-OFDM-DATA).
 * prx --monitor runs the monitor station alone (gui/modem/monitor_station.hpp): an idle receiver
 * plus, per session it hears, the two stations' receivers driven by what the session put on the
 * air (CONNECT, CONNECT_ACK, DISCONNECT).
 */

#define _USE_MATH_DEFINES
#include <cmath>

#include "gui/modem/callbook.hpp"
#include "gui/modem/modem_engine.hpp"
#include "gui/modem/monitor_files.hpp"
#include "gui/modem/monitor_station.hpp"
#include "gui/modem/monitor_traffic.hpp"
#include "gui/modem/monitor_utc.hpp"
#include "io/wav_io.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "protocol/waveform_selection.hpp"
#include "sim/cli_enums.hpp"
#include "sync/acquisition_mode.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/logging.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;

// Signal handling for clean shutdown
static std::atomic<bool> g_running{true};

void signalHandler(int) {
    g_running = false;
}

void printUsage(const char* prog) {
    std::cerr << "ProjectUltra - High-Speed HF Sound Modem\n\n";
    std::cerr << "Usage: " << prog << " [options] <command>\n\n";
    std::cerr << "Commands:\n";
    std::cerr << "  ptx [msg]       Protocol TX - send v2 frame:\n";
    std::cerr << "                    ptx ping         -> PING probe (~1 sec, MC-DPSK)\n";
    std::cerr << "                    ptx connect      -> CONNECT (MC-DPSK)\n";
    std::cerr << "                    ptx connect-fsk  -> CONNECT retry (16-FSK, the weak-link handshake)\n";
    std::cerr << "                    ptx disconnect   -> DISCONNECT (MC-DPSK)\n";
    std::cerr << "                    ptx \"Hello\"      -> DATA (text message, -w/-m/-r)\n";
    std::cerr << "  prx [file]      Protocol RX - decode v2 frames (from file or stdin); without\n";
    std::cerr << "                  -w/-m/-r also the monitor station (a session's OFDM DATA)\n";
    std::cerr << "  prx --monitor [--start SEC] [--no-join] [--save-files DIR] [--callbook FILE] [file]\n";
    std::cerr << "                  Monitor: follow the sessions on the recording as a listening\n";
    std::cerr << "                  station (an idle receiver, and per session heard each\n";
    std::cerr << "                  station's receiver set up from its CONNECT / CONNECT_ACK).\n";
    std::cerr << "                  Files heard end in an 'intercept' line (crc-ok: the\n";
    std::cerr << "                  sender's CRC32 matches - integrity, not authentication;\n";
    std::cerr << "                  crc-fail; incomplete); --save-files DIR writes each crc-ok\n";
    std::cerr << "                  one there under a name made safe (new file, quarantined);\n";
    std::cerr << "                  --callbook FILE names a station never named on the recording\n";
    std::cerr << "                  from a station's callbook.txt, as ~CALL (remembered: matched\n";
    std::cerr << "                  by its 24-bit address hash only; the file is only read)\n";
    std::cerr << "  info            Show modem capabilities\n";
    std::cerr << "\nOptions:\n";
    std::cerr << "  -s <call>       Source callsign (default: N0CALL)\n";
    std::cerr << "  -d <call>       Destination callsign (default: CQ)\n";
    std::cerr << "  -o <file>       Output to file instead of stdout; *.wav writes a 48 kHz\n";
    std::cerr << "                  16-bit WAV, anything else raw 32-bit float 48 kHz\n";
    std::cerr << "  -w <waveform>   ptx DATA: ofdm, narrow, mcdpsk (default: ofdm); with ping,\n";
    std::cerr << "                  connect, disconnect: narrow = narrowband control waveform\n";
    std::cerr << "                  prx: auto, ofdm, narrow, mcdpsk (default: auto = MC-DPSK\n";
    std::cerr << "                  handshake and data, wideband OFDM at every rung, and\n";
    std::cerr << "                  the narrowband ladder's rungs). One ModemEngine receiver\n";
    std::cerr << "                  per state hears the whole recording, like the GUI\n";
    std::cerr << "  -m <mod>        OFDM data modulation: qpsk, 8psk, 16qam, 32qam\n";
    std::cerr << "                  (ptx default: qpsk; prx default: every rung); ptx -w mcdpsk:\n";
    std::cerr << "                  the session rung, 16fsk, 16fsk-f or dqpsk (default: dqpsk,\n";
    std::cerr << "                  the connect pick's default rung); a session's compact frames,\n";
    std::cerr << "                  CRC seeded from -s and -d\n";
    std::cerr << "  prx -s/-d       Sender and receiver callsigns: a session's DATA frames (MC-DPSK\n";
    std::cerr << "                  and OFDM) seed their CRC from both, and decode only with them;\n";
    std::cerr << "                  also adds the MC-DPSK session rungs' receivers\n";
    std::cerr << "  -r <rate>       Code rate: r1_4, r1_2, r2_3, r3_4\n";
    std::cerr << "                  (ptx default: r1_4; prx default: every rung)\n";
    std::cerr << "  --log-level <error|warn|info|debug|trace>\n";
    std::cerr << "                  Console verbosity (default: info for ptx, warn for prx)\n";
    std::cerr << "  --log-category <list>\n";
    std::cerr << "                  Comma list: operator,audio,tnc,modem,demod,sync,ldpc,channel,all\n";
    std::cerr << "  --log-file <path>\n";
    std::cerr << "                  Write logs to file instead of stderr\n";
    std::cerr << "\nprx reads raw 32-bit float at 48 kHz, or a WAV file at any sample rate\n";
    std::cerr << "(8/16/24/32-bit PCM or float; the first channel), resampled to 48 kHz.\n";
    std::cerr << "\nExamples:\n";
    std::cerr << "  # Send PING probe and play audio\n";
    std::cerr << "  " << prog << " ptx ping -s MYCALL | aplay -f FLOAT_LE -r 48000\n\n";
    std::cerr << "  # 16QAM R2/3 data frame to a WAV file\n";
    std::cerr << "  " << prog << " ptx \"Hello\" -s MYCALL -m 16qam -r r2_3 -o hello.wav\n\n";
    std::cerr << "  # MC-DPSK data frame (DQPSK session rung) and its decode\n";
    std::cerr << "  " << prog << " ptx \"Hello\" -w mcdpsk -s MYCALL -d THEIRCALL -o mc.wav\n";
    std::cerr << "  " << prog << " prx -w mcdpsk -s MYCALL -d THEIRCALL mc.wav\n\n";
    std::cerr << "  # Decode a recording (any frame, any rung)\n";
    std::cerr << "  " << prog << " prx recording.wav\n\n";
    std::cerr << "  # Follow the QSOs on a recording (every waveform, no callsigns needed)\n";
    std::cerr << "  " << prog << " prx --monitor recording.wav\n\n";
    std::cerr << "  # Loopback test\n";
    std::cerr << "  " << prog << " ptx ping | " << prog << " prx\n";
    std::cerr << "\n";
}

void printInfo() {
    std::cout << "=== ProjectUltra HF Modem ===\n\n";
    std::cout << "Signal Parameters:\n";
    std::cout << "  Sample rate:    48000 Hz\n";
    std::cout << "  Center freq:    1500 Hz\n";
    std::cout << "  Bandwidth:      ~2.8 kHz (wideband OFDM), ~0.5 kHz (narrowband OFDM)\n";
    std::cout << "  OFDM carriers:  59 (FFT 1024), narrowband 21 (FFT 2048)\n";
    std::cout << "  LDPC codeword:  648 bits\n\n";

    std::cout << "Waveforms:\n";
    std::cout << "  MC-DPSK   Multi-carrier DPSK: PING, connection setup, low-SNR data\n";
    std::cout << "  OFDM      Coherent OFDM data: QPSK, 8PSK, 16QAM, 32QAM\n\n";

    std::cout << "Code Rates:\n";
    std::cout << "  R1/4    20 info bytes per codeword, most robust\n";
    std::cout << "  R1/2    40 info bytes\n";
    std::cout << "  R2/3    54 info bytes\n";
    std::cout << "  R3/4    60 info bytes\n";
}

// Waveform type
enum class WaveformType { AUTO, OFDM_CHIRP, OFDM_NARROW, DPSK };

std::optional<WaveformType> parseWaveform(const char* s) {
    auto mode = tools::cli::parseWaveformMode(s, tools::cli::BareOFDMMode::Chirp,
                                              tools::cli::AllowAuto::Yes);
    if (!mode) return std::nullopt;
    switch (*mode) {
        case protocol::WaveformMode::AUTO: return WaveformType::AUTO;
        case protocol::WaveformMode::MC_DPSK: return WaveformType::DPSK;
        case protocol::WaveformMode::OFDM_CHIRP: return WaveformType::OFDM_CHIRP;
        case protocol::WaveformMode::OFDM_NARROW: return WaveformType::OFDM_NARROW;
        default: return std::nullopt;
    }
}

protocol::WaveformMode toWaveformMode(WaveformType w) {
    switch (w) {
        case WaveformType::DPSK: return protocol::WaveformMode::MC_DPSK;
        case WaveformType::OFDM_NARROW: return protocol::WaveformMode::OFDM_NARROW;
        case WaveformType::OFDM_CHIRP:
        case WaveformType::AUTO:
        default: return protocol::WaveformMode::OFDM_CHIRP;
    }
}

const char* waveformLabel(WaveformType w) {
    switch (w) {
        case WaveformType::DPSK: return "MC-DPSK";
        case WaveformType::OFDM_NARROW: return "OFDM narrow";
        default: return "OFDM";
    }
}

// The OFDM data constellations a coherent rung can carry.
bool isOfdmDataModulation(Modulation mod) {
    return mod == Modulation::QPSK || mod == Modulation::QAM8 || mod == Modulation::QAM16 ||
           mod == Modulation::QAM32;
}

// The MC-DPSK data rungs a session runs (connection_policy ladder: 16-FSK, 16-FSK-F, DQPSK).
std::optional<protocol::connection_policy::LadderRung> mcDpskSessionRung(Modulation mod) {
    using protocol::LadderRungId;
    switch (mod) {
        case Modulation::MFSK16:
            return protocol::connection_policy::ladderRungForId(LadderRungId::ROBUST_LOW);
        case Modulation::MFSK16_FAST:
            return protocol::connection_policy::ladderRungForId(LadderRungId::ROBUST_MID);
        case Modulation::DQPSK:
            return protocol::connection_policy::ladderRungForId(LadderRungId::ROBUST);
        default: return std::nullopt;
    }
}

// The rung `ptx -w mcdpsk` sends DATA at without -m: the one a session's MC-DPSK data starts on
// when the connect pick has no measurement to choose by (Connection::handleConnect selects
// LadderRungId::ROBUST without a rate-selection SNR): DQPSK R1/4, 8 carriers at 1024 samples per
// symbol, 4-codeword compact frames: the top MC-DPSK rung (no MC-DPSK DATA goes on the air
// outside a session's compact frames).
protocol::connection_policy::LadderRung defaultMcDpskSessionRung() {
    return protocol::connection_policy::ladderRungForId(protocol::LadderRungId::ROBUST);
}

// Put `modem` in the state a connected MC-DPSK session is in at `rung` once its data mode is
// committed (the GUI's data-mode callback, then the CONNECTED entry's session addresses): the
// rung's profile and constellation, its frame size, and compact DATA frames whose CRC is seeded
// from the direction's callsign hashes (INV-MCDPSK-FRAME-001).
void joinMcDpskSessionRung(ModemEngine& modem, const protocol::connection_policy::LadderRung& rung,
                           uint32_t local_hash, uint32_t peer_hash) {
    const Modulation mod = rung.modulation;
    modem.setMCDPSKProfile(rung.num_carriers, rung.samples_per_symbol,
                           (mod == Modulation::DBPSK || isMfskModulation(mod)) ? 1
                           : mod == Modulation::D8PSK                          ? 3
                                                                               : 2);
    modem.joinConnectedSession(protocol::WaveformMode::MC_DPSK, mod, rung.code_rate);
    modem.setDataMode(mod, rung.code_rate);
    modem.setFixedFrameCodewords(rung.cw_count);
    modem.setMcDpskSessionAddresses(local_hash, peer_hash);
}

bool hasWavExtension(const std::string& path) {
    if (path.size() < 4) return false;
    std::string ext = path.substr(path.size() - 4);
    for (char& c : ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return ext == ".wav";
}

// ============================================================================
// Protocol TX - Uses ModemEngine for clean audio generation
// ============================================================================
int runProtocolTx(const char* message, const char* output_file,
                  const std::string& src_call, const std::string& dst_call,
                  WaveformType waveform, std::optional<CodeRate> rate_opt,
                  std::optional<Modulation> mod_opt) {
    if (waveform == WaveformType::AUTO) waveform = WaveformType::OFDM_CHIRP;
    const CodeRate rate = rate_opt.value_or(CodeRate::R1_4);

    std::cerr << "Protocol TX: " << src_call << " -> " << dst_call << "\n";

    ModemEngine modem;
    modem.setLogPrefix("TX");

    // Data modulation: OFDM is coherent-only; MC-DPSK data rides a session rung.
    Modulation mod = Modulation::QPSK;
    if (waveform == WaveformType::DPSK) {
        // A session rung (16fsk, 16fsk-f, dqpsk; without -m the default rung) and the compact
        // frames a session sends at it.
        mod = mod_opt.value_or(defaultMcDpskSessionRung().modulation);
        if (!mcDpskSessionRung(mod)) {
            std::cerr << "Error: MC-DPSK data rungs are 16fsk, 16fsk-f and dqpsk\n";
            return 1;
        }
    } else {
        mod = mod_opt.value_or(Modulation::QPSK);
        if (!isOfdmDataModulation(mod)) {
            std::cerr << "Error: OFDM data modulation must be qpsk, 8psk, 16qam or 32qam\n";
            return 1;
        }
    }

    // A narrowband station sends its PING and control frames on the narrowband control
    // waveform (500 Hz chirp and MC-DPSK), as the GUI does when OFDM_NARROW is forced.
    if (waveform == WaveformType::OFDM_NARROW) modem.setNarrowbandControl(true);

    std::vector<float> samples;
    std::string frame_type;

    // Determine frame type and generate audio
    if (!message || strlen(message) == 0 || strcmp(message, "ping") == 0) {
        // PING probe - raw DPSK, no LDPC
        frame_type = "PING";
        samples = modem.transmitPing();

    } else if (strcmp(message, "connect") == 0) {
        // CONNECT frame (MC-DPSK, as the connection sends it)
        frame_type = "CONNECT";
        auto frame = v2::ConnectFrame::makeConnect(src_call, dst_call, 0xFF, 0x00);
        samples = modem.transmit(frame.serialize());

    } else if (strcmp(message, "connect-fsk") == 0) {
        // The CONNECT retry: the engine sends an attempt's first CONNECT as DBPSK and every
        // retry as one 16-FSK codeword (handshake_mfsk.hpp), so emit the second one.
        frame_type = "CONNECT (16-FSK retry)";
        auto frame = v2::ConnectFrame::makeConnect(src_call, dst_call, 0xFF, 0x00);
        (void)modem.transmit(frame.serialize());
        samples = modem.transmit(frame.serialize());

    } else if (strcmp(message, "disconnect") == 0) {
        // DISCONNECT control frame (hardened 1-CW profile)
        frame_type = "DISCONNECT";
        auto frame = v2::ControlFrame::makeDisconnect(src_call, dst_call);
        samples = modem.transmit(frame.serialize());

    } else {
        // DATA frame with a text message, sent from the state a session is in after
        // MODE_CHANGE to this waveform and rung. OFDM data frames are fixed-size frames of the
        // session's codeword count, built the way the connection builds them; MC-DPSK data
        // frames are the session rung's compact frames, their CRC seeded from -s and -d.
        frame_type = "DATA";
        const auto mode = toWaveformMode(waveform);
        const std::string text(message);
        const auto mc_rung = (mode == protocol::WaveformMode::MC_DPSK)
                                 ? mcDpskSessionRung(mod)
                                 : std::nullopt;
        if (mc_rung) {
            joinMcDpskSessionRung(modem, *mc_rung, v2::hashCallsign(src_call),
                                  v2::hashCallsign(dst_call));
        } else {
            modem.joinConnectedSession(mode, mod, rate);
            if (protocol::isOFDMMode(mode)) {
                // A session's OFDM frames are carrier-LDPC interleaved (every current build
                // negotiates PHY_MASK_V1), and prx's OFDM receivers expect it.
                modem.setCarrierLdpcInterleaver(true);
            }
        }
        if (mc_rung) {
            const size_t capacity =
                protocol::mcdpsk_frame::payloadCapacity(mc_rung->cw_count, mc_rung->code_rate);
            if (text.size() > capacity) {
                std::cerr << "Error: " << text.size() << " bytes do not fit one "
                          << modulationToString(mc_rung->modulation) << " frame (" << capacity
                          << " bytes)\n";
                return 1;
            }
            auto frame = v2::DataFrame::makeData(src_call, dst_call, 1, text);
            samples = modem.transmit(frame.serialize());
        } else if (protocol::isOFDMMode(mode)) {
            const int cw = modem.getFixedFrameCodewords();
            const size_t capacity = v2::getFixedFramePayloadCapacity(rate, cw);
            if (text.size() > capacity) {
                std::cerr << "Error: " << text.size() << " bytes do not fit one " << cw
                          << "-codeword " << modulationToString(mod) << " "
                          << codeRateToString(rate) << " frame (" << capacity << " bytes)\n";
                return 1;
            }
            auto frame = v2::makeFixedDataFrame(src_call, dst_call, 1,
                                                Bytes(text.begin(), text.end()), rate, cw);
            samples = modem.transmit(frame.serialize());
        }
    }

    if (samples.empty()) {
        std::cerr << "Error: the modem refused the " << frame_type << " frame (see the log)\n";
        return 1;
    }

    std::cerr << "  Frame: " << frame_type;
    if (frame_type == "DATA") {
        std::cerr << " (" << waveformLabel(waveform) << " " << modulationToString(mod) << " "
                  << codeRateToString(waveform == WaveformType::DPSK ? CodeRate::R1_4 : rate)
                  << ")";
    } else {
        std::cerr << (waveform == WaveformType::OFDM_NARROW ? " (narrowband MC-DPSK)" : " (MC-DPSK)");
    }
    std::cerr << "\n";
    std::cerr << "  Samples: " << samples.size() << " ("
              << (samples.size() / 48000.0) << " sec)\n";

    // Write output
    if (output_file) {
        const std::string path(output_file);
        if (hasWavExtension(path)) {
            if (!tools::io::writeWavPCM16Mono(path, samples, 48000)) {
                std::cerr << "Error: Cannot write " << path << "\n";
                return 1;
            }
            std::cerr << "  Written to: " << path << " (48 kHz 16-bit WAV)\n";
        } else {
            std::ofstream out(path, std::ios::binary);
            if (!out) {
                std::cerr << "Error: Cannot open " << path << "\n";
                return 1;
            }
            out.write(reinterpret_cast<const char*>(samples.data()),
                      static_cast<std::streamsize>(samples.size() * sizeof(float)));
            std::cerr << "  Written to: " << path << " (raw float32, 48 kHz)\n";
        }
    } else {
        std::cout.write(reinterpret_cast<const char*>(samples.data()),
                        static_cast<std::streamsize>(samples.size() * sizeof(float)));
    }

    return 0;
}

// ============================================================================
// Protocol RX - ModemEngine receivers over the recording
// ============================================================================
// One station state that could have sent a frame of the recording.
struct ReceiverState {
    std::string label;                  // "MC-DPSK", "OFDM 16QAM R2/3", ...
    std::optional<protocol::WaveformMode> session;  // empty: idle (PING / CONNECT / control)
    Modulation mod = Modulation::QPSK;
    CodeRate rate = CodeRate::R1_4;
    // An MC-DPSK session rung (16-FSK, 16-FSK-F, DQPSK).
    std::optional<protocol::connection_policy::LadderRung> mc_rung;
    // The direction's callsign hashes: a session's compact DATA frames, MC-DPSK and OFDM alike,
    // check their CRC against them (0: not given, no session DATA frame decodes).
    uint32_t local_hash = 0;
    uint32_t peer_hash = 0;
};

struct Heard {
    double time_s = 0.0;         // when the receiver delivered it (frame end + decode latency)
    std::string receiver;
    bool ping = false;
    Bytes data;
    float snr_db = 0.0f;
    float cfo_hz = 0.0f;
    bool has_evm = false;
    float evm_db = 0.0f;
    Modulation mcdpsk_mod = Modulation::AUTO;  // the MC-DPSK rung a session frame decoded at
    std::string heard_by;                      // the receiver state's label
};

// Feed `audio` to a fresh ModemEngine in `state` the way the GUI feeds its own receiver in
// synchronous mode: feedAudio() then processRxBuffer(), 20 ms at a time. Frames are what the
// engine delivers (its raw-data callback, the protocol's input); the observers only add the
// measurements of each one.
std::vector<Heard> listen(const ReceiverState& state, const std::vector<float>& audio) {
    // No callsign and no log label: ModemEngine delivers only frames addressed to its callsign,
    // and with none set it takes the log label for one. A recording decoder hears every station.
    ModemEngine modem;
    modem.setSynchronousMode(true);
    if (state.mc_rung) {
        joinMcDpskSessionRung(modem, *state.mc_rung, state.local_hash, state.peer_hash);
    } else if (state.session) {
        modem.joinConnectedSession(*state.session, state.mod, state.rate);
        if (protocol::isOFDMMode(*state.session)) {
            // Every current build negotiates PHY_MASK_V1 in CONNECT / CONNECT_ACK: its OFDM
            // frames are carrier-LDPC interleaved.
            modem.setCarrierLdpcInterleaver(true);
            if (state.local_hash != 0 && state.peer_hash != 0) {
                modem.setMcDpskSessionAddresses(state.local_hash, state.peer_hash);
            }
        }
    }

    std::vector<Heard> heard;
    constexpr size_t kChunk = 960;                 // 20 ms
    constexpr size_t kPreroll = 24000;             // 0.5 s: a chirp at sample 0 is still found
    constexpr size_t kTail = 3 * 48000;            // flush the decoder's last frame
    size_t fed = 0;                                // samples fed, preroll included
    auto now_s = [&]() {
        return (static_cast<double>(fed) - static_cast<double>(kPreroll)) / 48000.0;
    };
    Heard measured;                                // metrics of the frame being delivered
    modem.setDecodeObserver([&](const DecodeResult& r) {
        measured = Heard{};
        measured.snr_db = r.snr_db;
        measured.cfo_hz = r.cfo_hz;
        measured.has_evm = r.has_evm_snr_db;
        measured.evm_db = r.evm_snr_db;
        if (r.decoded_mcdpsk) measured.mcdpsk_mod = r.decoded_mcdpsk_mod;
    });
    modem.setRawDataCallback([&](const Bytes& data, bool /*physical_turn_complete*/) {
        Heard h = measured;
        h.time_s = now_s();
        h.receiver = state.label;
        h.heard_by = state.label;
        // A session receiver also re-demodulates a failed first frame at the other rungs: name the
        // rung a DATA frame decoded at, not the receiver's (handshake and control frames ride their
        // own fixed profiles).
        const auto header = v2::parseHeader(data);
        if (state.mc_rung && h.mcdpsk_mod != Modulation::AUTO && header.valid &&
            header.type == v2::FrameType::DATA) {
            h.receiver = std::string("MC-DPSK ") + modulationToString(h.mcdpsk_mod);
        }
        h.data = data;
        heard.push_back(std::move(h));
    });
    modem.setPingObserver([&](float snr_db, float cfo_hz) {
        Heard h;
        h.time_s = now_s();
        h.receiver = state.label;
        h.ping = true;
        h.snr_db = snr_db;
        h.cfo_hz = cfo_hz;
        heard.push_back(std::move(h));
    });

    const std::vector<float> silence(kChunk, 0.0f);
    auto feed = [&](const float* p, size_t n) {
        modem.feedAudio(p, n);
        fed += n;
        modem.processRxBuffer();
    };
    for (size_t i = 0; i < kPreroll && g_running; i += kChunk) feed(silence.data(), kChunk);
    for (size_t i = 0; i < audio.size() && g_running; i += kChunk) {
        feed(audio.data() + i, std::min(kChunk, audio.size() - i));
    }
    for (size_t i = 0; i < kTail && g_running; i += kChunk) feed(silence.data(), kChunk);
    return heard;
}

// The monitor station over a recording (the monitor's session follower, MonitorStation: the GUI's
// receiver per followed direction, driven by the session events a listener can derive from the air):
// the same 20 ms blocks after half a second of silence, then 3 s of silence and finish(), as the
// replay feed. `on_block` runs after every block and after finish().
template <typename OnBlock>
void feedMonitorStation(MonitorStation& monitor, const std::vector<float>& audio, OnBlock&& on_block) {
    constexpr size_t kChunk = 960;
    constexpr size_t kPreroll = 24000;
    constexpr size_t kTail = 3 * 48000;
    const std::vector<float> silence(kChunk, 0.0f);
    auto feed = [&](const float* p, size_t n) {
        monitor.feedAudio(p, n);
        on_block(n);
    };
    for (size_t i = 0; i < kPreroll && g_running; i += kChunk) feed(silence.data(), kChunk);
    for (size_t i = 0; i < audio.size() && g_running; i += kChunk) {
        feed(audio.data() + i, std::min(kChunk, audio.size() - i));
    }
    for (size_t i = 0; i < kTail && g_running; i += kChunk) feed(silence.data(), kChunk);
    monitor.finish();
    on_block(0);
}

// The frames the monitor station decodes on a recording, as prx's default reports them
// (BUG-PRX-NO-SESSION-OFDM-DATA). A session's OFDM DATA needs a receiver that follows the session
// (its rung commands, burst descriptors, CRC seed); a receiver joined from the first sample, the
// rest of prx's set, decodes almost none. PINGs are left to that set.
std::vector<Heard> listenMonitor(const std::vector<float>& audio) {
    constexpr int64_t kPrerollMs = 500;
    MonitorStation monitor;
    std::vector<Heard> heard;
    feedMonitorStation(monitor, audio, [&](size_t) {
        MonitorEvent ev;
        while (monitor.events().pop(ev)) {
            if (ev.kind != MonitorEvent::Kind::Frame || ev.frame.empty()) continue;
            Heard h;
            h.time_s = static_cast<double>(ev.t_ms - kPrerollMs) / 1000.0;
            h.receiver = !ev.has_mode ? std::string("session")
                         : ev.waveform == protocol::WaveformMode::MC_DPSK
                             ? std::string("MC-DPSK session")
                         : ev.waveform == protocol::WaveformMode::OFDM_NARROW
                             ? std::string("OFDM-500 session")
                             : std::string("OFDM session");
            h.heard_by = "monitor";
            h.data = std::move(ev.frame);
            h.snr_db = std::isfinite(ev.snr_db) ? ev.snr_db : 0.0f;
            h.cfo_hz = std::isfinite(ev.cfo_hz) ? ev.cfo_hz : 0.0f;
            h.has_evm = std::isfinite(ev.evm_db);
            h.evm_db = h.has_evm ? ev.evm_db : 0.0f;
            heard.push_back(std::move(h));
        }
    });
    return heard;
}

// Every coherent wideband rung, the ones the auto ladder can command.
std::vector<std::pair<Modulation, CodeRate>> allOfdmRungs() {
    std::vector<std::pair<Modulation, CodeRate>> rungs;
    for (uint8_t idx = protocol::kRungIdxQpskR14; idx < protocol::kRungIdxCount; ++idx) {
        const auto pick = protocol::coherentRungFromIndex(idx);
        rungs.emplace_back(pick.mod, pick.rate);
    }
    return rungs;
}

std::string describeFrame(const Heard& h) {
    std::ostringstream os;
    if (h.ping) {
        os << "PING";
        return os.str();
    }
    const Bytes& data = h.data;
    if (auto connect = v2::ConnectFrame::deserialize(data)) {
        char dst_hex[16];
        std::snprintf(dst_hex, sizeof(dst_hex), "0x%06X",
                      static_cast<unsigned>(connect->dst_hash & 0xFFFFFFu));
        os << v2::frameTypeToString(connect->type) << " from "
           << displaySafeCallsign(connect->getSrcCallsign())  // off the air (INV-OFFAIR-001)
           << " to (hash " << dst_hex << ")";
        return os.str();
    }
    if (auto df = v2::DataFrame::deserialize(data)) {
        os << v2::frameTypeToString(df->type) << " from 0x" << std::hex << std::uppercase
           << std::setw(6) << std::setfill('0') << df->src_hash << std::dec
           << std::nouppercase << std::setfill(' ') << ", " << df->payload.size()
           << " bytes: \"" << displaySafe(df->payloadAsText()) << "\"";
        return os.str();
    }
    if (auto ctrl = v2::ControlFrame::deserialize(data)) {
        os << v2::frameTypeToString(ctrl->type) << " seq=" << ctrl->seq;
        return os.str();
    }
    const auto header = v2::parseHeader(data);
    if (header.valid) {
        os << v2::frameTypeToString(header.type) << " (" << data.size() << " bytes)";
    } else {
        os << "frame (" << data.size() << " bytes)";
    }
    return os.str();
}

bool loadAudio(const char* input_file, std::vector<float>& audio) {
    if (input_file && hasWavExtension(input_file)) {
        tools::io::LoadedWav wav;
        try {
            wav = tools::io::loadWavMono48k(input_file);
        } catch (const std::exception& e) {
            std::cerr << "Error: " << e.what() << "\n";
            return false;
        }
        std::cerr << "  WAV: " << wav.source_rate << " Hz, " << wav.source_bits << "-bit, "
                  << wav.source_channels << " channel(s)"
                  << (wav.source_rate != 48000 ? ", resampled to 48 kHz" : "") << "\n";
        audio = std::move(wav.samples_48k);
        return true;
    }
    std::ifstream infile;
    std::istream* input = &std::cin;
    if (input_file) {
        infile.open(input_file, std::ios::binary);
        if (!infile) {
            std::cerr << "Error: Cannot open " << input_file << "\n";
            return false;
        }
        input = &infile;
    }
    std::vector<float> buffer(4800);
    while (g_running) {
        input->read(reinterpret_cast<char*>(buffer.data()),
                    static_cast<std::streamsize>(buffer.size() * sizeof(float)));
        const size_t got = static_cast<size_t>(input->gcount()) / sizeof(float);
        audio.insert(audio.end(), buffer.begin(), buffer.begin() + static_cast<long>(got));
        if (got < buffer.size()) break;
    }
    return true;
}

int runProtocolRx(const char* input_file, WaveformType waveform,
                  std::optional<CodeRate> rate_opt, std::optional<Modulation> mod_opt,
                  const std::optional<std::pair<std::string, std::string>>& session_calls) {
    std::cerr << "Protocol RX";
    if (input_file) std::cerr << " from " << input_file;
    std::cerr << "\n";

    if (mod_opt && !isOfdmDataModulation(*mod_opt)) {
        std::cerr << "Error: -m selects the OFDM data modulation: qpsk, 8psk, 16qam or 32qam\n";
        return 1;
    }
    if (session_calls && rate_opt) {
        std::cerr << "Note: MC-DPSK session rungs run R1/4; -r applies to the OFDM receivers\n";
    }

    std::vector<float> audio;
    if (!loadAudio(input_file, audio)) return 1;
    std::cerr << "  Audio: " << audio.size() << " samples (" << (audio.size() / 48000.0)
              << " sec at 48 kHz)\n";

    // The station states a frame of the recording could come from. A session tells a receiver
    // its rung (MODE_CHANGE, burst descriptors); a recording does not, so every candidate rung
    // gets its own receiver. Each hears the whole recording, as a GUI in --monitor mode would.
    std::vector<ReceiverState> states;
    if (waveform == WaveformType::AUTO || waveform == WaveformType::DPSK) {
        states.push_back({"MC-DPSK", std::nullopt});                    // PING, CONNECT, control
        states.push_back({"MC-DPSK", protocol::WaveformMode::MC_DPSK});  // a session's control
        // A session's compact MC-DPSK DATA frames check their CRC against the two callsigns
        // (-s sender, -d receiver): one receiver per session rung. Without them no MC-DPSK DATA
        // frame decodes (no MC-DPSK DATA goes on the air outside a session's compact frames).
        if (session_calls && !mod_opt) {
            for (const Modulation m :
                 {Modulation::MFSK16, Modulation::MFSK16_FAST, Modulation::DQPSK}) {
                ReceiverState st{std::string("MC-DPSK ") + modulationToString(m),
                                 protocol::WaveformMode::MC_DPSK, m, CodeRate::R1_4};
                st.mc_rung = mcDpskSessionRung(m);
                st.local_hash = v2::hashCallsign(session_calls->second);
                st.peer_hash = v2::hashCallsign(session_calls->first);
                states.push_back(std::move(st));
            }
        }
    }
    struct OfdmPlan {
        protocol::WaveformMode mode;
        std::vector<std::pair<Modulation, CodeRate>> rungs;
    };
    std::vector<OfdmPlan> plans;
    auto pinned = [&](std::vector<std::pair<Modulation, CodeRate>> rungs) {
        std::vector<std::pair<Modulation, CodeRate>> kept;
        for (const auto& r : rungs) {
            if (mod_opt && r.first != *mod_opt) continue;
            if (rate_opt && r.second != *rate_opt) continue;
            kept.push_back(r);
        }
        if (kept.empty() && mod_opt && rate_opt) kept.emplace_back(*mod_opt, *rate_opt);
        return kept;
    };
    if (waveform == WaveformType::AUTO || waveform == WaveformType::OFDM_CHIRP) {
        plans.push_back({protocol::WaveformMode::OFDM_CHIRP, pinned(allOfdmRungs())});
    }
    if (waveform == WaveformType::OFDM_NARROW) {
        plans.push_back({protocol::WaveformMode::OFDM_NARROW, pinned(allOfdmRungs())});
    } else if (waveform == WaveformType::AUTO && !mod_opt && !rate_opt) {
        // The rungs a narrowband session can run: its ladder and the QPSK R1/4 floor.
        std::vector<std::pair<Modulation, CodeRate>> narrow_rungs = {
            {Modulation::QPSK, CodeRate::R1_4}};
        for (const auto& row : protocol::kNarrowCoherentLadder) {
            narrow_rungs.emplace_back(row.mod, row.rate);
        }
        plans.push_back({protocol::WaveformMode::OFDM_NARROW, narrow_rungs});
    }
    for (const auto& plan : plans) {
        for (const auto& [mod, rate] : plan.rungs) {
            ReceiverState st{std::string(plan.mode == protocol::WaveformMode::OFDM_NARROW
                                             ? "OFDM narrow "
                                             : "OFDM ") +
                                 modulationToString(mod) + " " + codeRateToString(rate),
                             plan.mode, mod, rate};
            if (session_calls) {
                st.local_hash = v2::hashCallsign(session_calls->second);
                st.peer_hash = v2::hashCallsign(session_calls->first);
            }
            states.push_back(std::move(st));
        }
    }
    std::vector<Heard> all;
    // These receivers join without a handshake: their group-start search waits for a chirp
    // (sync/acquisition_mode.hpp).
    sync::preferChirpAcquisitionWithoutHandshake();
    for (const auto& state : states) {
        if (!g_running) break;
        auto heard = listen(state, audio);
        all.insert(all.end(), std::make_move_iterator(heard.begin()),
                   std::make_move_iterator(heard.end()));
    }
    // Every frame (no -w / -m / -r pin): the monitor station too, for the frames of a session the
    // set above cannot follow (BUG-PRX-NO-SESSION-OFDM-DATA). A frame the set also decoded keeps
    // the set's report (it names the rung); the monitor adds only frames the set missed.
    size_t monitor_added = 0;
    const bool every_frame = waveform == WaveformType::AUTO && !mod_opt && !rate_opt;
    if (every_frame && g_running) {
        // The monitor follows each session from its handshake, as a station does (`prx --monitor`):
        // structure acquisition (until 2026-12-10 the set's chirp-only search leaked into it here:
        // it lost every warm group without a chirp anchor).
        sync::restoreStructureAcquisition();
        const size_t set_reports = all.size();
        for (auto& m : listenMonitor(audio)) {
            const bool known = std::any_of(all.begin(), all.begin() + set_reports, [&](const Heard& o) {
                return !o.ping && o.data == m.data && std::fabs(o.time_s - m.time_s) < 4.5;
            });
            if (known) continue;
            all.push_back(std::move(m));
            ++monitor_added;
        }
    }

    // One line per frame: several receivers can decode the same one (an MC-DPSK frame on both
    // MC-DPSK receivers, an OFDM control frame on every rung). Keep the first, earliest report.
    std::stable_sort(all.begin(), all.end(),
                     [](const Heard& a, const Heard& b) { return a.time_s < b.time_s; });
    // A PING is a bare dual chirp, and every OFDM frame and MC-DPSK session frame of a recording
    // opens with one: an idle MC-DPSK receiver reads the chirp of a frame it cannot demodulate as a
    // PING. Such a PING is that frame's preamble, not a frame of its own.
    auto opensSessionFrame = [&](const Heard& ping) {
        return std::any_of(all.begin(), all.end(), [&](const Heard& o) {
            const bool session_frame =
                o.receiver.rfind("OFDM", 0) == 0 || o.receiver.rfind("MC-DPSK ", 0) == 0;
            return !o.ping && session_frame && o.time_s >= ping.time_s - 0.5 &&
                   o.time_s - ping.time_s < 4.0;
        });
    };
    std::vector<Heard> frames;
    for (auto& h : all) {
        if (h.ping && opensSessionFrame(h)) continue;
        // The same frame from two receivers: a session receiver that first tried its own rung
        // reports a frame of another rung up to ~3.5 s after the matching receiver. One receiver
        // reports a frame once, and repeats of a frame are at least a frame length apart (a 16-FSK
        // CONNECT 5.6 s); PINGs carry no bytes, so two PINGs 3.2 s apart only merge within 1.5 s.
        const bool duplicate = std::any_of(frames.begin(), frames.end(), [&](const Heard& f) {
            const double window = (f.heard_by == h.heard_by || h.ping) ? 1.5 : 4.5;
            return f.ping == h.ping && f.data == h.data &&
                   std::fabs(f.time_s - h.time_s) < window;
        });
        if (!duplicate) frames.push_back(std::move(h));
    }

    int pings = 0;
    for (const auto& f : frames) {
        if (f.ping) ++pings;
        std::cout << std::fixed << std::setprecision(2) << std::setw(8) << f.time_s << " s  "
                  << std::left << std::setw(18) << f.receiver << std::right << "  "
                  << describeFrame(f) << "  SNR " << std::setprecision(1) << f.snr_db
                  << " dB, CFO " << std::showpos << f.cfo_hz << std::noshowpos << " Hz";
        if (f.has_evm) std::cout << ", EVM " << f.evm_db << " dB";
        std::cout << "\n";
    }

    std::cerr << "\n=== RX Statistics ===\n";
    std::cerr << "  Audio: " << audio.size() << " samples (" << (audio.size() / 48000.0)
              << " sec)\n";
    std::cerr << "  Receivers: " << states.size() << (every_frame ? " + the monitor station" : "")
              << "\n";
    std::cerr << "  Frames: " << frames.size() << "\n";
    if (every_frame) {
        std::cerr << "  Frames only the monitor station decoded: " << monitor_added << "\n";
    }
    std::cerr << "  PINGs: " << pings << "\n";

    return 0;
}

// ============================================================================
// Monitor RX - the monitor station over the recording
// ============================================================================
const char* monitorWaveformLabel(protocol::WaveformMode w) {
    switch (w) {
        case protocol::WaveformMode::MC_DPSK: return "MC-DPSK";
        case protocol::WaveformMode::OFDM_NARROW: return "OFDM-500";
        default: return "OFDM";
    }
}

void printMonitorEvent(const MonitorEvent& ev, int64_t preroll_ms) {
    const double t_s = static_cast<double>(ev.t_ms - preroll_ms) / 1000.0;
    std::cout << std::fixed << std::setprecision(2) << std::setw(8) << t_s << " s  " << std::left
              << std::setw(18) << (ev.receiver.empty() ? std::string("--") : ev.receiver)
              << std::right << "  " << displaySafe(ev.summary);
    if (ev.kind == MonitorEvent::Kind::Frame || ev.kind == MonitorEvent::Kind::Ping) {
        if (ev.has_mode) {
            std::cout << "  [" << monitorWaveformLabel(ev.waveform) << " "
                      << modulationToString(ev.modulation) << " " << codeRateToString(ev.code_rate);
            if (ev.burst_group >= 0) {
                std::cout << ", group " << ev.burst_group << "/" << ev.burst_index;
            }
            std::cout << "]";
        }
        if (std::isfinite(ev.snr_db)) {
            std::cout << "  SNR " << std::setprecision(1) << ev.snr_db << " dB";
        }
        if (std::isfinite(ev.cfo_hz)) {
            std::cout << ", CFO " << std::showpos << std::setprecision(1) << ev.cfo_hz
                      << std::noshowpos << " Hz";
        }
        if (std::isfinite(ev.evm_db)) {
            std::cout << ", EVM " << std::setprecision(1) << ev.evm_db << " dB";
        }
        if (ev.frame_fnv != 0) {
            char id[24];
            std::snprintf(id, sizeof(id), "%016llx", static_cast<unsigned long long>(ev.frame_fnv));
            std::cout << "  id=" << id;
        }
        // The frame without its addresses (a DATA frame's type, flags, seq and payload): the same
        // frame heard under placeholder addresses (joined mid-QSO by its CRC seed) and under the
        // stations' own has one aid.
        if (ev.has_frame_type && v2::isDataFrame(ev.frame_type)) {
            if (auto df = v2::DataFrame::deserialize(ev.frame)) {
                Bytes key{static_cast<uint8_t>(df->type), df->flags,
                          static_cast<uint8_t>(df->seq >> 8), static_cast<uint8_t>(df->seq & 0xFF)};
                key.insert(key.end(), df->payload.begin(), df->payload.end());
                char aid[24];
                std::snprintf(aid, sizeof(aid), "%016llx",
                              static_cast<unsigned long long>(gui::monitorFrameFnv(key)));
                std::cout << "  aid=" << aid;
            }
        }
    }
    std::cout << "\n";
}

// A DATA frame shown under placeholder addresses, re-keyed once they are identified: the id it has
// with the stations' addresses (the frame the stations' own receivers deliver).
uint64_t rekeyedFrameFnv(const Bytes& frame, uint32_t src_hash, uint32_t dst_hash) {
    auto df = v2::DataFrame::deserialize(frame);
    if (!df) return 0;
    df->src_hash = src_hash;
    df->dst_hash = dst_hash;
    return gui::monitorFrameFnv(df->serialize());
}

// When a file the monitor heard ends (MonitorTraffic: CRC OK, CRC FAIL or incomplete): one line a
// script can read, then the file written to `save_dir` (protocol::writeOffAirFile: a new file, 0644,
// quarantined) when its CRC matches and a directory is given. CRC OK is integrity against the
// channel, not proof of who sent it. The name off the air is escaped (INV-OFFAIR-001):
//   intercept <crc-ok|crc-fail|incomplete> from=<A> to=<B> heard=<n>/<m|?> holes=<n> size=<n>
//             saved=<path|-> <name>
void reportIntercept(const MonitorEvent& ev, const std::string& save_dir) {
    using S = MonitorEvent::FileState;
    if (ev.kind != MonitorEvent::Kind::FileProgress || ev.file_state == S::Receiving) return;
    std::string saved = "-";
    if (ev.file_state == S::Verified && ev.file_data && !save_dir.empty()) {
        const InterceptedSave r = writeInterceptedFile(
            save_dir, interceptedFileName(ev.utc_ms, ev.from, ev.to, ev.file_name), *ev.file_data);
        if (r.ok) {
            saved = r.path;
        } else {
            std::cerr << "  not saved: " << r.error << " (" << r.path << ")\n";
        }
    }
    const char* state = ev.file_state == S::Verified ? "crc-ok"
                        : ev.file_state == S::Failed ? "crc-fail"
                                                     : "incomplete";
    const std::string name = displaySafe(ev.file_name);
    std::cout << "intercept " << state << " from=" << interceptedStationToken(ev.from)
              << " to=" << interceptedStationToken(ev.to) << " heard=" << ev.file_received << "/"
              << (ev.file_wire_size > 0 ? std::to_string(ev.file_wire_size) : std::string("?"))
              << " holes=" << ev.file_holes << " size=" << ev.file_size << " saved=" << saved << " "
              << name << "\n";
}

int runMonitorRx(const char* input_file, double start_s, bool join_mid_qso,
                 const std::string& save_dir, const std::string& callbook_path) {
    std::cerr << "Monitor RX";
    if (input_file) std::cerr << " from " << input_file;
    std::cerr << "\n";
    std::vector<float> audio;
    if (!loadAudio(input_file, audio)) return 1;
    std::cerr << "  Audio: " << audio.size() << " samples (" << (audio.size() / 48000.0)
              << " sec at 48 kHz)\n";
    // --start: the monitor tunes in at that point of the recording (a listener arriving mid-QSO);
    // times stay on the recording's clock.
    const size_t start_sample = std::min(
        audio.size(), static_cast<size_t>(std::max(0.0, start_s) * 48000.0 + 0.5));
    if (start_sample > 0) {
        audio.erase(audio.begin(), audio.begin() + static_cast<std::ptrdiff_t>(start_sample));
        std::cerr << "  Start: " << (start_sample / 48000.0) << " s into the recording\n";
    }

    // The same blocks the GUI's synchronous receive loop and the replay feed (20 ms), after half a
    // second of silence (a chirp at sample 0 is still found; 25 whole blocks, so the recording's
    // block alignment is the replay's) and with 3 s of silence after it (the replay's drain).
    constexpr size_t kChunk = 960;
    constexpr size_t kPreroll = 24000;
    constexpr size_t kTail = 3 * 48000;
    const int64_t clock_offset_ms =
        static_cast<int64_t>(kPreroll * 1000 / 48000) -
        static_cast<int64_t>(static_cast<double>(start_sample) * 1000.0 / 48000.0);
    MonitorStation::Options options;
    options.join_mid_qso = join_mid_qso;
    // --callbook: names a station never named on the recording from the callsigns a station
    // remembered (as ~CALL, INV-CALLBOOK-001). Read only: prx never writes it.
    if (!callbook_path.empty()) {
        options.callbook = std::make_shared<ultra::gui::Callbook>();
        const auto st = options.callbook->load(callbook_path);
        std::cerr << "  Callbook: " << options.callbook->size() << " callsign(s)"
                  << (st.ok ? "" : " (could not be read)")
                  << (st.rejected > 0 ? " (lines not in its format ignored)" : "") << "\n";
    }
    MonitorStation monitor(options);
    size_t frames = 0, pings = 0, sessions = 0, joined = 0, peak_receivers = 0;
    // DATA frames shown under placeholder addresses, per placeholder pair, for their re-keyed ids.
    std::map<std::pair<uint32_t, uint32_t>, std::vector<Bytes>> placeholder_frames;
    constexpr int64_t kPrerollMs = static_cast<int64_t>(kPreroll * 1000 / 48000);
    // UTC: the recording ends when its file was last written (stdin: now), so an event's audio was
    // heard that long before the end.
    int64_t end_utc_ms = utcNowMs();
    if (input_file) {
        std::error_code ec;
        const auto ftime = std::filesystem::last_write_time(input_file, ec);
        if (!ec) {
            const auto sys = std::chrono::time_point_cast<std::chrono::system_clock::duration>(
                ftime - std::filesystem::file_time_type::clock::now() +
                std::chrono::system_clock::now());
            end_utc_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             sys.time_since_epoch())
                             .count();
        }
    }
    const int64_t end_audio_ms = kPrerollMs + static_cast<int64_t>(audio.size() * 1000 / 48000);
    const auto stampUtc = [&](MonitorEvent& e) { e.utc_ms = end_utc_ms - (end_audio_ms - e.t_ms); };

    // Messages, data blocks and files reassembled from the frames, as the GUI's monitor does
    // (MonitorRunner). Printed with receiver --.
    MonitorTraffic traffic;
    size_t files_verified = 0, files_failed = 0, files_incomplete = 0;
    int64_t now_ms = 0;
    const auto derivedEvent = [&](MonitorEvent& d) {
        stampUtc(d);
        printMonitorEvent(d, clock_offset_ms);
        if (d.kind == MonitorEvent::Kind::FileProgress) {
            files_verified += d.file_state == MonitorEvent::FileState::Verified;
            files_failed += d.file_state == MonitorEvent::FileState::Failed;
            files_incomplete += d.file_state == MonitorEvent::FileState::Incomplete;
            reportIntercept(d, save_dir);
        }
    };
    auto drain = [&]() {
        MonitorEvent ev;
        while (monitor.events().pop(ev)) {
            if (ev.kind == MonitorEvent::Kind::Frame) ++frames;
            if (ev.kind == MonitorEvent::Kind::Ping) ++pings;
            if (ev.kind == MonitorEvent::Kind::SessionStart) ++sessions;
            if (ev.kind == MonitorEvent::Kind::SessionStart && ev.joined) ++joined;
            stampUtc(ev);
            printMonitorEvent(ev, clock_offset_ms);
            if (ev.kind == MonitorEvent::Kind::Frame && ev.has_frame_type &&
                v2::isDataFrame(ev.frame_type) && !ev.from.empty() && ev.from[0] == '?') {
                placeholder_frames[{ev.from_hash, ev.to_hash}].push_back(ev.frame);
            }
            if (ev.kind == MonitorEvent::Kind::Identified) {
                auto it = placeholder_frames.find({ev.alias_from_hash, ev.alias_to_hash});
                if (it != placeholder_frames.end()) {
                    for (const Bytes& f : it->second) {
                        std::printf("%8s    rekey id=%016llx -> id=%016llx\n", "",
                                    static_cast<unsigned long long>(gui::monitorFrameFnv(f)),
                                    static_cast<unsigned long long>(
                                        rekeyedFrameFnv(f, ev.from_hash, ev.to_hash)));
                    }
                    std::fflush(stdout);
                    placeholder_frames.erase(it);
                }
            }
            // MonitorTraffic needs Identified too: it moves a placeholder direction's reassembly.
            for (MonitorEvent& d : traffic.onEvent(ev)) derivedEvent(d);
        }
        for (MonitorEvent& d : traffic.flushProgress(now_ms)) derivedEvent(d);
    };
    const std::vector<float> silence(kChunk, 0.0f);
    auto feed = [&](const float* p, size_t n) {
        monitor.feedAudio(p, n);
        now_ms += static_cast<int64_t>(n * 1000 / 48000);
        peak_receivers = std::max(peak_receivers, monitor.receiverCount());
        drain();
    };
    for (size_t i = 0; i < kPreroll && g_running; i += kChunk) feed(silence.data(), kChunk);
    for (size_t i = 0; i < audio.size() && g_running; i += kChunk) {
        feed(audio.data() + i, std::min(kChunk, audio.size() - i));
    }
    for (size_t i = 0; i < kTail && g_running; i += kChunk) feed(silence.data(), kChunk);
    monitor.finish();
    drain();
    // A transfer still open when the recording ends: what was heard of it is all there is.
    for (MonitorEvent& d : traffic.closeAll(now_ms, "the recording ended")) derivedEvent(d);

    std::cerr << "\n=== Monitor Statistics ===\n";
    std::cerr << "  Audio: " << audio.size() << " samples (" << (audio.size() / 48000.0)
              << " sec)\n";
    std::cerr << "  Sessions: " << sessions << " (joined mid-QSO: " << joined << ")\n";
    std::cerr << "  Frames: " << frames << "\n";
    const auto js = monitor.joinStats();
    std::cerr << "  Seed candidates: " << js.candidates << " (confirmed by a second frame: "
              << js.seeds_confirmed << ", by a heard pair: " << js.seeds_by_pair
              << "; identified: " << js.identified << ")\n";
    std::cerr << "  Foreign burst groups dropped: " << js.foreign_groups_dropped << "\n";
    std::cerr << "  Rung ladder: " << js.ladder_frames << " lone frames, "
              << js.ladder_demodulations << " demodulations, " << js.ladder_decodes
              << " decodes, " << js.ladder_recovered << " recovered\n";
    std::cerr << "  MC-DPSK seed solves skipped (CPU bound): " << js.mcdpsk_solve_skipped
              << "; ambiguous chirps: " << js.mcdpsk_ambiguous << "\n";
    std::cerr << "  PINGs: " << pings << "\n";
    std::cerr << "  Receivers (most at once): " << peak_receivers << "\n";
    std::cerr << "  Files: " << files_verified << " complete with the sender's CRC, " << files_failed
              << " complete with a CRC failure, " << files_incomplete << " incomplete\n";
    std::cerr << "  Events dropped (queue full): " << monitor.events().dropped() << "\n";
    return 0;
}

// ============================================================================
// Main
// ============================================================================
int main(int argc, char* argv[]) {
    signal(SIGINT, signalHandler);

    struct LogFileCloser {
        void operator()(std::FILE* file) const {
            if (file) std::fclose(file);
        }
    };
    std::unique_ptr<std::FILE, LogFileCloser> log_file(nullptr);
    LogLevel log_level = LogLevel::INFO;
    bool log_level_set = false;
    bool log_categories_set = false;
    std::string log_categories;
    std::string log_file_path;

    const char* output_file = nullptr;
    const char* command = nullptr;
    const char* input_file = nullptr;
    std::string src_call = "N0CALL";
    std::string dst_call = "CQ";
    bool calls_given = false;  // prx: -s/-d name an MC-DPSK session's two stations
    bool monitor = false;      // prx --monitor: the monitor station
    double monitor_start_s = 0.0;  // prx --monitor --start: tune in that far into the recording
    bool monitor_join = true;      // prx --monitor --no-join: follow only sessions heard connecting
    std::string save_files;    // prx --monitor --save-files DIR: write intercepted files whose CRC matches
    std::string callbook_file;  // prx --monitor --callbook FILE: remembered callsigns (read only)
    WaveformType waveform = WaveformType::AUTO;
    std::optional<CodeRate> rate;
    std::optional<Modulation> mod;

    setOperatorLogProfile();

    // Parse arguments
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "-o") == 0 && i + 1 < argc) {
            output_file = argv[++i];
        } else if (strcmp(argv[i], "-s") == 0 && i + 1 < argc) {
            src_call = argv[++i];
            calls_given = true;
        } else if (strcmp(argv[i], "-d") == 0 && i + 1 < argc) {
            dst_call = argv[++i];
            calls_given = true;
        } else if (strcmp(argv[i], "-w") == 0 && i + 1 < argc) {
            const char* value = argv[++i];
            auto parsed = parseWaveform(value);
            if (!parsed) {
                std::cerr << "Unknown waveform: " << value
                          << " (use auto, ofdm, narrow, mcdpsk)\n";
                return 1;
            }
            waveform = *parsed;
        } else if (strcmp(argv[i], "-m") == 0 && i + 1 < argc) {
            const char* value = argv[++i];
            const std::string token = tools::cli::normalizedToken(value);
            std::optional<Modulation> parsed;
            if (token == "16fsk") {
                parsed = Modulation::MFSK16;
            } else if (token == "16fsk_f") {
                parsed = Modulation::MFSK16_FAST;
            } else {
                parsed = tools::cli::parseModulation(value);
            }
            if (!parsed) {
                std::cerr << "Unknown modulation: " << value
                          << " (use qpsk, 8psk, 16qam, 32qam; MC-DPSK: 16fsk, 16fsk-f, dqpsk)\n";
                return 1;
            }
            mod = *parsed;
        } else if (strcmp(argv[i], "-r") == 0 && i + 1 < argc) {
            const char* value = argv[++i];
            auto parsed = tools::cli::parseCodeRate(value);
            if (!parsed) {
                std::cerr << "Unknown code rate: " << value
                          << " (use " << tools::cli::codeRateChoices() << ")\n";
                return 1;
            }
            rate = *parsed;
        } else if (strcmp(argv[i], "--monitor") == 0) {
            monitor = true;
        } else if (strcmp(argv[i], "--start") == 0 && i + 1 < argc) {
            monitor_start_s = std::atof(argv[++i]);
        } else if (strcmp(argv[i], "--no-join") == 0) {
            monitor_join = false;
        } else if (strcmp(argv[i], "--save-files") == 0 && i + 1 < argc) {
            save_files = argv[++i];
        } else if (strcmp(argv[i], "--callbook") == 0 && i + 1 < argc) {
            callbook_file = argv[++i];
        } else if (strcmp(argv[i], "--log-level") == 0 && i + 1 < argc) {
            const char* value = argv[++i];
            if (!parseLogLevel(value, log_level)) {
                std::cerr << "Invalid --log-level: " << value
                          << " (use error, warn, info, debug, or trace)\n";
                return 1;
            }
            log_level_set = true;
        } else if ((strcmp(argv[i], "--log-category") == 0 ||
                    strcmp(argv[i], "--log-categories") == 0) && i + 1 < argc) {
            log_categories = argv[++i];
            log_categories_set = true;
        } else if (strcmp(argv[i], "--log-file") == 0 && i + 1 < argc) {
            log_file_path = argv[++i];
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            printUsage(argv[0]);
            return 0;
        } else if (argv[i][0] != '-') {
            if (!command) {
                command = argv[i];
            } else if (!input_file) {
                input_file = argv[i];
            }
        } else {
            std::cerr << "Unknown option: " << argv[i] << "\n";
            printUsage(argv[0]);
            return 1;
        }
    }

    // prx runs a dozen decoders over the same audio; their per-frame chatter would bury the
    // result lines, so it defaults to warnings only.
    if (!log_level_set && command && strcmp(command, "prx") == 0) {
        log_level = LogLevel::WARN;
    }
    setLogLevel(log_level);
    if (log_level_set && log_level >= LogLevel::DEBUG && !log_categories_set) {
        setDeveloperLogProfile();
    }
    if (log_categories_set && !setLogCategories(log_categories)) {
        std::cerr << "Invalid --log-category list: " << log_categories << "\n";
        return 1;
    }
    if (!log_file_path.empty()) {
        log_file.reset(std::fopen(log_file_path.c_str(), "a"));
        if (!log_file) {
            std::cerr << "Failed to open --log-file " << log_file_path << "\n";
            return 1;
        }
        setLogFile(log_file.get());
    }

    if (!command) {
        printUsage(argv[0]);
        return 1;
    }

    if (strcmp(command, "info") == 0) {
        printInfo();
        return 0;
    } else if (strcmp(command, "ptx") == 0) {
        return runProtocolTx(input_file, output_file, src_call, dst_call, waveform, rate, mod);
    } else if (strcmp(command, "prx") == 0 && monitor) {
        // The monitor follows each session from its handshake (the chirp CFO reference included):
        // its receivers acquire as the station's do.
        return runMonitorRx(input_file, monitor_start_s, monitor_join, save_files, callbook_file);
    } else if (strcmp(command, "prx") == 0) {
        std::optional<std::pair<std::string, std::string>> session_calls;
        if (calls_given) session_calls = std::make_pair(src_call, dst_call);
        return runProtocolRx(input_file, waveform, rate, mod, session_calls);
    } else {
        std::cerr << "Unknown command: " << command << "\n";
        printUsage(argv[0]);
        return 1;
    }
}
