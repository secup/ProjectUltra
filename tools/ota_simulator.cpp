#include "ota_simulator/clip_gen.hpp"
#include "ota_channel_core/models.hpp"
#include "ota_channel_core/session_manager.hpp"
#include "ota_simulator_service/auth_allowlist.hpp"
#include "ota_simulator_service/ota_simulator_service.hpp"
#include "ultra/version.hpp"

#include <map>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <grpcpp/grpcpp.h>

namespace {

namespace channel = ultra::ota_channel_core;
namespace service = ultra::ota_simulator_service;

volatile std::sig_atomic_t g_stop_signal = 0;

struct BindAddress {
    std::string host = "127.0.0.1";
    uint16_t port = 0;
};

struct ServeOptions {
    BindAddress grpc_bind{.host = "127.0.0.1", .port = 47000};
    BindAddress udp_bind{.host = "127.0.0.1", .port = 0};
    std::filesystem::path tokens_path;
    std::filesystem::path captures_root = "captures";
    channel::ChannelType lobby_channel = channel::ChannelType::AWGN;
    float lobby_snr_db = 15.0f;
    uint64_t lobby_seed = 42;
    uint32_t lobby_station_cap = 16;
    std::map<std::string, float> lobby_tx_level_db;  // --lobby-tx-level-db "CHARLIE:-10"
    std::map<std::string, float> lobby_dial_hz;    // --lobby-dial-hz "ALPHA:3.65,BRAVO:-3.65"
    std::map<std::string, float> lobby_rx_cfo_hz;  // --lobby-rx-cfo-hz "BRAVO:2.5,ALPHA:-2.5"
    std::vector<channel::CfoProfilePoint> lobby_cfo_profile;  // --lobby-cfo-profile "0:73,100:-18"
    std::map<std::string, float> lobby_dial_profile_scale;  // --lobby-dial-profile-scale "ALPHA:0.5,BRAVO:-0.5"
    std::map<std::string, float> lobby_rx_cfo_profile_scale;  // --lobby-rx-cfo-profile-scale "BRAVO:1,ALPHA:-1"
    std::map<std::string, float> lobby_clock_ppm;  // --lobby-clock-ppm "BRAVO:25,ALPHA:-25"
    std::map<std::string, float> lobby_rx_clock_ppm;  // --lobby-rx-clock-ppm "BRAVO:50,ALPHA:-50"
    std::map<std::string, std::filesystem::path> lobby_listeners;  // --lobby-listener ID=FILE
    channel::TxPaConfig lobby_tx_pa;  // --lobby-tx-pa "pep=0.5,drive_db=3" (the senders' ALC/PA)
    float lobby_rx_filter_low_hz = 0.0f;   // --lobby-rx-filter LOW-HIGH (every receiver's IF filter)
    float lobby_rx_filter_high_hz = 0.0f;
    float lobby_rx_gain_db = 0.0f;         // --lobby-rx-gain-db G (every receiver's audio level)
    std::vector<channel::SnrProfilePoint> lobby_snr_profile;  // --lobby-snr-profile "0:-3,120:20"
    bool lobby_half_duplex = true;          // --lobby-full-duplex turns the radios' T/R blanking off
    float lobby_tr_recovery_ms = 20.0f;     // --lobby-tr-recovery-ms MS
    float lobby_vox_attack_ms = 0.0f;       // --lobby-vox-attack-ms MS (0 = PTT keying)
    float lobby_vox_hang_ms = 0.0f;         // --lobby-vox-hang-ms MS
    uint32_t shutdown_deadline_seconds = 60;
    std::filesystem::path noise_bed_wav;
};

void usage() {
    std::cerr
        << "Usage:\n"
        << "  ota_simulator gen --frame FRAME --callsign CALL [--peer-callsign CALL] --out FILE.wav\n"
        << "  ota_simulator serve --bind HOST:PORT --tokens FILE [--udp-bind HOST:PORT]\n"
        << "      [--noise-bed-wav FILE.wav]\n"
        << "      [--lobby-dial-hz ID:HZ,...]  each station's dial error (its TX and RX): station j\n"
        << "          hears station i at dial(i) - dial(j); every (sender, receiver) pair is its own\n"
        << "          path (own fading, offsets); absent = 0\n"
        << "      [--lobby-clock-ppm ID:PPM,...]  each station's soundcard clock error: j hears i's\n"
        << "          stream at clock(i) - clock(j) ppm\n"
        << "      [--lobby-tx-level-db ID:DB,...]  a sender's level on every path it transmits (dB vs\n"
        << "          the lobby SNR; -10 = a station heard 10 dB weaker); absent = 0\n"
        << "      [--lobby-rx-cfo-hz RX:HZ,...] [--lobby-rx-clock-ppm RX:PPM,...]  per-receiver extra\n"
        << "          offsets, added to everything that station hears\n"
        << "      [--lobby-cfo-profile T:HZ,... --lobby-dial-profile-scale ID:S,...]  the dial offset\n"
        << "          over channel time (piecewise linear, phase-continuous): station i's dial moves by\n"
        << "          S(i) x the profile; or --lobby-rx-cfo-profile-scale RX:S,... (each receiver hears\n"
        << "          the profile times S, replacing its --lobby-rx-cfo-hz)\n"
        << "      [--lobby-listener ID=FILE]  (repeatable) a listen-only station ID in the lobby: never\n"
        << "          transmits; what it hears goes to FILE (raw float32 mono, 48 kHz)\n"
        << "      [--lobby-tx-pa on|pep=0.5,drive_db=3,p=2,sat_db=3,attack_ms=2,release_ms=300]\n"
        << "      [--lobby-rx-filter LOW-HIGH]  receivers' IF filter passband in Hz, e.g. 1250-1750\n"
        << "      [--lobby-rx-gain-db G]  receivers' audio level in dB (AF/line/sound-card gain), e.g. -30\n"
        << "      [--lobby-snr-profile T:DB,...]  the path's SNR over time (s since the first TX sample),\n"
        << "          piecewise linear; the noise floor stays at --lobby-snr-db (use the profile's maximum)\n"
        << "      [--lobby-full-duplex]  stations hear while they transmit (default: half-duplex radios,\n"
        << "          receive blanked while keyed + --lobby-tr-recovery-ms MS, default 20)\n"
        << "      [--lobby-vox-attack-ms MS --lobby-vox-hang-ms MS]  VOX-keyed radios: the first MS of a\n"
        << "          transmission after silence never reaches the air; the transmitter holds HANG MS\n"
        << "          after the last audio (default: PTT keying)\n";
}

void handleStopSignal(int signal) {
    g_stop_signal = signal;
}


std::string requireValue(int& i, int argc, char** argv, const std::string& opt) {
    if (i + 1 >= argc) {
        throw std::runtime_error(opt + " requires a value");
    }
    return argv[++i];
}

uint32_t parseUint32(const std::string& value, uint32_t max_value, const std::string& opt) {
    size_t pos = 0;
    const unsigned long parsed = std::stoul(value, &pos, 10);
    if (pos != value.size() || parsed > max_value) {
        throw std::runtime_error(opt + " is out of range");
    }
    return static_cast<uint32_t>(parsed);
}

uint64_t parseUint64(const std::string& value, const std::string& opt) {
    size_t pos = 0;
    const unsigned long long parsed = std::stoull(value, &pos, 10);
    if (pos != value.size()) {
        throw std::runtime_error(opt + " must be an integer");
    }
    return static_cast<uint64_t>(parsed);
}

BindAddress parseBindAddress(const std::string& value, const std::string& opt) {
    const auto pos = value.rfind(':');
    if (pos == std::string::npos || pos == 0 || pos + 1 == value.size()) {
        throw std::runtime_error(opt + " must be HOST:PORT");
    }
    const uint32_t port = parseUint32(
        value.substr(pos + 1), std::numeric_limits<uint16_t>::max(), opt);
    return {.host = value.substr(0, pos), .port = static_cast<uint16_t>(port)};
}

std::string toTarget(const BindAddress& bind) {
    return bind.host + ":" + std::to_string(bind.port);
}

int runGen(int argc, char** argv) {
    ultra::tools::ota::ClipGenOptions options;
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--frame") {
            options.frame = requireValue(i, argc, argv, arg);
        } else if (arg == "--callsign") {
            options.callsign = requireValue(i, argc, argv, arg);
        } else if (arg == "--peer-callsign" || arg == "--peer") {
            options.peer_callsign = requireValue(i, argc, argv, arg);
        } else if (arg == "--out") {
            options.out_path = requireValue(i, argc, argv, arg);
        } else {
            throw std::runtime_error("unknown gen argument: " + arg);
        }
    }
    return ultra::tools::ota::generateClip(options);
}


ServeOptions parseServeOptions(int argc, char** argv) {
    ServeOptions options;
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--bind") {
            options.grpc_bind = parseBindAddress(requireValue(i, argc, argv, arg), arg);
        } else if (arg == "--udp-bind") {
            options.udp_bind = parseBindAddress(requireValue(i, argc, argv, arg), arg);
        } else if (arg == "--tokens") {
            options.tokens_path = requireValue(i, argc, argv, arg);
        } else if (arg == "--captures-root") {
            options.captures_root = requireValue(i, argc, argv, arg);
        } else if (arg == "--lobby-channel") {
            auto channel_type = channel::parseChannelType(requireValue(i, argc, argv, arg));
            if (!channel_type) {
                throw std::runtime_error("unknown lobby channel");
            }
            options.lobby_channel = *channel_type;
        } else if (arg == "--lobby-snr-db") {
            options.lobby_snr_db = std::stof(requireValue(i, argc, argv, arg));
        } else if (arg == "--lobby-seed") {
            options.lobby_seed = parseUint64(requireValue(i, argc, argv, arg), arg);
        } else if (arg == "--lobby-cfo-profile") {
            const auto parsed = channel::parseCfoProfileSpec(requireValue(i, argc, argv, arg));
            if (!parsed) {
                throw std::runtime_error(
                    "--lobby-cfo-profile expects T:HZ[,T:HZ...] with T (s) increasing from >= 0 "
                    "and |HZ| <= 500");
            }
            options.lobby_cfo_profile = *parsed;
        } else if (arg == "--lobby-rx-cfo-hz" || arg == "--lobby-rx-cfo-profile-scale" ||
                   arg == "--lobby-dial-hz" || arg == "--lobby-dial-profile-scale" ||
                   arg == "--lobby-clock-ppm" || arg == "--lobby-rx-clock-ppm" ||
                   arg == "--lobby-tx-level-db") {
            // Comma-separated STATION:VALUE pairs (station = its OTASim station id).
            auto& target = arg == "--lobby-rx-cfo-hz"             ? options.lobby_rx_cfo_hz
                           : arg == "--lobby-rx-cfo-profile-scale" ? options.lobby_rx_cfo_profile_scale
                           : arg == "--lobby-dial-hz"              ? options.lobby_dial_hz
                           : arg == "--lobby-dial-profile-scale"   ? options.lobby_dial_profile_scale
                           : arg == "--lobby-clock-ppm"            ? options.lobby_clock_ppm
                           : arg == "--lobby-tx-level-db"          ? options.lobby_tx_level_db
                                                                   : options.lobby_rx_clock_ppm;
            std::string spec = requireValue(i, argc, argv, arg);
            size_t pos = 0;
            while (pos < spec.size()) {
                const size_t comma = spec.find(',', pos);
                const std::string item =
                    spec.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
                const size_t colon = item.find(':');
                if (colon == std::string::npos || colon == 0) {
                    throw std::runtime_error(arg + " expects STATION:VALUE[,STATION:VALUE]");
                }
                target[item.substr(0, colon)] = std::stof(item.substr(colon + 1));
                if (comma == std::string::npos) break;
                pos = comma + 1;
            }
        } else if (arg == "--lobby-listener") {
            const std::string spec = requireValue(i, argc, argv, arg);
            const size_t eq = spec.find('=');
            if (eq == std::string::npos || eq == 0 || eq + 1 == spec.size()) {
                throw std::runtime_error("--lobby-listener expects STATION_ID=FILE");
            }
            options.lobby_listeners[spec.substr(0, eq)] = spec.substr(eq + 1);
        } else if (arg == "--lobby-tx-pa") {
            const std::string spec = requireValue(i, argc, argv, arg);
            const auto parsed = channel::parseTxPaSpec(spec);
            if (!parsed) {
                throw std::runtime_error(
                    "--lobby-tx-pa expects on | key=value[,...] with pep, drive_db, p, sat_db, "
                    "attack_ms, release_ms");
            }
            options.lobby_tx_pa = *parsed;
        } else if (arg == "--lobby-rx-filter") {
            const std::string spec = requireValue(i, argc, argv, arg);
            const auto dash = spec.find('-');
            if (dash == std::string::npos || dash == 0) {
                throw std::runtime_error("--lobby-rx-filter expects LOW-HIGH in Hz, e.g. 1250-1750");
            }
            options.lobby_rx_filter_low_hz = std::stof(spec.substr(0, dash));
            options.lobby_rx_filter_high_hz = std::stof(spec.substr(dash + 1));
            if (!(options.lobby_rx_filter_low_hz > 0.0f &&
                  options.lobby_rx_filter_high_hz > options.lobby_rx_filter_low_hz &&
                  options.lobby_rx_filter_high_hz < 24000.0f)) {
                throw std::runtime_error("--lobby-rx-filter needs 0 < LOW < HIGH < 24000");
            }
        } else if (arg == "--lobby-rx-gain-db") {
            options.lobby_rx_gain_db = std::stof(requireValue(i, argc, argv, arg));
            if (!(options.lobby_rx_gain_db >= -80.0f && options.lobby_rx_gain_db <= 40.0f)) {
                throw std::runtime_error("--lobby-rx-gain-db needs -80 <= G <= 40");
            }
        } else if (arg == "--lobby-snr-profile") {
            const std::string spec = requireValue(i, argc, argv, arg);
            const auto parsed = channel::parseSnrProfileSpec(spec);
            if (!parsed) {
                throw std::runtime_error(
                    "--lobby-snr-profile expects T:DB[,T:DB...] with T (s) increasing from >= 0 "
                    "and -60 <= DB <= 80");
            }
            options.lobby_snr_profile = *parsed;
        } else if (arg == "--lobby-full-duplex") {
            options.lobby_half_duplex = false;
        } else if (arg == "--lobby-vox-attack-ms") {
            options.lobby_vox_attack_ms = std::stof(requireValue(i, argc, argv, arg));
            if (!(options.lobby_vox_attack_ms >= 0.0f && options.lobby_vox_attack_ms <= 1000.0f)) {
                throw std::runtime_error("--lobby-vox-attack-ms needs 0 <= MS <= 1000");
            }
        } else if (arg == "--lobby-vox-hang-ms") {
            options.lobby_vox_hang_ms = std::stof(requireValue(i, argc, argv, arg));
            if (!(options.lobby_vox_hang_ms >= 0.0f && options.lobby_vox_hang_ms <= 5000.0f)) {
                throw std::runtime_error("--lobby-vox-hang-ms needs 0 <= MS <= 5000");
            }
        } else if (arg == "--lobby-tr-recovery-ms") {
            options.lobby_tr_recovery_ms = std::stof(requireValue(i, argc, argv, arg));
            if (!(options.lobby_tr_recovery_ms >= 0.0f && options.lobby_tr_recovery_ms <= 500.0f)) {
                throw std::runtime_error("--lobby-tr-recovery-ms needs 0 <= MS <= 500");
            }
        } else if (arg == "--lobby-station-cap") {
            options.lobby_station_cap = parseUint32(
                requireValue(i, argc, argv, arg), 1024, arg);
        } else if (arg == "--shutdown-deadline-sec") {
            // A day: the gate's ceiling for a slow run (8 KB over MC-DPSK at ~25 bps, ~80 min) passed
            // the old one-hour cap and the server refused to start.
            options.shutdown_deadline_seconds = parseUint32(
                requireValue(i, argc, argv, arg), 86400, arg);
        } else if (arg == "--noise-bed-wav") {
            options.noise_bed_wav = requireValue(i, argc, argv, arg);
        } else {
            throw std::runtime_error("unknown serve argument: " + arg);
        }
    }
    if (options.tokens_path.empty()) {
        throw std::runtime_error("serve requires --tokens");
    }
    if (options.lobby_station_cap == 0) {
        throw std::runtime_error("--lobby-station-cap must be non-zero");
    }
    if (options.lobby_channel == channel::ChannelType::REAL_HF_LOOP &&
        options.noise_bed_wav.empty()) {
        throw std::runtime_error("real_hf_loop requires --noise-bed-wav");
    }
    return options;
}

int runServe(int argc, char** argv) {
    const ServeOptions options = parseServeOptions(argc, argv);

    service::AuthAllowlist auth;
    std::string error;
    if (!auth.loadFromFile(options.tokens_path, &error)) {
        throw std::runtime_error(error);
    }
    if (auth.empty()) {
        throw std::runtime_error("token allowlist is empty");
    }

    std::shared_ptr<const std::vector<float>> real_hf_loop_noise;
    if (!options.noise_bed_wav.empty()) {
        auto samples = channel::loadRealHfLoopNoiseBedWav(options.noise_bed_wav.string());
        real_hf_loop_noise =
            std::make_shared<const std::vector<float>>(std::move(samples));
    }

    auto lobby = channel::SessionManager::defaultLobbyConfig();
    lobby.default_channel_model = options.lobby_channel;
    lobby.default_snr_db = options.lobby_snr_db;
    lobby.seed = options.lobby_seed;
    lobby.station_cap = options.lobby_station_cap;
    lobby.dial_hz = options.lobby_dial_hz;
    lobby.tx_level_db = options.lobby_tx_level_db;
    lobby.rx_cfo_hz = options.lobby_rx_cfo_hz;
    lobby.cfo_profile = options.lobby_cfo_profile;
    lobby.dial_profile_scale = options.lobby_dial_profile_scale;
    lobby.rx_cfo_profile_scale = options.lobby_rx_cfo_profile_scale;
    lobby.clock_ppm = options.lobby_clock_ppm;
    lobby.rx_clock_ppm = options.lobby_rx_clock_ppm;
    lobby.tx_pa = options.lobby_tx_pa;
    lobby.rx_filter_low_hz = options.lobby_rx_filter_low_hz;
    lobby.rx_filter_high_hz = options.lobby_rx_filter_high_hz;
    lobby.rx_gain_db = options.lobby_rx_gain_db;
    lobby.snr_profile = options.lobby_snr_profile;
    lobby.half_duplex_radios = options.lobby_half_duplex;
    lobby.tr_recovery_ms = options.lobby_tr_recovery_ms;
    lobby.vox_attack_ms = options.lobby_vox_attack_ms;
    lobby.vox_hang_ms = options.lobby_vox_hang_ms;
    for (const auto& point : options.lobby_snr_profile) {
        if (point.snr_db > options.lobby_snr_db) {
            std::cerr << "ota_simulator: --lobby-snr-profile reaches " << point.snr_db
                      << " dB above --lobby-snr-db " << options.lobby_snr_db
                      << ": the signal is scaled up (keep --lobby-snr-db at the profile's maximum)\n";
            break;
        }
    }
    lobby.real_hf_loop_noise = real_hf_loop_noise;

    service::OtaSimulatorServiceConfig config;
    config.udp_bind_host = options.udp_bind.host;
    config.udp_bind_port = options.udp_bind.port;
    config.capture_root = options.captures_root;
    config.real_hf_loop_noise = real_hf_loop_noise;
    config.lobby_config = lobby;
    config.lobby_listeners = options.lobby_listeners;

    service::OtaSimulatorService control(std::move(auth), std::move(config));
    if (!control.start(&error)) {
        throw std::runtime_error(error);
    }

    grpc::ServerBuilder builder;
    int selected_port = 0;
    builder.AddListeningPort(
        toTarget(options.grpc_bind),
        grpc::InsecureServerCredentials(),
        &selected_port);
    builder.RegisterService(&control);
    std::unique_ptr<grpc::Server> server = builder.BuildAndStart();
    if (!server) {
        control.shutdown();
        throw std::runtime_error("failed to start gRPC server");
    }

    std::cout << "OTASIM_SERVE_READY"
              << " project_version=" << ultra::kProjectUltraVersion
              << " grpc_version=" << grpc::Version()
              << " grpc=" << options.grpc_bind.host << ":" << selected_port
              << " udp=" << control.audioHost() << ":" << control.audioPort()
              << " lobby_session=" << channel::kLobbySessionId
              << " lobby_channel=" << channel::channelTypeName(options.lobby_channel)
              << " lobby_snr_db=" << options.lobby_snr_db
              << " lobby_dial_hz=" << [&] {
                     std::string out;
                     for (const auto& [id, hz] : options.lobby_dial_hz) {
                         if (!out.empty()) out += ',';
                         out += id + ":" + std::to_string(hz);
                     }
                     return out.empty() ? std::string("none") : out;
                 }()
              << " lobby_clock_ppm=" << [&] {
                     std::string out;
                     for (const auto& [id, ppm] : options.lobby_clock_ppm) {
                         if (!out.empty()) out += ',';
                         out += id + ":" + std::to_string(ppm);
                     }
                     return out.empty() ? std::string("none") : out;
                 }()
              << " lobby_listeners=" << [&] {
                     std::string out;
                     for (const auto& [id, path] : options.lobby_listeners) {
                         if (!out.empty()) out += ',';
                         out += id + "=" + path.string();
                     }
                     return out.empty() ? std::string("none") : out;
                 }()
              << " lobby_rx_cfo_hz=" << [&] {
                     std::string out;
                     for (const auto& [rx, hz] : options.lobby_rx_cfo_hz) {
                         if (!out.empty()) out += ',';
                         out += rx + ":" + std::to_string(hz);
                     }
                     return out.empty() ? std::string("none") : out;
                 }()
              << " lobby_cfo_profile=" << [&] {
                     if (options.lobby_cfo_profile.empty()) return std::string("none");
                     std::string out;
                     for (const auto& point : options.lobby_cfo_profile) {
                         if (!out.empty()) out += ',';
                         out += std::to_string(point.t_s) + ":" + std::to_string(point.hz);
                     }
                     for (const auto& [rx, scale] : options.lobby_rx_cfo_profile_scale) {
                         out += " rx:" + rx + "x" + std::to_string(scale);
                     }
                     for (const auto& [id, scale] : options.lobby_dial_profile_scale) {
                         out += " dial:" + id + "x" + std::to_string(scale);
                     }
                     return out;
                 }()
              << " lobby_rx_clock_ppm=" << [&] {
                     std::string out;
                     for (const auto& [rx, ppm] : options.lobby_rx_clock_ppm) {
                         if (!out.empty()) out += ',';
                         out += rx + ":" + std::to_string(ppm);
                     }
                     return out.empty() ? std::string("none") : out;
                 }()
              << " lobby_rx_filter=" << [&] {
                     if (!(options.lobby_rx_filter_high_hz > options.lobby_rx_filter_low_hz)) {
                         return std::string("none");
                     }
                     return std::to_string(static_cast<int>(options.lobby_rx_filter_low_hz)) + "-" +
                            std::to_string(static_cast<int>(options.lobby_rx_filter_high_hz));
                 }()
              << " lobby_rx_gain_db=" << options.lobby_rx_gain_db
              << " lobby_radios=" << (options.lobby_half_duplex ? "half-duplex" : "full-duplex")
              << " lobby_tr_recovery_ms=" << options.lobby_tr_recovery_ms
              << " lobby_vox_attack_ms=" << options.lobby_vox_attack_ms
              << " lobby_vox_hang_ms=" << options.lobby_vox_hang_ms
              << " lobby_snr_profile=" << [&] {
                     std::string out;
                     for (const auto& point : options.lobby_snr_profile) {
                         if (!out.empty()) out += ',';
                         char item[48];
                         std::snprintf(item, sizeof(item), "%g:%g", point.t_s,
                                       static_cast<double>(point.snr_db));
                         out += item;
                     }
                     return out.empty() ? std::string("none") : out;
                 }()
              << " lobby_tx_pa=" << [&] {
                     if (!options.lobby_tx_pa.enabled) return std::string("none");
                     const auto& t = options.lobby_tx_pa;
                     return "pep:" + std::to_string(t.pep) + ",drive_db:" + std::to_string(t.drive_db) +
                            ",p:" + std::to_string(t.rapp_p) + ",sat_db:" + std::to_string(t.sat_db) +
                            ",attack_ms:" + std::to_string(t.attack_ms) +
                            ",release_ms:" + std::to_string(t.release_ms);
                 }()
              << " lobby_seed=" << options.lobby_seed
              << " lobby_station_cap=" << options.lobby_station_cap
              << " captures_root=" << options.captures_root.string()
              << "\n" << std::flush;

    g_stop_signal = 0;
    std::signal(SIGINT, handleStopSignal);
    std::signal(SIGTERM, handleStopSignal);
    while (g_stop_signal == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    const int signal = g_stop_signal;
    std::cerr << "ota_simulator serve: draining after signal " << signal << "\n";
    control.beginDraining();
    const auto deadline = std::chrono::system_clock::now() +
                          std::chrono::seconds(options.shutdown_deadline_seconds);
    server->Shutdown(deadline);
    server->Wait();
    control.shutdown();
    std::cerr << "ota_simulator serve: stopped cleanly\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        usage();
        return 2;
    }

    try {
        const std::string command = argv[1];
        if (command == "gen") {
            return runGen(argc, argv);
        }
        if (command == "serve") {
            return runServe(argc, argv);
        }
        usage();
        return 2;
    } catch (const std::exception& e) {
        std::cerr << "ota_simulator: " << e.what() << "\n";
        return 1;
    }
}
