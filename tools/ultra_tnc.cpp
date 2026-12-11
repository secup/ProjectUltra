#include "gui/audio_engine.hpp"
#include "diagnostics/diagnostics_recorder.hpp"
#include "gui/modem/callbook.hpp"
#include "gui/modem/modem_engine.hpp"
#include "gui/modem/modem_protocol_binding.hpp"
#include "gui/modem/monitor_files.hpp"
#include "gui/modem/monitor_runner.hpp"
#include "gui/modem/monitor_utc.hpp"
#include "gui/modem/station_core.hpp"
#include "otasim_client/ota_audio_backend.hpp"
#include "otasim_client/ota_rx_pump.hpp"
#include "ptt/ptt_driver_factory.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/off_air_file.hpp"
#include "protocol/protocol_engine.hpp"
#include "tnc/input_quiesce_gate.hpp"
#include "tnc/tnc_bridge.hpp"
#include "tnc/tnc_console.hpp"
#include "tnc/tnc_monitor.hpp"
#include "tnc/tnc_server.hpp"
#include "tnc/tnc_station.hpp"
#include "ultra/build_info.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/env_registry.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include "ultra_tnc_config.hpp"
#include "diagnostics/redaction.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <system_error>
#include <csignal>
#include <cerrno>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cctype>
#include <cstring>
#include <deque>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#include <io.h>
#define ULTRA_ISATTY(fd) _isatty(fd)
#define ULTRA_FILENO(f) _fileno(f)
#else
#include <unistd.h>
#define ULTRA_ISATTY(fd) isatty(fd)
#define ULTRA_FILENO(f) fileno(f)
#endif

namespace {

using ultra::Bytes;
using ultra::CodeRate;
using ultra::ModemConfig;
using ultra::Modulation;
using ultra::gui::ModemEngine;
using ultra::gui::ModemProtocolFrontendHooks;
using ultra::otasim_client::OtaAudioBackend;
using ultra::otasim_client::OtaAudioBackendConfig;
using ultra::otasim_client::OtaAudioConnectionState;
using ultra::protocol::ConnectionState;
using ultra::protocol::WaveformMode;
namespace v2 = ultra::protocol::v2;

#ifndef ULTRA_TNC_TESTING
std::atomic<bool> g_stop_requested{false};
std::atomic<bool> g_report_requested{false};

void handleSignal(int) {
    g_stop_requested.store(true, std::memory_order_release);
}

void handleReportSignal(int) {
    g_report_requested.store(true, std::memory_order_release);
}

void printBuildProvenance(std::ostream& out) {
    out << "ProjectUltra " << ultra::kBuildVersion
        << " commit=" << ultra::kBuildGitCommit
        << " dirty=" << (ultra::kBuildDirty ? "true" : "false")
        << " tag=" << (ultra::kBuildReleaseTag[0] ? ultra::kBuildReleaseTag : "none")
        << " built=" << ultra::kBuildTimeUtc
        << " os=" << ultra::kBuildOS << "\n";
}
#endif

// Config + CLI/config parsing live in ultra_tnc_config.cpp so the
// pure parsing logic can be exercised by unit tests without pulling
// in audio, PTT, or the protocol engine.
using OFDMConfigPreset = ultra::tnc::config::OFDMConfigPreset;
using Config = ultra::tnc::config::Config;
using ultra::tnc::config::isNoneDevice;
using ultra::tnc::config::lower;

#ifndef ULTRA_TNC_TESTING
ultra::ptt::PttConfig makePttConfig(const Config& cfg) {
    ultra::ptt::PttConfig ptt;
    if (cfg.ptt_hamlib) {
        ptt.mode = ultra::ptt::PttMode::HamlibBuiltin;
        ptt.hamlib_model_id = cfg.ptt_hamlib_model;
        ptt.hamlib_rig_port = cfg.ptt_hamlib_port;
        ptt.hamlib_baud = cfg.ptt_hamlib_baud;
        const std::string m = lower(cfg.ptt_hamlib_ptt);
        if (m == "vox") {
            ptt.hamlib_ptt_method = ultra::ptt::HamlibPttMethod::Vox;
        } else if (m == "dtr") {
            ptt.hamlib_ptt_method = ultra::ptt::HamlibPttMethod::DTR;
        } else if (m == "rts") {
            ptt.hamlib_ptt_method = ultra::ptt::HamlibPttMethod::RTS;
        } else {
            ptt.hamlib_ptt_method = ultra::ptt::HamlibPttMethod::Cat;
        }
    } else if (cfg.ptt_cat) {
        ptt.mode = ultra::ptt::PttMode::Cat;
        ptt.cat_host = cfg.ptt_cat_host;
        ptt.cat_port = cfg.ptt_cat_port;
    } else if (!cfg.ptt_serial_port.empty()) {
        ptt.mode = ultra::ptt::PttMode::Serial;
        ptt.serial_port = cfg.ptt_serial_port;
        ptt.serial_baud = cfg.ptt_serial_baud;
        ptt.serial_line = (lower(cfg.ptt_serial_line) == "dtr")
                              ? ultra::ptt::SerialLine::DTR
                              : ultra::ptt::SerialLine::RTS;
        ptt.serial_inactive_high = cfg.ptt_inactive_high;
    }
    return ptt;
}
#endif


#ifndef ULTRA_TNC_TESTING
struct LogFileCloser {
    void operator()(std::FILE* file) const {
        if (file) std::fclose(file);
    }
};

using LogFileHandle = std::unique_ptr<std::FILE, LogFileCloser>;

bool configureLogging(const Config& cfg, LogFileHandle& log_file) {
    ultra::setOperatorLogProfile();
    // Console app: when no --log-file is set, logs go to the cmd window (Windows would
    // otherwise drop them — its log() has no implicit stderr fallback, unlike the POSIX build).
    ultra::setLogConsoleFallback(true);
    ultra::setLogLevel(cfg.log_level);

    if (cfg.log_level_set && cfg.log_level >= ultra::LogLevel::DEBUG &&
        !cfg.log_categories_set) {
        ultra::setDeveloperLogProfile();
    }

    if (cfg.log_categories_set && !ultra::setLogCategories(cfg.log_categories)) {
        std::cerr << "Invalid --log-category list: " << cfg.log_categories << "\n";
        return false;
    }

    if (!cfg.log_file.empty()) {
        errno = 0;
        log_file.reset(std::fopen(cfg.log_file.c_str(), "a"));
        if (!log_file) {
            std::cerr << "Failed to open --log-file '" << cfg.log_file << "'";
            if (errno != 0) {
                std::cerr << ": " << std::strerror(errno);
            }
            std::cerr << "\nNext step: choose a writable path or fix directory permissions.\n";
            return false;
        }
        ultra::setLogFile(log_file.get());
    }
    return true;
}

// ultra_tnc --console: the operator's terminal as a second command host (src/tnc/tnc_console.hpp
// translates and formats; TNCServer runs the lines in the same session a TCP host talks to).
// Threads: a detached stdin reader fills `input_` (shared_ptr: it may outlive this object, blocked
// in a read at exit); the main loop applies typed lines (pump); the server's reactor thread calls
// the observers, which print. `out_mutex_` guards stdout and the console's state.
class ConsoleTerminal {
public:
    explicit ConsoleTerminal(std::string mycall) : mycall_(std::move(mycall)) {
        for (auto& c : mycall_) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }

    void attach(ultra::tnc::TNCServer& server) {
        server.setLineObserver([this](std::string_view line) { onTncLine(line); });
        server.setHostObserver([this](bool attached) { return onHostChange(attached); });
    }

    // After server.start(): the console's settings, then the reader.
    void start(ultra::tnc::TNCServer& server, const std::string& log_path) {
        {
            std::lock_guard<std::mutex> lk(out_mutex_);
            std::cout << "\nultra_tnc console - callsign " << mycall_
                      << ", listening for calls.\n"
                      << "Type a message and press Enter; /help for commands, /quit to leave.\n";
            if (mycall_ == "NOCALL") {
                std::cout << "Set your callsign first: /mycall CALLSIGN (or start with --callsign).\n";
            }
            if (!log_path.empty()) std::cout << "Log: " << log_path << "\n";
            std::cout << std::endl;
        }
        for (const auto& line : settingsLines()) server.postHostLine(line);
        auto input = input_;
        const bool tty = ULTRA_ISATTY(ULTRA_FILENO(stdin)) != 0;
        std::thread([input, tty] {
            std::string line;
            while (std::getline(std::cin, line)) {
                std::lock_guard<std::mutex> lk(input->mutex);
                input->lines.push_back(line);
            }
            // Ctrl-D at a terminal quits; the end of piped input only ends the input.
            std::lock_guard<std::mutex> lk(input->mutex);
            input->eof_quits = tty;
            input->eof = true;
        }).detach();
    }

    // Main loop, every tick: run what was typed. False = leave the program.
    bool pump(ultra::tnc::TNCServer& server) {
        std::deque<std::string> lines;
        bool eof_quit = false;
        {
            std::lock_guard<std::mutex> lk(input_->mutex);
            lines.swap(input_->lines);
            eof_quit = input_->eof && input_->eof_quits;
        }
        for (const auto& typed : lines) {
            std::string mycall;
            {
                std::lock_guard<std::mutex> lk(out_mutex_);
                mycall = mycall_;
            }
            const auto action = ultra::tnc::console::translate(typed, mycall);
            using Kind = ultra::tnc::console::Action::Kind;
            switch (action.kind) {
            case Kind::None:
                break;
            case Kind::Help:
                print(ultra::tnc::console::helpText());
                break;
            case Kind::Error:
                print("  " + action.text);
                break;
            case Kind::Quit:
                eof_quit = true;
                break;
            case Kind::Commands:
                for (const auto& cmd : action.commands) {
                    noteOwnCommand(cmd);
                    server.postHostLine(cmd);
                }
                break;
            }
        }
        if (eof_quit && !quitting_) {
            quitting_ = true;
            quit_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(30);
            bool connected = false;
            {
                std::lock_guard<std::mutex> lk(out_mutex_);
                connected = connected_;
            }
            if (connected) {
                print("*** Disconnecting before leaving (Ctrl-C to leave now)");
                server.postHostLine("DISCONNECT");
            }
        }
        if (quitting_) {
            std::lock_guard<std::mutex> lk(out_mutex_);
            return connected_ && std::chrono::steady_clock::now() < quit_deadline_;
        }
        return true;
    }

private:
    struct Input {
        std::mutex mutex;
        std::deque<std::string> lines;
        bool eof = false;
        bool eof_quits = false;
    };

    // The terminal: every line can carry text off the air (a message, a callsign, a file name), so
    // it goes out escaped - an ESC sequence or a bidi override in it never reaches the terminal
    // (INV-OFFAIR-001); line breaks kept.
    void print(const std::string& text) {
        std::lock_guard<std::mutex> lk(out_mutex_);
        std::cout << ultra::displaySafeText(text);
        if (text.empty() || text.back() != '\n') std::cout << '\n';
        std::cout.flush();
    }

    // What the console set itself, re-applied when a TCP host leaves (its session is fresh).
    std::vector<std::string> settingsLines() {
        std::lock_guard<std::mutex> lk(out_mutex_);
        std::vector<std::string> lines{"MYCALL " + mycall_, "LISTEN " + listen_};
        if (monitor_) lines.push_back("MONITOR ON");  // after LISTEN: a monitor refuses LISTEN ON
        if (!monitor_save_.empty()) lines.push_back("MONITOR SAVE " + monitor_save_);
        return lines;
    }

    void noteOwnCommand(const std::string& cmd) {
        std::lock_guard<std::mutex> lk(out_mutex_);
        if (cmd.rfind("MYCALL ", 0) == 0) mycall_ = cmd.substr(7);
        if (cmd == "LISTEN ON" || cmd == "LISTEN OFF" || cmd == "LISTEN ASK") listen_ = cmd.substr(7);
        if (cmd == "MONITOR ON" || cmd == "MONITOR OFF") monitor_ = cmd == "MONITOR ON";
        if (cmd.rfind("MONITOR SAVE ", 0) == 0) {
            monitor_save_ = cmd.substr(13) == "OFF" ? std::string() : cmd.substr(13);
        }
    }

    void onTncLine(std::string_view line) {
        std::string mycall;
        {
            std::lock_guard<std::mutex> lk(out_mutex_);
            std::string_view l = line;
            while (!l.empty() && (l.back() == '\r' || l.back() == '\n')) l.remove_suffix(1);
            if (l.rfind("CONNECTED ", 0) == 0) connected_ = true;
            if (l == "DISCONNECTED") connected_ = false;
            mycall = mycall_;
        }
        if (auto text = ultra::tnc::console::format(line, mycall)) print(*text);
    }

    std::vector<std::string> onHostChange(bool attached) {
        if (attached) {
            print("*** A host program connected to the command port; it runs the TNC now");
            return {};
        }
        print("*** The host program left; the console runs the TNC again");
        return settingsLines();
    }

    std::shared_ptr<Input> input_ = std::make_shared<Input>();
    std::mutex out_mutex_;
    std::string mycall_;
    std::string listen_ = "ON";  // the console's LISTEN mode: ON, OFF or ASK
    bool monitor_ = false;       // the console's MONITOR ON
    std::string monitor_save_;   // the console's MONITOR SAVE directory ("" = off)
    bool connected_ = false;
    bool quitting_ = false;
    std::chrono::steady_clock::time_point quit_deadline_{};
};
#endif

// The station itself: src/tnc/tnc_station.hpp (moved 2026-12-10, L9 slice 6).
using ultra::tnc::station::UltraTNCStation;
using ultra::tnc::station::audioDeviceLabel;
using ultra::tnc::station::simPeakLimitedTx;

} // namespace

#ifndef ULTRA_TNC_TESTING
int main(int argc, char** argv) {
    Config cfg;
    if (!ultra::tnc::config::parseArgs(argc, argv, cfg)) {
        ultra::tnc::config::printUsage(std::cerr);
        return 1;
    }

    // The console owns the terminal: logs go to a file (the operator's own --log-file, else one
    // per callsign in the temp directory, printed at start).
    if (cfg.console && cfg.log_file.empty() && !cfg.help && !cfg.version && !cfg.list_audio) {
        std::error_code ec;
        cfg.log_file = (std::filesystem::temp_directory_path(ec) /
                        ("ultra_tnc_" + cfg.callsign + ".log")).string();
    }
    LogFileHandle log_file(nullptr);
    if (!configureLogging(cfg, log_file)) {
        return 1;
    }
    std::cerr << ultra::env::unknownEnvironmentReport();
    if (!cfg.help && !cfg.version && !cfg.list_audio) {
        for (const auto& line : ultra::tnc::config::inertOptionWarnings(cfg, simPeakLimitedTx())) {
            std::cerr << line << "\n";
            if (!cfg.log_file.empty()) LOG_WARN("TNC", "%s", line.c_str());  // else stderr has it
        }
    }

    if (cfg.help) {
        ultra::tnc::config::printUsage(std::cout);
        return 0;
    }

    if (cfg.version) {
        printBuildProvenance(std::cout);
        return 0;
    }

    if (cfg.list_audio) {
        ultra::gui::AudioEngine probe;
        if (!probe.initialize()) {
            std::cerr << "Failed to initialize SDL audio for device listing\n"
                      << "Next step: confirm OS audio permissions and that no other "
                         "process has exclusive control of the sound device.\n";
            return 1;
        }
        std::cout << "\n  Output devices:\n";
        for (const auto& d : probe.getOutputDevices()) std::cout << "    " << d << "\n";
        std::cout << "\n  Input devices:\n";
        for (const auto& d : probe.getInputDevices()) std::cout << "    " << d << "\n";
        std::cout << "\nUse a device's exact name in --audio-output / --audio-input\n"
                  << "or the equivalent config-file keys (audio_output / audio_input).\n";
        probe.shutdown();
        return 0;
    }

    ultra::diagnostics::SessionMeta diag_meta;
    diag_meta.app_name = "ultra_tnc";
    diag_meta.station_role = "tnc";
    diag_meta.callsign = cfg.callsign;
    diag_meta.config_json =
        std::string("{\"app\":\"ultra_tnc\",\"callsign\":\"") +
        ultra::diagnostics::jsonEscape(cfg.callsign) +
        "\",\"bind_address\":\"" + ultra::diagnostics::jsonEscape(cfg.bind_address) +
        "\",\"port\":" + std::to_string(cfg.port) +
        ",\"tx_drive\":" + std::to_string(cfg.tx_drive) +
        ",\"papr_reduction\":" + std::string(cfg.papr_reduction ? "true" : "false") +
        ",\"audio_input\":\"" + ultra::diagnostics::jsonEscape(audioDeviceLabel(cfg.audio_input)) +
        "\",\"audio_output\":\"" + ultra::diagnostics::jsonEscape(audioDeviceLabel(cfg.audio_output)) +
        "\"}";
    auto& diagnostics = ultra::diagnostics::DiagnosticsRecorder::instance();
    diagnostics.start(std::move(diag_meta));
    if (cfg.accept_audio_consent && !diagnostics.hasAudioConsent()) {
        if (diagnostics.grantAudioConsent()) {
            LOG_INFO("OPERATOR",
                     "RX-audio capture consent granted via --accept-audio-consent. "
                     "Marker: %s",
                     diagnostics.consentPath().string().c_str());
        } else {
            LOG_ERROR("OPERATOR",
                      "Failed to write consent marker at %s",
                      diagnostics.consentPath().string().c_str());
        }
    }
    if (auto tombstone = diagnostics.pendingTombstone()) {
        LOG_WARN("OPERATOR",
                 "Previous-session crash tombstone detected: signal=%s session=%s. "
                 "Run ultra_report --create to package a local crash report.",
                 tombstone->signal_name.c_str(), tombstone->session_id.c_str());
    }

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);
#ifndef _WIN32
    std::signal(SIGUSR1, handleReportSignal);
#endif

    ultra::gui::AudioEngine audio;
    ultra::protocol::ProtocolEngine engine;
    ultra::tnc::TNCBridge bridge(engine, audio);
    UltraTNCStation station(cfg, engine, audio, bridge);
    bridge.setMonitorHandler([&station](bool on) { return station.setMonitor(on); });
    bridge.setMonitorSaveHandler(
        [&station](const std::string& dir) { return station.setMonitorSaveDirectory(dir); });

    bridge.setMyCall({cfg.callsign});
    bridge.setBandwidth(2300);

    LOG_INFO("OPERATOR", "ultra_tnc starting: callsign=%s cmd=%s:%u data=%u log=%s",
             cfg.callsign.c_str(), cfg.bind_address.c_str(),
             static_cast<unsigned>(cfg.port), static_cast<unsigned>(cfg.port + 1),
             ultra::logLevelName(cfg.log_level));
    LOG_INFO("AUDIO",
             "TX drive (tx_drive=%.3f) now controls per-burst peak target, "
             "not post-mix attenuation. Previous tx_drive = 0.8 behavior is "
             "replaced by per-burst peak normalization to tx_drive's value.",
             cfg.tx_drive);
    LOG_INFO("OPERATOR", "Build: version=%s commit=%s dirty=%s tag=%s built=%s os=%s",
             ultra::kBuildVersion, ultra::kBuildGitCommit,
             ultra::kBuildDirty ? "true" : "false",
             ultra::kBuildReleaseTag[0] ? ultra::kBuildReleaseTag : "none",
             ultra::kBuildTimeUtc, ultra::kBuildOS);

    const ultra::ptt::PttConfig ptt_config = makePttConfig(cfg);
    std::unique_ptr<ultra::ptt::IPttDriver> ptt_driver =
        ultra::ptt::createPttDriver(ptt_config);
    if (ptt_config.mode != ultra::ptt::PttMode::None) {
        if (!ptt_driver->open()) {
            std::cerr << "Failed to open PTT driver: " << ptt_driver->lastError() << "\n"
                      << "Next step: verify the PTT settings, or disable PTT to use "
                         "VOX/external PTT.\n";
            return 1;
        }
        bridge.setPttChangedCallback([driver = ptt_driver.get()](bool on) {
            if (!driver->setKey(on ? ultra::ptt::PttKey::On : ultra::ptt::PttKey::Off)) {
                const std::string error = driver->lastError();
                LOG_ERROR("OPERATOR", "PTT transition failed: %s", error.c_str());
                std::cerr << "[ptt] transition failed: " << error << "\n";
            }
        });
    }

    if (ptt_config.mode == ultra::ptt::PttMode::Serial) {
        std::cout << "Hardware PTT enabled on " << cfg.ptt_serial_port
                  << " @ " << cfg.ptt_serial_baud << " baud, line="
                  << cfg.ptt_serial_line
                  << (cfg.ptt_inactive_high ? " (inverted)" : "") << "\n";
        LOG_INFO("OPERATOR", "PTT: serial %s @ %d baud line=%s%s",
                 cfg.ptt_serial_port.c_str(), cfg.ptt_serial_baud,
                 cfg.ptt_serial_line.c_str(),
                 cfg.ptt_inactive_high ? " inverted" : "");
    } else if (ptt_config.mode == ultra::ptt::PttMode::Cat) {
        std::cout << "Hardware PTT enabled via Hamlib rigctld "
                  << cfg.ptt_cat_host << ":" << cfg.ptt_cat_port << "\n";
        LOG_INFO("OPERATOR", "PTT: CAT rigctld %s:%u",
                 cfg.ptt_cat_host.c_str(), static_cast<unsigned>(cfg.ptt_cat_port));
    } else if (ptt_config.mode == ultra::ptt::PttMode::HamlibBuiltin) {
        std::cout << "Hardware PTT enabled via Hamlib (built-in) model="
                  << cfg.ptt_hamlib_model
                  << (cfg.ptt_hamlib_port.empty() ? ""
                                                  : (" port=" + cfg.ptt_hamlib_port))
                  << " baud=" << cfg.ptt_hamlib_baud
                  << " ptt=" << cfg.ptt_hamlib_ptt << "\n";
        LOG_INFO("OPERATOR",
                 "PTT: Hamlib built-in model=%d port=%s baud=%d ptt=%s",
                 cfg.ptt_hamlib_model,
                 cfg.ptt_hamlib_port.c_str(),
                 cfg.ptt_hamlib_baud,
                 cfg.ptt_hamlib_ptt.c_str());
    } else {
        LOG_INFO("OPERATOR", "PTT: disabled; use VOX or external PTT");
    }

    ultra::tnc::TNCServerConfig server_cfg;
    server_cfg.cmd_port = cfg.port;
    server_cfg.data_port = static_cast<uint16_t>(cfg.port + 1);
    server_cfg.bind_address = cfg.bind_address;
    ultra::tnc::TNCServer server(bridge, server_cfg);

    bridge.attachServer(&server);
    std::unique_ptr<ConsoleTerminal> console;
    if (cfg.console) {
        console = std::make_unique<ConsoleTerminal>(cfg.callsign);
        console->attach(server);
    }

    if (!station.start()) {
        return 1;
    }

    bridge.start();

    if (!server.start()) {
        std::cerr << "TNC server bind failed on " << cfg.bind_address << ":" << cfg.port << "\n";
        bridge.stop();
        station.stop();
        return 1;
    }

    std::cout << "ultra_tnc listening on " << cfg.bind_address << ":" << server.getCmdPort()
              << " (data " << server.getDataPort() << ")\n";
    LOG_INFO("OPERATOR", "Listening: cmd=%s:%u data=%u",
             cfg.bind_address.c_str(), static_cast<unsigned>(server.getCmdPort()),
             static_cast<unsigned>(server.getDataPort()));
    if (console) {
        console->start(server, cfg.log_file);
    }

    auto last_tick = std::chrono::steady_clock::now();
    while (!g_stop_requested.load(std::memory_order_acquire)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        const auto now = std::chrono::steady_clock::now();
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_tick).count();
        last_tick = now;
        // Wall time, for the bridge's output-device stall watchdog alone (a stuck sound card is a
        // wall-clock fact); the protocol runs on the station clock (StationCore::tick).
        const uint32_t elapsed_ms = static_cast<uint32_t>(std::clamp<int64_t>(elapsed, 1, 1000));
        station.tick(elapsed_ms);
        if (console && !console->pump(server)) {
            break;
        }
        if (g_report_requested.exchange(false, std::memory_order_acq_rel)) {
            ultra::diagnostics::ReportOptions options;
            options.note = "SIGUSR1 manual TNC snapshot";
            auto report = diagnostics.freeze(ultra::diagnostics::FreezeReason::Signal, options);
            if (report.ok) {
                LOG_INFO("OPERATOR", "Diagnostics report created: %s",
                         report.path.string().c_str());
            } else {
                LOG_ERROR("OPERATOR", "Diagnostics report failed: %s", report.error.c_str());
            }
        }
    }

    server.stop();
    bridge.stop();
    ptt_driver->close();
    station.stop();
    diagnostics.stop();
    return 0;
}
#endif
