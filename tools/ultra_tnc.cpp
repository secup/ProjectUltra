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
#include "ultra/build_info.hpp"
#include "ultra/display_safe.hpp"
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

std::string audioDeviceLabel(const std::string& device) {
    return (device.empty() || lower(device) == "default") ? "Default" : device;
}

void printTncAudioDeviceHint() {
    std::cerr << "Next step: run: ultra_tnc --list-audio-devices\n"
              << "Then copy the exact device name into --audio-output/--audio-input "
                 "or ultra_tnc.conf.\n";
}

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

class UltraTNCStation {
public:
    UltraTNCStation(const Config& cfg,
                    ultra::protocol::ProtocolEngine& engine,
                    ultra::gui::AudioEngine& audio,
                    ultra::tnc::TNCBridge& bridge)
        : cfg_(cfg),
          engine_(engine),
          audio_(audio),
          bridge_(bridge) {
        openCallbook();
        configureModem();
        setupCallbacks();
    }

    ~UltraTNCStation() {
        stop();
        // The monitor learns into the callbook on its own thread: stopped first, then the last write.
        if (monitor_) monitor_->requestStop();
        monitor_.reset();
        retiring_monitor_.reset();
        callbook_writer_.flush();
    }

    bool start() {
        if (running_.load()) {
            return true;
        }

        const bool use_output = !isNoneDevice(cfg_.audio_output);
        const bool use_input = !isNoneDevice(cfg_.audio_input);

        if (cfg_.sim_audio) {
            OtaAudioBackendConfig ota_config;
            ota_config.grpc_target = cfg_.ota_host;
            ota_config.udp_target = cfg_.ota_udp_host;
            ota_config.token = cfg_.token;
            ota_config.station_id = cfg_.station_id;
            ota_config.session_id = cfg_.session_id.empty() ? "lobby" : cfg_.session_id;

            ota_audio_ = std::make_unique<OtaAudioBackend>();
            std::string error;
            if (!ota_audio_->start(std::move(ota_config), &error)) {
                std::cerr << "OTASim audio start failed: " << error << "\n";
                ota_audio_.reset();
                return false;
            }
            input_enabled_ = true;
            output_enabled_ = true;
            running_.store(true);
            reportOtaStatus(true);
            return true;
        }

        if (use_output || use_input) {
            if (!audio_.initialize()) {
                std::cerr << "AudioEngine init failed\n";
                return false;
            }
        }

        if (use_output) {
            if (!audio_.openOutput(cfg_.audio_output)) {
                std::cerr << "Failed to open audio output device '"
                          << audioDeviceLabel(cfg_.audio_output) << "'\n";
                printTncAudioDeviceHint();
                return false;
            }
            audio_.startPlayback();
            output_enabled_ = true;
        } else {
            LOG_INFO("AUDIO", "Audio output disabled");
        }

        if (use_input) {
            audio_.setInputCaptureMode(ultra::gui::AudioEngine::InputCaptureMode::Queue);
            if (!audio_.openInput(cfg_.audio_input)) {
                std::cerr << "Failed to open audio input device '"
                          << audioDeviceLabel(cfg_.audio_input) << "'\n";
                printTncAudioDeviceHint();
                return false;
            }
            audio_.startCapture();
            input_enabled_ = true;
        } else {
            LOG_INFO("AUDIO", "Audio input disabled");
        }

        running_.store(true);
        return true;
    }

    void stop() {
        if (!running_.exchange(false)) {
            return;
        }

        // ModemEngine owns + joins its decode thread in its destructor, so until then a frame it
        // decodes can still key (a burst or tone ACK through queueTx). The gate waits out a
        // transmission in progress and turns every later one away (running_ is false) before the
        // audio it would use is closed (BUG-TNC-SHUTDOWN-ORDER).
        std::lock_guard<std::mutex> gate(tx_gate_mutex_);

        if (cfg_.sim_audio) {
            if (ota_audio_) {
                ota_audio_->close();
                ota_audio_.reset();
            }
            input_enabled_ = false;
            output_enabled_ = false;
            return;
        }

        if (input_enabled_) {
            audio_.stopCapture();
            audio_.closeInput();
            input_enabled_ = false;
        }
        if (output_enabled_) {
            audio_.stopPlayback();
            audio_.closeOutput();
            output_enabled_ = false;
        }
        audio_.shutdown();
    }

    void tick(uint32_t elapsed_ms) {
        engine_.tick(elapsed_ms);
        updateMonitor();
        // Callsigns learned since the last write: written on the writer's own thread (this loop
        // feeds the receiver and never waits on a disk).
        callbook_writer_.saveIfDirty();

        if (cfg_.sim_audio) {
            reportOtaStatus(false);
            if (input_enabled_ && ota_audio_) {
                std::lock_guard<std::mutex> lock(input_audio_mutex_);
                // Shared OTASim RX drain — the SAME code the GUI's App::pollOtaRx uses
                // (ultra::otasim_client::drainOtaRx): drain only real samples, never
                // fabricate filler. Rationale + the regression it prevents are documented
                // in ota_rx_pump.hpp; sharing the loop makes it structurally impossible for
                // the two frontends' feed discipline to drift. SyncController owns cold/warm.
                if (admitFeedLocked()) {
                    ultra::otasim_client::drainOtaRx(
                        *ota_audio_,
                        [this](const std::vector<float>& samples) { feedReceiver(samples); });
                }
            }
        } else if (input_enabled_) {
            std::lock_guard<std::mutex> lock(input_audio_mutex_);
            auto samples = admitFeedLocked() ? audio_.getRxSamples(4096) : std::vector<float>{};
            if (!samples.empty()) {
                if (receiveBlankedWhileKeyed()) {
                    // Half-duplex: a keyed station hears nothing (a rig mutes its receiver; on a
                    // one-simulator bench or a VOX loop the input carries our own signal at the
                    // peer's level, and the decoder answered its own PONG forever, GitHub #38).
                    // Digital silence, not a gap: the sound card keeps sampling, so the decoder's
                    // sample timeline stays continuous.
                    std::fill(samples.begin(), samples.end(), 0.0f);
                }
                feedReceiver(samples);
            }
        }

        drainMonitor();
        bridge_.tick(elapsed_ms);
        // StationCore: listen-before-ACK for a deferred tone ACK, the responder's PING re-arm.
        station_.tick();
    }

    // Receive is blanked from the moment our own audio is queued until the PTT tail has run out
    // (TNCBridge::kPttTailMs: the output path is still playing), plus the receiver's T/R recovery
    // (20 ms, the figure OTASim's half-duplex model uses) and the capture path's buffering (one
    // device buffer): samples recorded while keyed can be read up to that much later.
    bool receiveBlankedWhileKeyed() {
        const auto now = std::chrono::steady_clock::now();
        const bool queue_busy = !audio_.isTxQueueEmpty();
        std::chrono::steady_clock::time_point last_tx;
        {
            std::lock_guard<std::mutex> lock(tx_state_mutex_);
            if (queue_busy) {
                last_tx_audio_ = now;
                tx_audio_seen_ = true;
            }
            if (!tx_audio_seen_) return false;
            last_tx = last_tx_audio_;
        }
        const double capture_ms = 1000.0 * static_cast<double>(audio_.getBufferSize()) / kSampleRate;
        const auto hold = std::chrono::milliseconds(
            ultra::tnc::TNCBridge::kPttTailMs + kRxRecoveryMs + static_cast<int>(std::ceil(capture_ms)));
        return now - last_tx < hold;
    }


    // MONITOR ON|OFF (TNC extension), from TNCBridge's monitor handler on the TNC server's thread:
    // the TX path refuses from now on; tick() starts or stops the monitor and moves the audio.
    bool setMonitor(bool on) {
        monitor_requested_.store(on, std::memory_order_release);
        return true;
    }

    // MONITOR SAVE <dir>|OFF (TNC extension), from the TNC server's thread: tick() writes each
    // intercepted file whose CRC matches there (on MonitorFileSaver's thread, never tick's).
    bool setMonitorSaveDirectory(const std::string& dir) {
        std::lock_guard<std::mutex> lock(monitor_save_mutex_);
        monitor_save_dir_ = dir;
        return true;
    }

private:
    static constexpr int kSampleRate = 48000;

    // The receive audio goes to the monitor while it runs, else to the station's own receiver.
    void feedReceiver(const std::vector<float>& samples) {
        if (monitor_) {
            monitor_->pushAudio(samples);
        } else {
            modem_.feedAudio(samples);
        }
    }

    // Main thread (tick): the monitor follows MONITOR ON/OFF. Its thread is never joined here: OFF
    // asks it to stop and a later tick releases it once it has (the loop never waits on it).
    void updateMonitor() {
        const bool want = monitor_requested_.load(std::memory_order_acquire);
        if (want && !monitor_) {
            ultra::gui::MonitorRunner::Options monitor_options;
            monitor_options.callbook = callbook_;
            monitor_ = std::make_unique<ultra::gui::MonitorRunner>(monitor_options);
            monitor_lost_events_ = 0;
            monitor_lost_samples_ = 0;
            LOG_INFO("OPERATOR", "Monitor on: decoding every station heard; this station answers "
                                 "nothing and never transmits");
        } else if (!want && monitor_) {
            monitor_->requestStop();
            retiring_monitor_ = std::move(monitor_);
            // The station's receiver missed everything meanwhile: it starts again on fresh audio.
            std::lock_guard<std::mutex> lock(input_audio_mutex_);
            modem_.clearRxBuffer();
            LOG_INFO("OPERATOR", "Monitor off");
        }
        if (retiring_monitor_ && retiring_monitor_->finished()) {
            retiring_monitor_.reset();
        }
    }

    // The monitor's events as MONITOR lines for the host (TNCSession writes them while it has
    // MONITOR ON); drops it reports as MONITOR LOST when they grow.
    // A file whose CRC matched (MONITOR SAVE) goes to the saver's thread; its MONITOR SAVED / SAVEFAIL line
    // follows when it is written. The file's bytes never reach the data port.
    void drainMonitor() {
        for (const ultra::gui::InterceptedSave& r : monitor_saver_.poll()) {
            auto it = monitor_saving_.find(r.tag);
            if (it == monitor_saving_.end()) continue;
            bridge_.postMonitor(ultra::tnc::formatMonitorSaveLine(it->second, r));
            monitor_saving_.erase(it);
        }
        if (!monitor_) return;
        ultra::gui::MonitorEvent ev;
        while (monitor_->popEvent(ev)) {
            std::string line = ultra::tnc::formatMonitorLine(ev);
            if (!line.empty()) bridge_.postMonitor(std::move(line));
            if (ev.kind == ultra::gui::MonitorEvent::Kind::FileProgress &&
                ev.file_state == ultra::gui::MonitorEvent::FileState::Verified && ev.file_data) {
                std::string dir;
                {
                    std::lock_guard<std::mutex> lock(monitor_save_mutex_);
                    dir = monitor_save_dir_;
                }
                if (!dir.empty() && !monitor_save_budget_.take(ev.file_data->size(), steadyMs())) {
                    // Saved without the operator asking for each: kOffAirAutoSaveBytesPerHour.
                    ultra::gui::InterceptedSave refused;
                    refused.path = dir;
                    refused.error = "auto-save paused: " +
                                    std::to_string(monitor_save_budget_.cap() >> 20) +
                                    " MiB saved in the last hour";
                    bridge_.postMonitor(ultra::tnc::formatMonitorSaveLine(ev, refused));
                } else if (!dir.empty()) {
                    const uint64_t tag = ++monitor_save_tag_;
                    monitor_saver_.save(dir,
                                        ultra::gui::interceptedFileName(ev.utc_ms, ev.from, ev.to,
                                                                        ev.file_name),
                                        ev.file_data, tag);
                    ev.file_data.reset();
                    monitor_saving_.emplace(tag, ev);
                }
            }
            ev.file_data.reset();  // not kept: the saver holds what it writes
        }
        const uint64_t lost_events = monitor_->droppedEvents();
        const uint64_t lost_samples = monitor_->droppedSamples();
        if (lost_events != monitor_lost_events_ || lost_samples != monitor_lost_samples_) {
            monitor_lost_events_ = lost_events;
            monitor_lost_samples_ = lost_samples;
            bridge_.postMonitor(ultra::tnc::formatMonitorLostLine(ultra::gui::utcNowMs(), lost_events,
                                                                  lost_samples));
        }
    }

    const Config& cfg_;
    ultra::protocol::ProtocolEngine& engine_;
    ultra::gui::AudioEngine& audio_;
    ultra::tnc::TNCBridge& bridge_;

    // The shared modem integration layer (same class the GUI uses): ModemEngine owns the encoder,
    // the decoders and its decode thread; ultra_tnc feeds it audio.
    ModemEngine modem_;
    // The station's protocol <-> modem behaviour, the same StationCore the GUI runs
    // (gui/modem/station_core.hpp). Declared after modem_ (it holds a reference).
    ultra::gui::StationCore station_{modem_, engine_};
    // The session's waveform, for the host's BITRATE (written on the negotiation callback).
    WaveformMode negotiated_waveform_ = WaveformMode::MC_DPSK;

    std::atomic<bool> running_{false};
    std::mutex input_audio_mutex_;
    // The session-end quiesce (flipped under the protocol mutex, read by tick() before each feed).
    ultra::tnc::InputQuiesceGate input_gate_;
    // Under input_audio_mutex_: false when the session-end quiesce says skip this feed; drains first
    // when the quiesce has just ended.
    bool admitFeedLocked() {
        switch (input_gate_.beforeFeed()) {
            case ultra::tnc::InputQuiesceGate::Feed::Skip:
                return false;
            case ultra::tnc::InputQuiesceGate::Feed::DrainThenFeed:
                if (cfg_.sim_audio) {
                    drainOtaRxLocked();
                } else {
                    audio_.drainInput();
                    audio_.resumeInput();
                }
                return true;
            case ultra::tnc::InputQuiesceGate::Feed::Feed:
                return true;
        }
        return true;
    }
    // Half-duplex receive blanking (receiveBlankedWhileKeyed).
    static constexpr int kRxRecoveryMs = 20;
    // queueTx runs on whichever thread keys: the main loop's tick, a decode thread (a burst or tone
    // ACK keyed inside onRxData), the TNC server's reactor (a host CONNECT / DISCONNECT keys from
    // inside the command). This leaf lock (no other lock taken under it) orders the TX bookkeeping
    // below and the OTASim status fields between them and the main loop's readers
    // (BUG-TNC-TX-STATE-CROSS-THREAD).
    std::mutex tx_state_mutex_;
    std::chrono::steady_clock::time_point last_tx_audio_{};
    bool tx_audio_seen_ = false;
    // Our transmitter's key-down end (steady ms): the queued audio's length after what is still
    // playing, +100 ms tail (the GUI's keyedUntilAfterQueuing). StationCore's tx_active.
    std::atomic<int64_t> tx_keyed_until_ms_{0};
    bool input_enabled_ = false;
    // Read by StationCore's tx_active on a decode thread; written by start / stop on the main loop.
    std::atomic<bool> output_enabled_{false};
    // queueTx (any keying thread) against stop() closing the audio it uses. Taken under the
    // protocol mutex (a decode thread keying inside onRxData) and alone; takes only the leaf
    // tx_state_mutex_ under it (BUG-TNC-SHUTDOWN-ORDER).
    std::mutex tx_gate_mutex_;
    std::unique_ptr<OtaAudioBackend> ota_audio_;
    OtaAudioConnectionState last_ota_state_ = OtaAudioConnectionState::Disconnected;
    std::string last_ota_text_;
    bool ota_status_seen_ = false;
    // MONITOR ON (setMonitor): requested from the server thread; the monitor itself lives on the
    // main thread (tick), with the one that is stopping until its thread has ended.
    std::atomic<bool> monitor_requested_{false};
    // The callbook (callbook.hpp, INV-CALLBOOK-001): --callbook / the config's callbook=, else the
    // per-user config directory's callbook.txt; null with "none". Declared before the monitors
    // (they hold it) and written by its writer's thread.
    std::shared_ptr<ultra::gui::Callbook> callbook_;
    ultra::gui::CallbookWriter callbook_writer_;
    std::unique_ptr<ultra::gui::MonitorRunner> monitor_;
    std::unique_ptr<ultra::gui::MonitorRunner> retiring_monitor_;
    uint64_t monitor_lost_events_ = 0;
    uint64_t monitor_lost_samples_ = 0;
    // MONITOR SAVE: the directory (set on the server's thread), the files being written (tag ->
    // their FILE event, for the SAVED line), and the writer.
    std::mutex monitor_save_mutex_;
    std::string monitor_save_dir_;
    std::map<uint64_t, ultra::gui::MonitorEvent> monitor_saving_;
    uint64_t monitor_save_tag_ = 0;
    ultra::protocol::OffAirSaveBudget monitor_save_budget_;  // MONITOR SAVE writes, per hour
    ultra::gui::MonitorFileSaver monitor_saver_;

    void openCallbook() {
        const std::string path =
            cfg_.callbook.empty() ? ultra::gui::Callbook::defaultTncPath() : cfg_.callbook;
        if (path.empty() || path == "none") {
            LOG_INFO("OPERATOR", "Callbook off: no callsign is remembered");
            return;
        }
        callbook_ = std::make_shared<ultra::gui::Callbook>();
        const ultra::gui::Callbook::LoadStats st = callbook_->load(path);
        // The count only: a path names the operator's home directory, and the log is shared.
        LOG_INFO("OPERATOR", "Callbook: %zu callsign(s) remembered%s%s", callbook_->size(),
                 st.ok ? "" : " - the file could not be read",
                 st.rejected > 0 ? " - lines not in its format ignored" : "");
        callbook_writer_.attach(callbook_, path);
    }

    static int64_t steadyMs() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    void noteTxQueued(size_t samples) {
        constexpr int64_t kTailMarginMs = 100;
        const int64_t now = steadyMs();
        // Read-modify-write: two keying threads must not lose each other's extension.
        std::lock_guard<std::mutex> lock(tx_state_mutex_);
        const int64_t until = tx_keyed_until_ms_.load(std::memory_order_relaxed);
        const int64_t start = (until - kTailMarginMs > now) ? until - kTailMarginMs : now;
        tx_keyed_until_ms_.store(start + static_cast<int64_t>(samples * 1000 / kSampleRate) +
                                     kTailMarginMs,
                                 std::memory_order_relaxed);
    }

    // ULTRA_SIM_PAPR_PENALTY=1: the simulated transmitter is peak-limited like a radio (same flag
    // and meaning as the GUI's sim, set by tnc_scenario.py / gui_qso_scenario.sh --tx-model hardware).
    static bool simPeakLimitedTx() {
        static const bool on = [] {
            const char* e = std::getenv("ULTRA_SIM_PAPR_PENALTY");
            return e && e[0] == '1';
        }();
        return on;
    }

    void configureModem() {
        engine_.setLocalCallsign(cfg_.callsign);
        engine_.setOwnTxReleaseMs(ultra::protocol::connection_policy::ownTxReleaseMs(cfg_.vox_delay_ms));
        modem_.setOwnVoxKeying(cfg_.vox_delay_ms > 0);
        {
            std::string dir = cfg_.receive_dir;
            if (dir.empty()) {
                const char* home = std::getenv("HOME");
                if (!home || !*home) home = std::getenv("USERPROFILE");
                std::error_code ec;
                if (home && *home && std::filesystem::is_directory(
                                         std::filesystem::path(home) / "Downloads", ec)) {
                    dir = (std::filesystem::path(home) / "Downloads").string();
                } else {
                    dir = std::filesystem::current_path(ec).string();
                }
            }
            bridge_.setUserReceiveDirectory(dir);
        }
        // Peak-limited TX PAPR correction: the hardware path scales every burst to the same peak,
        // so OFDM data rides below the MC-DPSK handshake the peer measures; --sim-audio scales to
        // the same average level (no gap). The measured prior; the GUI refines it live.
        engine_.setTxPaprOffsetDb((cfg_.sim_audio && !simPeakLimitedTx())
                                      ? 0.0f
                                      : ultra::protocol::connection_policy::peakNormalizedOfdmBelowMcDpskPriorDb());
        engine_.setMeasuredSNR(cfg_.snr_db, ultra::SNRSource::NONE);
        // Inbound bulk transfers (the peer's accumulated data-port stream, shipped as a
        // modem file transfer) reconstruct here; TNCBridge::onFileReceived reads the wire
        // bytes, delivers them out the data port, and removes the file. Per-process dir
        // (callsign) so two ultra_tnc sharing /tmp (the OTASim test rig) don't collide.
        {
            std::error_code ec;
            const auto rx_dir =
                std::filesystem::temp_directory_path() /
                ("ultra_tnc_rx_" + (cfg_.callsign.empty() ? std::string("tnc") : cfg_.callsign));
            std::filesystem::create_directories(rx_dir, ec);
            engine_.setReceiveDirectory(rx_dir.string());
        }
        if (cfg_.forced_mod != Modulation::AUTO) {
            engine_.setForcedModulation(cfg_.forced_mod);
        }
        if (cfg_.forced_rate != CodeRate::AUTO) {
            engine_.setForcedCodeRate(cfg_.forced_rate);
        }
        // Chase-combining HARQ: stores soft LLRs from failed decodes
        // and sums them into subsequent retransmission attempts. The
        // per-frame buffer overhead is small; the decode-success
        // payoff on retransmissions is measurable. Defaults to ON
        // because retx are rare on a clean channel (zero overhead)
        // and welcome on a noisy one (faster recovery).
        engine_.setSoftCombiningHARQ(true);

        // Drive the SHARED ModemEngine exactly the way the GUI does: its own decode thread, and
        // no modes set here - the engine's idle state is the GUI's, and every session mode comes
        // from the protocol through StationCore (setupCallbacks). Until 2026-12-02 the TNC set its
        // own OFDM config, waveform and data mode here and again at connect from a private copy
        // (DQPSK, from before the negotiated mode arrived), which the GUI never does.
        modem_.setLogPrefix(cfg_.callsign);
        modem_.setLocalCallsign(cfg_.callsign);  // RX address filter; updated live on MYCALL
        modem_.setSynchronousMode(false);
        modem_.setPaprReductionEnabled(cfg_.papr_reduction);
        modem_.setSoftCombineBuffer(engine_.softCombineBuffer());
    }

    void setupCallbacks() {
        // The TNC bridges an interactive client (PAT/Winlink B2F): both stations alternately
        // transmit, so the half-duplex ISS/IRS turn gate stays on for burst sends.
        engine_.setHalfDuplexInteractive(true);

        ultra::gui::StationFrontend fe;
        fe.queue_tx = [this](const std::vector<float>& samples, const char* /*context*/,
                             bool /*in_qso_data*/, bool disconnect_control) {
            return queueTx(samples, disconnect_control);
        };
        fe.tx_active = [this] {
            return steadyMs() < tx_keyed_until_ms_.load(std::memory_order_relaxed) ||
                   (!cfg_.sim_audio && output_enabled_ && !audio_.isTxQueueEmpty());
        };
        // The capture path stops while the modem resets at a session's end; what queued
        // meanwhile is drained (BUG-TNC-SESSION-001). This runs under the protocol mutex: it only
        // flips the gate, tick() (the feeding thread) skips and drains under its own input lock.
        // Taking the input lock here deadlocked against the feed path (INV-LOCK-ORDER-FEED-001).
        fe.quiesce_input = [this](bool begin) {
            if (begin) {
                input_gate_.begin();
                if (!cfg_.sim_audio) audio_.pauseInput();
                return;
            }
            input_gate_.end();
        };
        fe.log = [](const std::string& line) { LOG_INFO("MODEM", "%s", line.c_str()); };
        fe.callbook = callbook_;
        fe.on_connection_changed = [this](ConnectionState state, const std::string& /*info*/,
                                          bool /*ended_session*/) {
            if (state == ConnectionState::CONNECTED) {
                LOG_INFO("OPERATOR", "Connected: waveform=%s mode=%s %s",
                         ultra::protocol::waveformModeToString(negotiated_waveform_),
                         ultra::modulationToString(modem_.getDataModulation()),
                         ultra::codeRateToString(modem_.getDataCodeRate()));
            } else if (state == ConnectionState::DISCONNECTED) {
                negotiated_waveform_ = WaveformMode::MC_DPSK;
                LOG_INFO("OPERATOR", "Disconnected");
            }
        };
        fe.on_session_debrief = [](const ultra::diagnostics::SessionSummaryPath& summary) {
            if (summary.ok) {
                for (const auto& line : summary.operator_log_lines) {
                    LOG_INFO("OPERATOR", "%s", line.c_str());
                }
                LOG_INFO("OPERATOR", "Session debrief: %s", summary.path.string().c_str());
            } else {
                LOG_WARN("OPERATOR", "Session debrief failed: %s", summary.error.c_str());
            }
        };
        fe.on_data_mode_changed = [this](Modulation mod, CodeRate rate, int cw_count,
                                         float /*peer_snr_db*/, float /*peer_fading*/,
                                         int mc_dpsk_num_carriers, int mc_dpsk_samples_per_symbol,
                                         bool /*snr_is_wire*/) {
            // The rung's information rate for the host's BITRATE and STATS: MC-DPSK when the
            // protocol reports an MC-DPSK geometry, else the session's OFDM waveform.
            const WaveformMode rate_mode =
                (mc_dpsk_num_carriers > 0) ? WaveformMode::MC_DPSK
                : (negotiated_waveform_ == WaveformMode::OFDM_NARROW) ? WaveformMode::OFDM_NARROW
                                                                     : WaveformMode::OFDM_CHIRP;
            bridge_.reportSessionDataRate(static_cast<int>(
                ultra::protocol::connection_policy::sessionDataRateBps(
                    rate_mode, mod, rate, cw_count, mc_dpsk_num_carriers,
                    mc_dpsk_samples_per_symbol)));
            LOG_INFO("OPERATOR", "Mode: %s %s cw=%d",
                     ultra::modulationToString(mod), ultra::codeRateToString(rate), cw_count);
            char fields[192];
            std::snprintf(fields, sizeof(fields), "{\"mod\":\"%s\",\"rate\":\"%s\",\"cw\":%d}",
                          ultra::modulationToString(mod), ultra::codeRateToString(rate), cw_count);
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "protocol", "waveform.negotiated", fields);
        };
        fe.on_mode_negotiated = [this](WaveformMode mode) {
            negotiated_waveform_ = mode;
            char fields[128];
            std::snprintf(fields, sizeof(fields), "{\"waveform\":\"%s\"}",
                          ultra::protocol::waveformModeToString(mode));
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "protocol", "waveform.negotiated", fields);
        };
        fe.on_connect_waveform_changed = [this](WaveformMode mode) {
            if (mode == WaveformMode::OFDM_NARROW) {
                modem_.setNarrowbandControl(true);
            }
        };
        fe.on_ping_heard = [this](float snr_db) {
            char fields[176];
            std::snprintf(fields, sizeof(fields), "{\"sync_corr_snr_db\":%.1f}", snr_db);
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText("protocol", "ping.rx",
                                                                         fields);
            // The chirp's bandwidth is the call's: ModemEngine switches the control frames and
            // StationCore the protocol's OFDM_NARROW override, per call (setNarrowbandControl here
            // set the OPERATOR's bandwidth for good, BUG-STICKY-NARROWBAND-DETECTION).
        };

        // The TNC's own reaction to a decoded frame: success telemetry (frame.rx). StationCore
        // feeds the tone-ACK staircase first.
        ultra::gui::ModemProtocolFrontendHooks hooks;
        hooks.after_rx_data = [this](const Bytes& data, float snr_db, float fading,
                                     ultra::SNRSource snr_source, bool used_for_quality) {
            // The host's SN: the operator in-band SNR the GUI shows while connected (OFDM's
            // decode SNR, else the frame's physical in-band reading - MC-DPSK's data-aided one).
            // The bridge reports it only inside a session. BUG-TNC-SN-NEVER-POSTED.
            const auto operator_snr =
                ultra::gui::selectOperatorSNRDisplay(modem_.getStats(), /*prefer_ofdm=*/true);
            if (operator_snr.valid) {
                bridge_.reportOperatorSnr(operator_snr.snr_db);
            }
            // fading is NaN when the decoder measured none: JSON null, not "nan".
            char fading_json[16];
            if (std::isfinite(fading)) {
                std::snprintf(fading_json, sizeof(fading_json), "%.2f", fading);
            } else {
                std::snprintf(fading_json, sizeof(fading_json), "null");
            }
            char fields[224];
            std::snprintf(fields, sizeof(fields),
                          "{\"bytes\":%zu,\"snr_db\":%.1f,\"snr_source\":\"%s\","
                          "\"fading\":%s,\"quality_sample\":%s}",
                          data.size(), snr_db, ultra::snrSourceToString(snr_source), fading_json,
                          used_for_quality ? "true" : "false");
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText("phy", "frame.rx", fields);
        };
        station_.install(std::move(fe), std::move(hooks));

        bridge_.setPreferredWaveformChangedCallback([this](WaveformMode mode) {
            modem_.setNarrowbandControl(mode == WaveformMode::OFDM_NARROW);
        });

        // Keep the modem's RX address filter in sync with the operator's live callsign. A VARA
        // host (e.g. Winlink Express) issues MYCALL after launch, which can differ from the
        // config callsign the log prefix was seeded with; without this the modem silently drops
        // inbound frames addressed to the new callsign (BUG-CALLSIGN-FILTER).
        bridge_.setLocalCallChangedCallback([this](const std::string& call) {
            modem_.setLocalCallsign(call);
        });
    }

    bool queueTx(std::vector<float> samples, bool disconnect_control = false) {
        // Whole body under the gate: stop() closes the audio this uses (BUG-TNC-SHUTDOWN-ORDER).
        std::lock_guard<std::mutex> gate(tx_gate_mutex_);
        if (samples.empty() || !running_.load() || !output_enabled_.load()) {
            return false;
        }
        if (monitor_requested_.load(std::memory_order_acquire)) {
            // A monitor never transmits (MONITOR ON): nothing in the station should try - the
            // protocol answers nothing and hears nothing - so this is a bug, refused at the one
            // place every transmission passes.
            LOG_ERROR("AUDIO", "TX refused while monitoring (%zu samples): a monitor never keys",
                      samples.size());
            return false;
        }
        if (station_.teardownActive() && !disconnect_control) {
            LOG_WARN("AUDIO", "Teardown egress: blocked TNC TX at audio commit");
            return false;
        }

        if (cfg_.sim_audio) {
            if (!ota_audio_ || !ota_audio_->isConnected()) {
                reportOtaStatus(false);
                LOG_WARN("AUDIO", "OTASim TX dropped: audio backend is not connected");
                return false;
            }
            if (simPeakLimitedTx()) {
                // A real transmitter: every burst at the same PEAK (the hardware path below), as
                // the GUI's sim does under the same flag (tnc_scenario.py --tx-model hardware,
                // the default). Until 2026-11-24 the TNC ignored it and scaled every burst to the
                // same AVERAGE level, so every TNC sweep ran the old sim TX model.
                ultra::sim::normalizeTxBurstForHardware(samples, cfg_.tx_drive);
            } else if (const auto measurement = ultra::sim::normalizeTxBurstToReference(samples);
                       measurement.peak_warning || measurement.peak_clip_error) {
                LOG_WARN("AUDIO",
                         "OTASim TX burst normalization peak_after_gain=%.3f "
                         "clip_samples=%zu gain=%.3f active=%zu in_band_rms=%.6f%s",
                         measurement.peak_after_gain,
                         measurement.peak_clip_samples,
                         measurement.gain_to_reference,
                         measurement.active_samples,
                         measurement.in_band_rms,
                         measurement.peak_clip_error ? " CLIP_EXPECTED" : "");
            }
            std::string error;
            const bool queued = ota_audio_->queueTxSamples(samples, &error);
            if (!queued) {
                LOG_WARN("AUDIO", "OTASim TX failed: %s", error.c_str());
                std::cerr << "[otasim] TX failed: " << error << "\n";
                return false;
            }
            noteTxQueued(samples.size());
            // NOTE: do NOT seed expected-frame-arrival here. ModemEngine::transmit()/
            // transmitBurst() already seed the decoder's next-expected window internally
            // (modem_engine.cpp) using the modem's own turnaround_delay_ms_ — SyncController
            // owns cold/warm hand-off. The old raw-decoder TNC dead-reckoned a second seed
            // at the audio-sink layer; fired again here (after the modem's correct internal
            // seed) it OVERWRITES it — and on the file receiver it seeds "next frame ~725ms
            // after my tone-burst ACK" when the next group is seconds out, pushing warm-sync
            // DEGRADED so the group-start light-LTS falls to a cold full-chirp false-lock
            // (corr~0.6, garbage CFO). The GUI seeds nowhere; the TNC must match.
            return true;
        }

        const auto measurement =
            ultra::sim::normalizeTxBurstForHardware(samples, cfg_.tx_drive);
        if (measurement.burst_fragment_warning) {
            LOG_WARN("AUDIO",
                     "Hardware TX peak normalization bypassed fragment: "
                     "active=%zu minimum=%zu samples=%zu target=%.3f",
                     measurement.active_samples,
                     ultra::sim::kTxBurstMinimumActiveSamples,
                     samples.size(),
                     measurement.target_peak);
        }

        {
            std::lock_guard<std::mutex> lock(tx_state_mutex_);
            last_tx_audio_ = std::chrono::steady_clock::now();
            tx_audio_seen_ = true;
        }
        noteTxQueued(samples.size());
        audio_.queueTxSamples(samples);
        // No external expected-arrival seed: ModemEngine seeds it internally on transmit
        // (see the OTASim branch above). SyncController owns the cold/warm hand-off.
        return true;
    }

    void drainOtaRxLocked() {
        if (!ota_audio_) {
            return;
        }
        for (int i = 0; i < 16; ++i) {
            if (ota_audio_->getRxSamples(65536).empty()) {
                break;
            }
        }
    }

    void reportOtaStatus(bool force) {
        if (!cfg_.sim_audio || !ota_audio_) {
            return;
        }
        const auto status = ota_audio_->status();
        {
            std::lock_guard<std::mutex> lock(tx_state_mutex_);
            if (!force && ota_status_seen_ &&
                status.state == last_ota_state_ &&
                status.text == last_ota_text_) {
                return;
            }
            ota_status_seen_ = true;
            last_ota_state_ = status.state;
            last_ota_text_ = status.text;
        }
        std::cerr << "[otasim] " << status.text << "\n";
        LOG_INFO("AUDIO", "OTASim: %s", status.text.c_str());
    }

};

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
