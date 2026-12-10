#include "app.hpp"
#include "gui/modem/modem_protocol_binding.hpp"
#include "protocol/connection_policy.hpp"  // coherenceAdjustedFadingIndex (RX-label channel class)
#include "protocol/off_air_file.hpp"
#include "otasim_client/ota_rx_pump.hpp"
#include "diagnostics/diagnostics_recorder.hpp"
#include "imgui.h"
#include "ptt/ptt_driver_factory.hpp"
#include "ultra/build_info.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/logging.hpp"
#include "ultra/tx_burst_normalization.hpp"
#include "diagnostics/redaction.hpp"
#include <SDL.h>
#include <algorithm>
#include <cctype>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <cstdarg>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <limits>
#include <deque>
#include <vector>
#include <utility>
#include <sys/stat.h>
#include <random>

#ifdef _WIN32
#include <direct.h>
#define MKDIR(dir) _mkdir(dir)
#else
#define MKDIR(dir) mkdir(dir, 0755)
#endif

namespace ultra {
namespace gui {

using ultra::otasim_client::OtaAudioBackend;
using ultra::otasim_client::OtaAudioBackendConfig;
using ultra::otasim_client::OtaAudioConnectionState;
using ultra::otasim_client::OtaAudioStatus;


static bool hasOperatorTimestampPrefix(const std::string& msg) {
    return msg.size() >= 11 &&
           msg[0] == '[' &&
           std::isdigit(static_cast<unsigned char>(msg[1])) &&
           std::isdigit(static_cast<unsigned char>(msg[2])) &&
           msg[3] == ':' &&
           std::isdigit(static_cast<unsigned char>(msg[4])) &&
           std::isdigit(static_cast<unsigned char>(msg[5])) &&
           msg[6] == ':' &&
           std::isdigit(static_cast<unsigned char>(msg[7])) &&
           std::isdigit(static_cast<unsigned char>(msg[8])) &&
           msg[9] == ']' &&
           msg[10] == ' ';
}

static std::string timestampOperatorLine(const std::string& msg) {
    if (hasOperatorTimestampPrefix(msg)) {
        return msg;
    }

    const auto now = std::chrono::system_clock::now();
    const std::time_t now_time = std::chrono::system_clock::to_time_t(now);
    std::tm local_tm{};
#ifdef _WIN32
    localtime_s(&local_tm, &now_time);
#else
    localtime_r(&now_time, &local_tm);
#endif
    char prefix[16];
    std::strftime(prefix, sizeof(prefix), "[%H:%M:%S] ", &local_tm);
    return std::string(prefix) + msg;
}

static size_t operatorLineBodyOffset(const std::string& msg) {
    return hasOperatorTimestampPrefix(msg) ? 11u : 0u;
}

static bool operatorLineStartsWith(const std::string& msg, const char* prefix) {
    const size_t offset = operatorLineBodyOffset(msg);
    const size_t len = std::strlen(prefix);
    return msg.size() >= offset + len &&
           msg.compare(offset, len, prefix) == 0;
}

static bool envFlagEnabled(const char* name) {
    const char* value = std::getenv(name);
    if (!value || value[0] == '\0') {
        return false;
    }
    return std::strcmp(value, "0") != 0 &&
           std::strcmp(value, "false") != 0 &&
           std::strcmp(value, "FALSE") != 0 &&
           std::strcmp(value, "off") != 0 &&
           std::strcmp(value, "OFF") != 0;
}

static uint32_t envUInt(const char* name, uint32_t fallback) {
    const char* value = std::getenv(name);
    if (!value || value[0] == '\0') {
        return fallback;
    }
    char* end = nullptr;
    const unsigned long parsed = std::strtoul(value, &end, 10);
    if (end == value) {
        return fallback;
    }
    return static_cast<uint32_t>(std::min<unsigned long>(parsed, 1000000ul));
}

// File logger for GUI debugging - writes to logs/gui.log next to binary
// ALL logging (including modem, protocol, etc.) goes to this file
static FILE* g_gui_log_file = nullptr;
static bool g_log_initialized = false;
static std::string g_gui_log_path;

static void initLog() {
    if (g_log_initialized) return;
    g_log_initialized = true;

    // If --log-file was passed (main_gui.cpp set ultra::g_log_file before
    // App is constructed), adopt that as our gui-log sink too. Otherwise
    // every call into guiLog() would overwrite the user's chosen destination
    // with our own logs/gui.log.
    if (ultra::g_log_file != nullptr) {
        g_gui_log_file = ultra::g_log_file;
        g_gui_log_path = "(via --log-file)";
        return;
    }

#ifdef _WIN32
    auto tryOpenLog = [](const char* path) -> FILE* {
        if (!path || path[0] == '\0') {
            return nullptr;
        }

        const char* slash_back = std::strrchr(path, '\\');
        const char* slash_fwd = std::strrchr(path, '/');
        const char* sep = slash_back;
        if (!sep || (slash_fwd && slash_fwd > sep)) {
            sep = slash_fwd;
        }
        if (sep) {
            std::string dir(path, static_cast<size_t>(sep - path));
            if (!dir.empty()) {
                MKDIR(dir.c_str());
            }
        }

        return std::fopen(path, "w");
    };

    if (!g_gui_log_file) {
        g_gui_log_file = tryOpenLog("logs\\gui.log");
        if (g_gui_log_file) {
            g_gui_log_path = "logs\\gui.log";
        }
    }

    if (!g_gui_log_file) {
        g_gui_log_file = tryOpenLog("gui.log");
        if (g_gui_log_file) {
            g_gui_log_path = "gui.log";
        }
    }

    if (!g_gui_log_file) {
        const char* temp = std::getenv("TEMP");
        if (temp && temp[0] != '\0') {
            std::string temp_path = std::string(temp) + "\\ProjectUltra\\gui.log";
            g_gui_log_file = tryOpenLog(temp_path.c_str());
            if (g_gui_log_file) {
                g_gui_log_path = temp_path;
            }
        }
    }
#else
    auto tryOpenLog = [](const std::filesystem::path& path) -> FILE* {
        std::error_code ec;
        if (!path.parent_path().empty()) {
            std::filesystem::create_directories(path.parent_path(), ec);
        }
        return fopen(path.string().c_str(), "w");
    };

    std::vector<std::filesystem::path> candidates;
    candidates.emplace_back(std::filesystem::path("logs") / "gui.log");
    candidates.emplace_back("gui.log");
    if (const char* temp = std::getenv("TMPDIR")) {
        candidates.emplace_back(std::filesystem::path(temp) / "projectultra_gui.log");
    }
    candidates.emplace_back("/tmp/projectultra_gui.log");

    for (const auto& path : candidates) {
        g_gui_log_file = tryOpenLog(path);
        if (g_gui_log_file) {
            g_gui_log_path = path.string();
            break;
        }
    }
#endif

    if (g_gui_log_file) {
        // Redirect ALL logging (modem, protocol, etc.) to this file
        ultra::setLogFile(g_gui_log_file);
        ultra::log(ultra::LogLevel::INFO, "GUI", "File logger initialized: %s",
                   g_gui_log_path.c_str());
    }
}

static void guiLog(const char* fmt, ...) {
    initLog();
    if (!g_gui_log_file) return;

    // Use the same timestamp format as the global logger
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - ultra::g_log_start_time).count();
    int secs = static_cast<int>(elapsed / 1000);
    int ms = static_cast<int>(elapsed % 1000);

    // Format message
    char buf[1024];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    // One line per entry: callsigns, file names and messages off the air are escaped (a CR / LF in
    // them would forge log lines, an ESC drive the terminal tailing the log; INV-OFFAIR-001).
    fprintf(g_gui_log_file, "[%3d.%03d][INFO ][GUI  ] %s\n", secs, ms,
            ultra::displaySafe(buf).c_str());
    fflush(g_gui_log_file);
}

static std::string trimF32Extension(const std::string& path) {
    if (path.size() >= 4 && path.substr(path.size() - 4) == ".f32") {
        return path.substr(0, path.size() - 4);
    }
    return path;
}

static bool writeF32File(const std::string& path, const std::vector<float>& samples) {
    if (samples.empty()) {
        return false;
    }
    std::ofstream file(path, std::ios::binary);
    if (!file.is_open()) {
        return false;
    }
    file.write(reinterpret_cast<const char*>(samples.data()), samples.size() * sizeof(float));
    return file.good();
}

// A raw fading index as the rate selector classes it: AWGN or fading (Good) - the index alone never
// says Moderate (connection_policy::fadingIndexClassInput, INV-FADING-CLASS-001). The display MUST
// match what the selector classifies, or the operator sees "Moderate" while the ladder runs a Good rung.
static const char* fadingToQuality(float fading) {
    return protocol::connection_policy::fadingLabel(
        protocol::connection_policy::fadingIndexClassInput(fading));
}

// Same as above but also sets color for GUI display
static const char* fadingToQualityWithColor(float fading, ImVec4& color) {
    if (fading < protocol::kFadingAwgnMax) {
        color = ImVec4(0.0f, 1.0f, 0.5f, 1.0f);  // Cyan
        return "AWGN";
    } else if (fading < protocol::kFadingGoodMax) {
        color = ImVec4(0.2f, 1.0f, 0.2f, 1.0f);  // Green
        return "Good";
    } else {
        color = ImVec4(0.8f, 0.8f, 0.0f, 1.0f);  // Yellow
        return "Moderate";
    }
}

// User-friendly waveform name (hides internal variants like OFDM_CHIRP/OFDM_NARROW)
static const char* waveformDisplayName(protocol::WaveformMode mode) {
    switch (mode) {
        case protocol::WaveformMode::MC_DPSK: return "MC-DPSK";
        case protocol::WaveformMode::MFSK: return "MFSK";
        case protocol::WaveformMode::OTFS_EQ:
        case protocol::WaveformMode::OTFS_RAW: return "OTFS";
        case protocol::WaveformMode::OFDM_NARROW: return "OFDM 500 Hz";
        case protocol::WaveformMode::OFDM_CHIRP:
        default: return "OFDM";
    }
}

static uint32_t safeFileSizeBytes(const std::string& path) {
    std::error_code ec;
    uintmax_t size = std::filesystem::file_size(path, ec);
    if (ec || size > static_cast<uintmax_t>(std::numeric_limits<uint32_t>::max())) {
        return 0;
    }
    return static_cast<uint32_t>(size);
}

static const char* imageFormatName(ImageFormat fmt) {
    switch (fmt) {
        case ImageFormat::JPEG: return "JPEG";
        case ImageFormat::PNG: return "PNG";
        case ImageFormat::Unknown:
        default: return "Unknown";
    }
}

static std::string formatByteCount(uint64_t bytes) {
    char buf[64];
    if (bytes >= 1024ull * 1024ull) {
        std::snprintf(buf, sizeof(buf), "%.1f MB",
                      static_cast<double>(bytes) / (1024.0 * 1024.0));
    } else if (bytes >= 1024ull) {
        std::snprintf(buf, sizeof(buf), "%llu KB",
                      static_cast<unsigned long long>((bytes + 1023ull) / 1024ull));
    } else {
        std::snprintf(buf, sizeof(buf), "%llu B",
                      static_cast<unsigned long long>(bytes));
    }
    return buf;
}

static std::string formatWireTime(uint64_t bytes, int bps) {
    if (bps <= 0) {
        return "n/a";
    }

    const auto seconds = static_cast<uint64_t>(
        std::ceil((static_cast<long double>(bytes) * 8.0L) /
                  static_cast<long double>(bps)));
    char buf[64];
    if (seconds < 60) {
        std::snprintf(buf, sizeof(buf), "%llus",
                      static_cast<unsigned long long>(seconds));
    } else if (seconds < 3600) {
        std::snprintf(buf, sizeof(buf), "%llum:%02llus",
                      static_cast<unsigned long long>(seconds / 60),
                      static_cast<unsigned long long>(seconds % 60));
    } else {
        std::snprintf(buf, sizeof(buf), "%lluh:%02llum",
                      static_cast<unsigned long long>(seconds / 3600),
                      static_cast<unsigned long long>((seconds % 3600) / 60));
    }
    return buf;
}

template <size_t N>
static size_t boundedCStringLen(const char (&buf)[N]) {
    const void* term = std::memchr(buf, '\0', N);
    return term ? static_cast<size_t>(static_cast<const char*>(term) - buf) : N;
}

static ptt::HamlibPttMethod hamlibPttMethodFromSettings(int method) {
    switch (method) {
        case 0: return ptt::HamlibPttMethod::Vox;
        case 2: return ptt::HamlibPttMethod::DTR;
        case 3: return ptt::HamlibPttMethod::RTS;
        case 1:
        default: return ptt::HamlibPttMethod::Cat;
    }
}

App::App() : App(Options{}) {}

App::App(const Options& opts) : options_(opts), simulation_enabled_(opts.enable_sim) {
    guiLog("=== GUI Started ===");
    // The engine trace attaches first, to a pristine engine: every setting below is in it. The tap's
    // sink owns the writer, so the file outlives the engine's last record.
    if (!options_.engine_trace_path.empty()) {
        auto writer = std::make_shared<protocol::trace::TraceWriter>();
        if (writer->open(options_.engine_trace_path)) {
            protocol_.attachTrace(std::make_shared<protocol::trace::EngineTap>(
                [writer](uint64_t t_ms, protocol::trace::Kind kind, const Bytes& body) {
                    writer->append(t_ms, kind, body);
                }));
            guiLog("Engine trace: %s", options_.engine_trace_path.c_str());
        } else {
            guiLog("Engine trace: cannot open '%s'", options_.engine_trace_path.c_str());
        }
    }
    if (options_.record_audio) {
        recording_enabled_ = true;
        guiLog("Recording enabled (-rec): base path '%s'", options_.record_path.c_str());
    }
    scenario_active_ = !options_.auto_connect.empty() || options_.auto_accept ||
                       !options_.auto_send_file.empty() ||
                       !options_.auto_send_message.empty() ||
                       !options_.auto_reply_message.empty() ||
                       options_.auto_cancel_file_after_sec > 0 ||
                       options_.auto_disconnect_after_sec > 0 ||
                       options_.exit_after_sec > 0;
    if (scenario_active_) {
        if (!options_.auto_send_message.empty() || !options_.auto_send_file.empty()) {
            tx_text_buffer_[0] = '\0';
        }
        guiLog("[scenario] scripting active: auto_connect='%s' auto_accept=%d "
               "ask_before_accept=%d accept_delay=%dms "
               "send_file='%s' send_msg='%s' msg_delay=%ds msg_after_file=%d cancel_file_after=%ds "
               "disconnect_after=%ds exit_after=%ds",
               options_.auto_connect.c_str(), options_.auto_accept ? 1 : 0,
               options_.ask_before_accept ? 1 : 0, options_.accept_delay_ms,
               options_.auto_send_file.c_str(), options_.auto_send_message.c_str(),
               options_.auto_message_start_delay_sec,
               options_.auto_message_after_file ? 1 : 0,
               options_.auto_cancel_file_after_sec,
               options_.auto_disconnect_after_sec, options_.exit_after_sec);
    }
    operator_log_file_suppressed_ = envFlagEnabled("ULTRA_GUI_OPERATOR_LOG_SUPPRESS");
    operator_event_drain_limit_ =
        static_cast<size_t>(envUInt("ULTRA_GUI_OPERATOR_EVENT_DRAIN_LIMIT", 128));
    operator_event_queue_limit_ = std::clamp<size_t>(
        static_cast<size_t>(envUInt("ULTRA_GUI_OPERATOR_EVENT_QUEUE_LIMIT",
                                    static_cast<uint32_t>(MAX_OPERATOR_EVENTS))),
        1,
        MAX_OPERATOR_EVENTS);
    if (operator_log_file_suppressed_ ||
        operator_event_drain_limit_ != 128 ||
        operator_event_queue_limit_ != MAX_OPERATOR_EVENTS) {
        guiLog("OPERATOR_EVENT_QUEUE mode: suppress_file=%d drain_limit=%zu limit=%zu max=%zu",
               operator_log_file_suppressed_ ? 1 : 0,
               operator_event_drain_limit_,
               operator_event_queue_limit_,
               MAX_OPERATOR_EVENTS);
    }
    // Load persistent settings
    settings_.load();
    // Remembered callsigns (INV-CALLBOOK-001), beside settings.ini: read once here (bounded), written
    // off the render loop when it learned something.
    {
        callbook_ = std::make_shared<Callbook>();
        const std::string callbook_path = Callbook::pathBeside(AppSettings::getDefaultPath());
        const Callbook::LoadStats cb = callbook_->load(callbook_path);
        // The count only: a path names the operator's home directory, and this log is shared.
        guiLog("Callbook: %zu callsign(s) remembered (callbook.txt beside settings.ini)%s%s",
               callbook_->size(), cb.ok ? "" : " - could not be read",
               cb.rejected > 0 ? " - lines not in its format ignored" : "");
        callbook_writer_.attach(callbook_, callbook_path);
    }
    tx_drive_baseline_.store(settings_.tx_drive, std::memory_order_relaxed);
    LOG_INFO("AUDIO",
             "TX drive (tx_drive=%.3f) now controls per-burst peak target, "
             "not post-mix attenuation. Previous tx_drive = 0.8 behavior is "
             "replaced by per-burst peak normalization to tx_drive's value.",
             settings_.tx_drive);

    ultra::diagnostics::SessionMeta diag_meta;
    diag_meta.app_name = "ultra_gui";
    diag_meta.station_role = "gui";
    diag_meta.callsign = std::string(settings_.callsign, boundedCStringLen(settings_.callsign));
    diag_meta.config_json =
        std::string("{\"app\":\"ultra_gui\",\"callsign\":\"") +
        ultra::diagnostics::jsonEscape(diag_meta.callsign) +
        "\",\"input_device\":\"" + ultra::diagnostics::jsonEscape(settings_.input_device) +
        "\",\"output_device\":\"" + ultra::diagnostics::jsonEscape(settings_.output_device) +
        "\"}";
    auto& diagnostics = ultra::diagnostics::DiagnosticsRecorder::instance();
    diagnostics.start(std::move(diag_meta));
    if (auto tombstone = diagnostics.pendingTombstone()) {
        appendRxLogLine("[FAULT] Previous-session crash detected: " + tombstone->signal_name);
    }

    config_ = presets::balanced();

    // Use dedicated RX decode thread by default.
    modem_.setSynchronousMode(false);

    if (!options_.disable_waterfall) {
        waterfall_ = std::make_unique<WaterfallWidget>();
    } else {
        guiLog("Waterfall disabled by startup option");
    }

    // Initialize protocol with saved callsign. In -sim mode the OTASim
    // --station-id is what the peer uses to address us at the protocol
    // level (the GUI's "Connect to <remote>" passes the station id); so
    // force the modem's local callsign to match, otherwise deliverFrame()
    // would drop every incoming frame as "different station".
    std::string local_call;
    if (simulation_enabled_ && !options_.station_id.empty()) {
        local_call = options_.station_id;
    } else {
        size_t local_call_len = boundedCStringLen(settings_.callsign);
        if (local_call_len > 0) {
            local_call.assign(settings_.callsign, local_call_len);
        }
    }
    if (!local_call.empty()) {
        protocol_.setLocalCallsign(local_call);
        protocol_.setTxPaprOffsetDb(txPaprPriorDb());
        modem_.setLogPrefix(local_call);
        modem_.setLocalCallsign(local_call);  // the RX address filter (the label is only a label)
    }

    protocol_.setSoftCombiningHARQ(true);
    modem_.setSoftCombineBuffer(protocol_.softCombineBuffer());
    // All modem->protocol forwarding (HARQ ctx, RX-data, burst-group delivery, data-sync,
    // tone-burst GROUP_ACK) lives in the SHARED wireModemToProtocol() so the GUI and
    // ultra_tnc bind identically (gui/modem/modem_protocol_binding.hpp). The GUI has no reaction
    // of its own to a decoded frame (the frame log of every station heard is Monitor mode's,
    // MonitorRunner); status stays GUI-owned below.
    ModemProtocolFrontendHooks modem_hooks;
    // The station's protocol <-> modem behaviour is the shared StationCore (gui/modem/
    // station_core.hpp, the same one ultra_tnc runs): frames, bursts, the call's start, the tone ACK with
    // listen-before-ACK, data mode, waveform, handshake, teardown and the modem's side of every
    // connection change. The GUI supplies its transmitter (queueRealTxSamples: carrier sense,
    // software ALC, OTASim), its key-down truth, and what it shows the operator.
    ultra::gui::StationFrontend station_fe;
    // queue_tx may be called from any thread; App applies it on this (the main) thread.
    posted_tx_.bindToCurrentThread();
    station_fe.queue_tx = [this](const std::vector<float>& samples, const char* context,
                                 bool in_qso_data, bool disconnect_control) {
        return applyStationTx(samples, context, in_qso_data, disconnect_control);
    };
    station_fe.tx_active = [this] { return tx_in_progress_.load(std::memory_order_relaxed); };
    station_fe.quiesce_input = [this](bool begin) {
        if (begin) {
            audio_.pauseInput();
        } else {
            audio_.drainInput();
            audio_.resumeInput();
        }
    };
    station_fe.log = [](const std::string& line) { guiLog("%s", line.c_str()); };
    station_fe.callbook = callbook_;
    station_fe.on_drive_advisory = [this](uint8_t advisory, uint8_t group_seq) {
        // Software-ALC sender side (BUG-QAM16-RIG-LEVEL-BUDGET); protocol mutex held:
        // handleDriveAdvisory touches only the ALC atomics + logging, never protocol_.
        handleDriveAdvisory(advisory, group_seq);
    };

    // Set up status callback to show codeword progress in RX log
    modem_.setStatusCallback([this](const std::string& status) {
        enqueueOperatorLogLine(status);
    });

    // Half-duplex interactive is opt-in on the GUI (it changes file/B2F burst scheduling); the
    // turn-reversal anchors themselves are always on (StationCore).
    if (options_.half_duplex_interactive) {
        protocol_.setHalfDuplexInteractive(true);
        guiLog("[scenario] half-duplex interactive enabled (bidirectional role-swap)");
    }


    protocol_.setMessageReceivedCallback([this](const std::string& from, const std::string& text) {
        if (text.empty()) {
            return;
        }
        enqueueMessageReceived(from, text);
    });
    protocol_.setMessageTxStatusCallback([this](const protocol::ProtocolEngine::MessageTxStatusEvent& event) {
        enqueueMessageTxStatus(event);
    });

    // The modem's side of every connection change (connected state, control-only receive,
    // the session-end reset with the capture path quiesced, the idle
    // waveforms, the diagnostics session) is StationCore's; this is what the operator sees.
    station_fe.on_connection_changed = [this](protocol::ConnectionState state,
                                              const std::string& info, bool ended_session) {
        // Software-ALC is per-connection: latch the configured baseline at CONNECT
        // and drop back to it at DISCONNECT (the walked drive must never leak into
        // the next session's handshake or a different peer's link budget).
        if (state == protocol::ConnectionState::CONNECTED ||
            state == protocol::ConnectionState::DISCONNECTED) {
            resetSoftwareAlc(state == protocol::ConnectionState::CONNECTED
                                 ? "connect" : "disconnect");
        }
        guiLog("Connection state changed: %d (%s)", static_cast<int>(state), info.c_str());

        std::string msg;
        switch (state) {
            case protocol::ConnectionState::CONNECTING:
                connected_peer_snr_valid_ = false;
                msg = "[SYS] Connecting to " + info + "...";
                break;
            case protocol::ConnectionState::CONNECTED:
                msg = "[SYS] Connected to " + ultra::displaySafeCallsign(info);  // the peer's callsign
                break;
            case protocol::ConnectionState::DISCONNECTING:
                msg = "[SYS] Disconnecting...";
                break;
            case protocol::ConnectionState::DISCONNECTED:
                connected_peer_snr_valid_ = false;
                // A scripted endpoint may quit only after the protocol has actually
                // completed teardown (ACK, responder grace, or protocol timeout).  A
                // fixed delay from DISCONNECT TX is unsafe on the hardware path: fading
                // acquisition plus the full control waveform can consume that entire
                // delay before the peer's ACK even starts.  The callback may run on the
                // RX thread, so publish a one-bit request for tickScenario() to consume.
                // ended_session proves this was a real connected session, not a
                // failed connection attempt that never reached CONNECTED.
                if (scenario_active_ && ended_session) {
                    scenario_disconnect_complete_pending_.store(
                        true, std::memory_order_relaxed);
                }
                if (info.find("timeout") != std::string::npos) {
                    msg = "[FAILED] " + info;  // Make failures more visible
                    // A scripted caller has already exhausted the protocol's
                    // retry budget.  There is no payload or teardown left to
                    // drive, so retain a short log-flush grace and exit.  The
                    // old behavior kept the GUI/audio lease alive until the
                    // conservative --exit-after deadline (900 s in the IONOS
                    // runner), masking a known-dead test as a live transfer.
                    // Never apply this to the responder or an interactive GUI.
                    if (scenario_active_ && !options_.auto_connect.empty() &&
                        scenario_connect_issued_ && !scenario_connected_seen_ &&
                        !scenario_terminal_failure_) {
                        scenario_terminal_failure_ = true;
                        scenario_terminal_failure_at_ =
                            std::chrono::steady_clock::now();
                        guiLog("[scenario] terminal connect failure; quitting "
                               "after log grace");
                    }
                } else {
                    msg = "[SYS] Disconnected" + (info.empty() ? "" : ": " + info);
                }
                // Drop any carrier-sense-deferred TX so a stale burst can't fire
                // into the next session.
                if (!deferred_tx_.empty()) {
                    guiLog("CCA: clearing %zu deferred TX burst(s) on disconnect",
                           deferred_tx_.size());
                    deferred_tx_.clear();
                }
                break;
        }
        appendRxLogLine(msg);
    };
    station_fe.on_session_debrief = [this](const ultra::diagnostics::SessionSummaryPath& summary) {
        if (summary.ok) {
            diagnostics_last_summary_ = summary.text;
            diagnostics_last_summary_path_ = summary.path.string();
            std::snprintf(diagnostics_debrief_save_path_,
                          sizeof(diagnostics_debrief_save_path_),
                          "%s", diagnostics_last_summary_path_.c_str());
            diagnostics_debrief_status_.clear();
            diagnostics_debrief_popup_open_ = true;
            appendRxLogLine("[DIAG] Debrief saved: " + diagnostics_last_summary_path_);
        } else {
            appendRxLogLine("[DIAG] Debrief failed: " + summary.error);
        }
    };

    // A call parked for the operator (Ask before accepting calls). An empty name withdraws it
    // (expired, answered, rejected, superseded): the prompt goes away.
    protocol_.setIncomingCallCallback([this](const std::string& from) {
        bool had_prompt = false;
        {
            std::lock_guard<std::mutex> lock(rx_log_mutex_);
            had_prompt = !pending_incoming_call_.empty();
            // Connection::callDisplayName made it (the callsign alphabet, or 0x + its hash); shown
            // only, one line whatever reaches here (INV-OFFAIR-001).
            pending_incoming_call_ = ultra::displaySafe(from);
            pending_incoming_call_since_ms_ = SDL_GetTicks();
        }
        if (!from.empty()) {
            appendRxLogLine("[SYS] Incoming call from " + ultra::displaySafe(from));
        } else if (had_prompt) {
            appendRxLogLine("[SYS] Incoming call withdrawn");
        }
    });

    // A committed data mode: StationCore has applied it to the modem (MC-DPSK profile, data mode,
    // codeword count); this keeps the GUI's carrier-sense generation, stats and mode line.
    station_fe.on_data_mode_changed = [this](Modulation mod, CodeRate rate,
                                             int cw_count,
                                             float snr_db, float peer_fading,
                                             int /*mc_dpsk_num_carriers*/,
                                             int /*mc_dpsk_samples_per_symbol*/,
                                             bool snr_is_wire) {
        // BUG-MC-RETRY-SPURIOUS: the protocol layer just COMMITTED a data
        // mode. If the (mod, rate, cw) tuple actually changed, bump the data-mode
        // generation — any CCA/serialize-deferred DATA-class audio rendered under
        // the old generation is now provably undecodable by the peer (wrong
        // constellation/rate/CW geometry) and purgeStaleDeferredDataTx() drops it
        // before flush; the ARQ re-renders those frames at the new mode on its
        // next refill. Tuple-change gate keeps same-mode re-notifies (e.g. a
        // duplicate-free SNR refresh) from discarding viable deferred audio. The
        // last-seen tuple is only touched here (engine mutex serializes callbacks);
        // the generation itself is atomic (defer/purge read it on the main thread).
        if (!data_mode_gen_seen_valid_ ||
            data_mode_gen_seen_mod_ != mod ||
            data_mode_gen_seen_rate_ != rate ||
            data_mode_gen_seen_cw_ != cw_count) {
            data_mode_gen_seen_valid_ = true;
            data_mode_gen_seen_mod_ = mod;
            data_mode_gen_seen_rate_ = rate;
            data_mode_gen_seen_cw_ = cw_count;
            data_mode_generation_.fetch_add(1, std::memory_order_release);
        }
        connected_peer_snr_valid_ = std::isfinite(snr_db) && snr_db >= 0.0f;
        if (connected_peer_snr_valid_) {
            connected_peer_snr_db_ = snr_db;
            stats_.current_snr_db = snr_db;
        }
        stats_.current_modulation = mod;
        stats_.current_code_rate = rate;
        // Local estimate for operator visibility/debugging.
        auto waveform = modem_.getWaveformMode();
        float local_fading = modem_.getFadingIndex();

        const char* local_quality = fadingToQuality(local_fading);
        bool peer_fading_valid = (peer_fading >= 0.0f);
        const char* peer_quality = peer_fading_valid ? fadingToQuality(peer_fading) : "n/a";
        char peer_fading_text[32];
        if (peer_fading_valid) {
            snprintf(peer_fading_text, sizeof(peer_fading_text), "%.2f %s", peer_fading, peer_quality);
        } else {
            snprintf(peer_fading_text, sizeof(peer_fading_text), "n/a");
        }
        const char* wf_name = waveformDisplayName(waveform);
        // Source label: the responder's connect-time notify carries
        // its OWN local reading — only the
        // initiator's CONNECT_ACK and a received MODE_CHANGE are genuinely wire-
        // carried. Keep the line prefix stable (gui_qso_scenario.sh greps
        // "MODE_CHANGE: <waveform> <mod> "); only the parenthesized label varies.
        const char* snr_source_label = snr_is_wire ? "wire_peer" : "local_measured";
        guiLog("MODE_CHANGE: %s %s %s (peer_snr=%.1f dB (%s), peer_fading=%s, local_fading=%.2f %s)",
               wf_name, modulationToString(mod), codeRateToString(rate),
               snr_db, snr_source_label, peer_fading_text,
               local_fading, local_quality);
        char diag_fields[224];
        snprintf(diag_fields, sizeof(diag_fields),
                 "{\"waveform\":\"%s\",\"mod\":\"%s\",\"rate\":\"%s\",\"cw\":%d}",
                 wf_name, modulationToString(mod), codeRateToString(rate), cw_count);
        ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
            "protocol", "waveform.negotiated", diag_fields);

        // Format display with waveform info and channel quality. Prefer the LOCAL
        // live OFDM LTS broadband reading (fresh per decoded frame — what the
        // RX-AUTHORITY verdict actually uses) over the wire byte: the wire value is
        // the PEER's snapshot and on several paths is frozen at the handshake-era
        // connect reading (measured: "13 dB" all run on a dial-20 channel). Label
        // the source so the operator knows which meter they are reading. The wire
        // byte can also carry the -10 dB stale sentinel (no reading fresher than
        // 3*Tc at the sender) — render that as n/a, never as a number.
        char link_snr_text[24];
        // Lock-free LAST-VALID atomics, not the stats-queue snapshot: the queue's
        // has_ofdm flag is per-drained-result and a control decode (the MODE_CHANGE
        // frame itself!) clears it right before this line renders, which would show
        // "(wire)" mid-transfer.
        if (modem_.hasLastOFDMBroadbandSNR() &&
            std::isfinite(modem_.getLastOFDMBroadbandSNR())) {
            snprintf(link_snr_text, sizeof(link_snr_text), "%.1f dB (lts)",
                     modem_.getLastOFDMBroadbandSNR());
        } else if (snr_db <=
                   protocol::connection_policy::kConnectSnrStaleSentinelDb + 0.5f) {
            snprintf(link_snr_text, sizeof(link_snr_text), "n/a");
        } else {
            snprintf(link_snr_text, sizeof(link_snr_text), "%d dB (wire)",
                     static_cast<int>(snr_db));
        }
        // Two-SNR display: the link value above is the demod-USABLE (effective)
        // SNR — the right rate-selection input but NOT the channel's S:N (the
        // gap between them is the hardware chain's implementation loss). Show
        // the locally measured physical channel SNR beside it when available.
        // BETA readout (BUG-PHYSICAL-SNR-RIG-REF): power ratio of the connect
        // sequence's training span vs the frame's own inter-chirp noise.
        char channel_snr_text[48] = "";
        {
            float mean_db = 0.0f, spread_db = 0.0f;
            const size_t n = modem_.physicalSnrStats(mean_db, spread_db);
            if (n >= 3) {
                // §5: on fading, the channel is a distribution — report the
                // linear-domain (fade-averaged) mean and the dB spread across
                // the recent frames instead of a single-snapshot flicker.
                snprintf(channel_snr_text, sizeof(channel_snr_text),
                         ", channel %.1f±%.1f dB", mean_db, spread_db);
            } else if (modem_.hasLastPhysicalSnr()) {
                snprintf(channel_snr_text, sizeof(channel_snr_text),
                         ", channel~%.1f dB (1 frame)", modem_.lastPhysicalSnrDb());
            }
        }
        char buf[300];
        if (waveform == protocol::WaveformMode::MC_DPSK) {
            snprintf(buf, sizeof(buf),
                     "[MODE] MC-DPSK 8 carriers %s (usable RX SNR=%s%s, peer fading=%s, local fading=%.2f %s)",
                     codeRateToString(rate), link_snr_text, channel_snr_text,
                     peer_fading_text,
                     local_fading, local_quality);
        } else {
            snprintf(buf, sizeof(buf),
                     "[MODE] %s %s %s (usable RX SNR=%s%s, peer fading=%s, local fading=%.2f %s)",
                     wf_name, modulationToString(mod), codeRateToString(rate),
                     link_snr_text, channel_snr_text, peer_fading_text,
                     local_fading, local_quality);
        }
        appendRxLogLine(buf);
    };
    // PHY_MASK_V1 -> carrier-LDPC interleaver: wired in the shared wireModemToProtocol() (GUI and
    // ultra_tnc alike, BUG-TNC-PHY-MASK-NOT-WIRED).

    // Waveform mode negotiation callback.
    station_fe.on_mode_negotiated = [this](protocol::WaveformMode mode) {
        std::string mode_name;
        switch (mode) {
            case protocol::WaveformMode::MC_DPSK: mode_name = "MC-DPSK 8 carriers"; break;
            case protocol::WaveformMode::MFSK: mode_name = "MFSK"; break;
            case protocol::WaveformMode::OTFS_EQ: mode_name = "OTFS"; break;
            case protocol::WaveformMode::OTFS_RAW: mode_name = "OTFS"; break;
            case protocol::WaveformMode::OFDM_CHIRP: mode_name = "OFDM"; break;
            case protocol::WaveformMode::OFDM_NARROW: mode_name = "OFDM 500 Hz"; break;
            default: mode_name = "OFDM"; break;
        }
        guiLog("WAVEFORM_CHANGE: %s", mode_name.c_str());
        char diag_fields[128];
        snprintf(diag_fields, sizeof(diag_fields),
                 "{\"waveform\":\"%s\"}", mode_name.c_str());
        ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
            "protocol", "waveform.negotiated", diag_fields);

        std::string msg = "[WAVEFORM] " + mode_name;
        appendRxLogLine(msg);
    };

    station_.install(std::move(station_fe), std::move(modem_hooks));

    // File transfer callbacks
    protocol_.setFileProgressCallback([this](const protocol::FileTransferProgress& p) {
        // Start timing on first progress (for receiving files) — unless the RX clock
        // was already armed earlier at the first incoming burst (the honest start).
        bool announce_receive = false;
        int milestone = 0;
        bool new_milestone = false;
        {
            std::lock_guard<std::mutex> lock(file_stats_mutex_);
            if (!rx_transfer_clock_armed_ && last_progress_milestone_ == 0 && !p.is_sending &&
                p.transferred_bytes == 0) {
                file_transfer_start_time_ = std::chrono::steady_clock::now();
                rx_transfer_clock_armed_ = true;
                announce_receive = p.total_bytes > 0;
            }
            // Progress milestones (25%, 50%, 75%)
            const int pct = static_cast<int>(p.percentage());
            milestone = (pct / 25) * 25;  // Round down to 25, 50, 75
            if (milestone > 0 && milestone < 100 && milestone > last_progress_milestone_) {
                last_progress_milestone_ = milestone;
                new_milestone = true;
            }
        }
        if (announce_receive) {
            appendRxLogLine("[FILE] Receiving " + p.filename + " (" +
                            std::to_string(p.total_bytes) + " bytes)...");
        }
        if (new_milestone) {
            std::string msg = "[FILE] " + std::string(p.is_sending ? "TX" : "RX") +
                              " " + std::to_string(p.transferred_bytes) + "/" +
                              std::to_string(p.total_bytes) + " bytes (" +
                              std::to_string(milestone) + "%)";
            appendRxLogLine(msg);
        }
    });

    protocol_.setFileReceivedCallback([this](const std::string& path, bool success,
                                             const std::string& error) {
        // Receive completion means the final ACK has only been queued; it does not prove
        // the sender consumed that ACK. Completion-driven scenario teardown is therefore
        // armed only by the caller's successful FileSent callback below.
        uint32_t file_bytes = success ? safeFileSizeBytes(path) : 0;
        float seconds = 0.0f;
        float goodput_bps = 0.0f;
        bool goodput_is_rx = false;
        {
            std::lock_guard<std::mutex> lock(file_stats_mutex_);
            last_progress_milestone_ = 0;  // Reset for next transfer
            rx_transfer_clock_armed_ = false;  // re-arm RX clock on the next incoming burst
            seconds = std::chrono::duration<float>(std::chrono::steady_clock::now() -
                                                   file_transfer_start_time_).count();
            if (success) {
                if (seconds > 0.0f && file_bytes > 0) {
                    last_effective_goodput_bps_ = (8.0f * static_cast<float>(file_bytes)) / seconds;
                    last_goodput_label_ = "RX file";
                }
                last_received_file_ = path;
            }
            goodput_bps = last_effective_goodput_bps_;
            goodput_is_rx = last_goodput_label_ == "RX file";
        }

        std::string msg;
        if (success) {
            char fields[512];
            std::snprintf(fields, sizeof(fields),
                          "{\"direction\":\"rx\",\"path\":\"%s\",\"bytes\":%u,"
                          "\"seconds\":%.1f,\"success\":true}",
                          ultra::diagnostics::jsonEscape(path).c_str(),
                          file_bytes,
                          seconds);
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "protocol", "file.transfer", fields);
            char buf[360];
            if (goodput_is_rx && goodput_bps > 0.0f) {
                snprintf(buf, sizeof(buf), "[FILE] Received %s (%u bytes, CRC ok, %.1fs, %.2f kbps)",
                         path.c_str(), file_bytes, seconds, goodput_bps / 1000.0f);
            } else {
                snprintf(buf, sizeof(buf), "[FILE] Received %s (%u bytes, CRC ok, %.1fs)",
                         path.c_str(), file_bytes, seconds);
            }
            msg = buf;
            const std::string type = ultra::protocol::executableFileType(path);
            if (!type.empty()) {
                msg += " - " + type + " is an executable or script type: the sender is not "
                       "authenticated (callsigns can be faked); it was saved quarantined and is "
                       "never opened by the modem";
            }
        } else if (error == "Transfer cancelled") {
            beginFileCancelAudioDrain("peer sender cancel");
            msg = "[FILE] Transfer cancelled";
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "protocol", "file.transfer",
                "{\"direction\":\"rx\",\"success\":false,\"error\":\"cancelled\"}");
        } else {
            msg = error.empty() ? "[FILE] Receive failed" : "[FILE] Receive failed: " + error;
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "protocol", "file.transfer",
                "{\"direction\":\"rx\",\"success\":false,\"error\":\"receive_failed\"}");
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "fault", "fault.triggered",
                "{\"reason\":\"file_receive_failed\",\"policy\":\"emit_only\"}");
        }
        appendRxLogLine(msg);
    });

    protocol_.setFileSentCallback([this](bool success, const std::string& error) {
        // Request only, never call protocol_ from here. This callback runs under
        // ProtocolEngineMutex, and successful sender completion proves the final file ACK
        // was consumed before the scripted caller tears down the QSO.
        if (success && options_.disconnect_on_file_done && scenario_active_) {
            file_done_disconnect_pending_.store(true, std::memory_order_relaxed);
        }
        float seconds = 0.0f;
        float goodput_bps = 0.0f;
        bool goodput_is_tx = false;
        uint32_t tx_bytes = 0;
        std::string tx_path;
        {
            std::lock_guard<std::mutex> lock(file_stats_mutex_);
            last_progress_milestone_ = 0;  // Reset for next transfer
            rx_transfer_clock_armed_ = false;  // re-arm RX clock on the next incoming burst
            seconds = std::chrono::duration<float>(std::chrono::steady_clock::now() -
                                                   file_transfer_start_time_).count();
            tx_bytes = pending_file_tx_payload_bytes_;
            tx_path = pending_file_tx_path_;
            if (success && seconds > 0.0f && tx_bytes > 0) {
                last_effective_goodput_bps_ = (8.0f * static_cast<float>(tx_bytes)) / seconds;
                last_goodput_label_ = "TX file";
            }
            goodput_bps = last_effective_goodput_bps_;
            goodput_is_tx = last_goodput_label_ == "TX file";
            pending_file_tx_payload_bytes_ = 0;
            pending_file_tx_path_.clear();
        }

        std::string msg;
        if (success) {
            char fields[512];
            std::snprintf(fields, sizeof(fields),
                          "{\"direction\":\"tx\",\"path\":\"%s\",\"bytes\":%u,"
                          "\"seconds\":%.1f,\"success\":true}",
                          ultra::diagnostics::jsonEscape(tx_path).c_str(),
                          tx_bytes,
                          seconds);
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "protocol", "file.transfer", fields);
            char buf[196];
            if (goodput_is_tx && goodput_bps > 0.0f) {
                snprintf(buf, sizeof(buf), "[FILE] Transfer complete (%.1fs, %.2f kbps)",
                         seconds, goodput_bps / 1000.0f);
            } else {
                snprintf(buf, sizeof(buf), "[FILE] Transfer complete (%.1fs)", seconds);
            }
            msg = buf;
        } else if (error == "Transfer cancelled") {
            msg = "[FILE] Transfer cancelled";
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "protocol", "file.transfer",
                "{\"direction\":\"tx\",\"success\":false,\"error\":\"cancelled\"}");
        } else {
            msg = "[FILE] Transfer failed: " + error;
            const std::string fields =
                std::string("{\"direction\":\"tx\",\"success\":false,\"error\":\"") +
                ultra::diagnostics::jsonEscape(error) + "\"}";
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "protocol", "file.transfer", fields.c_str());
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "fault", "fault.triggered",
                "{\"reason\":\"file_transfer_failed\",\"policy\":\"emit_only\"}");
        }
        appendRxLogLine(msg);
    });

    // Set receive directory from settings (defaults to Downloads folder)
    protocol_.setReceiveDirectory(settings_.getReceiveDirectory());
    monitor_window_.setSaveDirectory(settings_.getReceiveDirectory());  // Monitor: Save log, files
    monitor_window_.setAutoSave(settings_.monitor_auto_save_files);
    monitor_window_.setAutoView(options_.monitor_auto_view);
    monitor_window_.setAutoSaveChangedCallback([this](bool on) {
        settings_.monitor_auto_save_files = on;
        settings_.save();
    });

    // Configure waterfall display
    if (waterfall_) {
        waterfall_->setSampleRate(48000.0f);
        waterfall_->setFrequencyRange(0.0f, 3000.0f);
        waterfall_->setDynamicRange(-60.0f, 0.0f);
    }

    // Settings window callbacks
    settings_window_.setCallsignChangedCallback([this](const std::string& call) {
        protocol_.setLocalCallsign(call);
        modem_.setLogPrefix(call);
        modem_.setLocalCallsign(call);
        settings_.save();
    });

    settings_window_.setAudioResetCallback([this]() {
        releasePtt("audio_reset");
        closePtt();
        if (radio_rx_enabled_) {
            stopRadioRx();
        }
        audio_.stopPlayback();
        audio_.stopCapture();
        audio_.closeInput();
        audio_.closeOutput();
        audio_.shutdown();
        audio_initialized_ = false;

        initAudio();
        if (audio_initialized_) {
            startRadioRx();
        }
    });

    settings_window_.setClosedCallback([this]() {
        settings_.save();
        releasePtt("settings_closed");
        closePtt();

        if (radio_rx_enabled_) {
            stopRadioRx();
        }
        audio_.stopPlayback();
        audio_.stopCapture();
        audio_.closeInput();
        audio_.closeOutput();

        if (audio_initialized_) {
            startRadioRx();
        }
    });

    settings_window_.setFilterChangedCallback([this](bool enabled, float center, float bw, int taps) {
        FilterConfig filter_config;
        filter_config.enabled = enabled;
        filter_config.center_freq = center;
        filter_config.bandwidth = bw;
        filter_config.taps = taps;
        modem_.setFilterConfig(filter_config);
        settings_.save();
    });

    settings_window_.setPaprReductionChangedCallback([this](bool enabled) {
        modem_.setPaprReductionEnabled(enabled);
        settings_.save();
    });

    settings_window_.setAskBeforeAcceptChangedCallback([this](bool) {
        applyCallAcceptance();
        settings_.save();
    });

    settings_window_.setReceiveDirChangedCallback([this](const std::string& dir) {
        protocol_.setReceiveDirectory(dir);
        monitor_window_.setSaveDirectory(dir);
        settings_.save();
    });

    settings_window_.setExpertSettingsChangedCallback([this](uint8_t waveform, uint8_t modulation, uint8_t code_rate) {
        // Apply forced settings to protocol (used on next connect)
        protocol_.setPreferredMode(static_cast<protocol::WaveformMode>(waveform));
        protocol_.setForcedModulation(static_cast<Modulation>(modulation));
        protocol_.setForcedCodeRate(static_cast<CodeRate>(code_rate));
        // Switch encoder chirps to narrowband when OFDM_NARROW is forced
        modem_.setNarrowbandControl(waveform == static_cast<uint8_t>(protocol::WaveformMode::OFDM_NARROW));
        settings_.save();
    });

    settings_window_.setPttTestCallback([this](const AppSettings& snapshot) {
        return testPtt(snapshot);
    });
    settings_window_.setCatTestCallback([this](const AppSettings& snapshot) {
        return testCat(snapshot);
    });

    // Apply initial expert settings from loaded config
    // FLOOR-PROBE override (test/diag, FORCE bucket): ULTRA_FORCE_WAVEFORM pins the REQUESTED
    // data waveform into the CONNECT so negotiation honors it BELOW the auto entry-SNR — where
    // the ladder would otherwise drop to MC-DPSK. Pairs with ULTRA_FORCE_DATA_MOD/RATE (which
    // only force the mod/rate, not the mode). Both stations read the same env. NOT production.
    uint8_t forced_wf = settings_.forced_waveform;
    if (const char* fw = std::getenv("ULTRA_FORCE_WAVEFORM")) {
        const std::string s(fw);
        if      (s == "OFDM_CHIRP")  forced_wf = static_cast<uint8_t>(protocol::WaveformMode::OFDM_CHIRP);
        else if (s == "OFDM_NARROW") forced_wf = static_cast<uint8_t>(protocol::WaveformMode::OFDM_NARROW);
        else if (s == "MC_DPSK")     forced_wf = static_cast<uint8_t>(protocol::WaveformMode::MC_DPSK);
    }
    protocol_.setPreferredMode(static_cast<protocol::WaveformMode>(forced_wf));
    protocol_.setForcedModulation(static_cast<Modulation>(settings_.forced_modulation));
    protocol_.setForcedCodeRate(static_cast<CodeRate>(settings_.forced_code_rate));
    modem_.setNarrowbandControl(forced_wf == static_cast<uint8_t>(protocol::WaveformMode::OFDM_NARROW));

    // Apply initial filter settings from loaded config
    FilterConfig initial_filter;
    initial_filter.enabled = settings_.filter_enabled;
    initial_filter.center_freq = settings_.filter_center;
    initial_filter.bandwidth = settings_.filter_bandwidth;
    initial_filter.taps = settings_.filter_taps;
    modem_.setFilterConfig(initial_filter);
    modem_.setPaprReductionEnabled(settings_.papr_reduction_enabled);
    applyCallAcceptance();

    if (simulation_enabled_) {
        initOtaAudio();
    }

    // Auto-initialize audio on startup unless safe-startup mode is requested.
    // This avoids crashing on fragile audio stacks during process bring-up.
    if (!options_.safe_startup && !simulation_enabled_) {
        initAudio();
        if (audio_initialized_) {
            deferred_radio_rx_start_pending_ = true;
            uint32_t now_ms = SDL_GetTicks();
            deferred_radio_rx_start_deadline_ms_ = now_ms;
            deferred_radio_rx_start_timeout_ms_ = now_ms + 3000;
            deferred_radio_rx_start_attempts_ = 0;
            guiLog("Startup audio stage 1/2 complete: core ready, starting RX capture ASAP (timeout=3000ms)");
        }
    } else if (!simulation_enabled_) {
        guiLog("Safe startup enabled: deferred audio/simulator initialization");
        deferred_audio_auto_init_pending_ = true;
        deferred_audio_auto_init_deadline_ms_ = SDL_GetTicks() + 300;
        deferred_audio_auto_init_attempts_ = 0;
        deferred_audio_wait_logged_ = false;
    } else {
        guiLog("OTASim mode enabled: SDL audio device initialization skipped");
    }
}

App::~App() {
    releasePtt("app_shutdown");
    closePtt();

    stopOtaAudio();

    drainOperatorEvents(true);
    logOperatorEventStats("shutdown");

    // The monitor learns into the callbook on its own thread: stopped first, then the last write.
    if (monitor_) monitor_->requestStop();
    monitor_.reset();
    monitor_retiring_.reset();
    callbook_writer_.flush();

    settings_.save();
    audio_.shutdown();

    // Write recording to file if -rec was enabled
    if (options_.record_audio) {
        writeRecordingToFile();
    }
    ultra::diagnostics::DiagnosticsRecorder::instance().stop();
}

void App::writeRecordingToFile() {
    const std::string base = trimF32Extension(options_.record_path);
    bool wrote_any = false;

    if (!recorded_tx_samples_.empty()) {
        const std::string path = base + "_tx.f32";
        if (writeF32File(path, recorded_tx_samples_)) {
            guiLog("Recording saved: %s (%zu samples, %.1f seconds)",
                   path.c_str(),
                   recorded_tx_samples_.size(),
                   recorded_tx_samples_.size() / 48000.0f);
            wrote_any = true;
        } else {
            guiLog("ERROR: Failed to save TX recording to %s", path.c_str());
        }
    }

    if (!recorded_rx_samples_.empty()) {
        const std::string path = base + "_rx.f32";
        if (writeF32File(path, recorded_rx_samples_)) {
            guiLog("Recording saved: %s (%zu samples, %.1f seconds)",
                   path.c_str(),
                   recorded_rx_samples_.size(),
                   recorded_rx_samples_.size() / 48000.0f);
            wrote_any = true;
        } else {
            guiLog("ERROR: Failed to save RX recording to %s", path.c_str());
        }
    }

    if (!wrote_any) {
        guiLog("Recording skipped: no captured samples");
    }
}

void App::initOtaAudio() {
    if (ota_audio_) {
        return;
    }

    OtaAudioBackendConfig config;
    config.grpc_target = options_.ota_host;
    config.udp_target = options_.ota_udp_host;
    config.token = options_.token;
    config.station_id = options_.station_id;
    config.session_id = options_.session_id.empty() ? "lobby" : options_.session_id;

    ota_audio_ = std::make_unique<OtaAudioBackend>();
    std::string error;
    if (!ota_audio_->start(std::move(config), &error)) {
        guiLog("OTASim: start failed: %s", error.c_str());
        appendRxLogLine("[OTASIM] Disconnected: " + error);
        ota_audio_.reset();
        return;
    }

    appendRxLogLine("[OTASIM] Connecting to " + options_.ota_host +
                    " as " + options_.station_id +
                    " in session " + (options_.session_id.empty() ? "lobby" : options_.session_id));

    if (options_.monitor_audio && ota_monitor_device_id_ == 0) {
        SDL_AudioSpec want{};
        SDL_AudioSpec have{};
        want.freq = 48000;
        want.format = AUDIO_F32SYS;
        want.channels = 1;
        want.samples = 2048;
        want.callback = nullptr;
        const char* device_name = options_.monitor_device.empty()
            ? nullptr
            : options_.monitor_device.c_str();
        SDL_AudioDeviceID dev = SDL_OpenAudioDevice(device_name, 0, &want, &have, 0);
        if (dev == 0) {
            guiLog("OTASim monitor: SDL_OpenAudioDevice failed: %s", SDL_GetError());
            appendRxLogLine(std::string("[OTASIM] Monitor unavailable: ") + SDL_GetError());
        } else {
            ota_monitor_device_id_ = dev;
            SDL_PauseAudioDevice(dev, 0);
            guiLog("OTASim monitor: playing RX through SDL device '%s'",
                   device_name ? device_name : "(default)");
            appendRxLogLine(std::string("[OTASIM] Monitor: ") +
                            (device_name ? device_name : "(default output)"));
        }
    }
}

void App::stopOtaAudio() {
    if (ota_monitor_device_id_ != 0) {
        SDL_CloseAudioDevice(ota_monitor_device_id_);
        ota_monitor_device_id_ = 0;
    }
    if (ota_audio_) {
        ota_audio_->close();
        ota_audio_.reset();
    }
}

void App::beginFileCancelAudioDrain(const char* reason) {
    file_cancel_audio_drain_active_ = true;
    file_cancel_audio_drain_until_ =
        std::chrono::steady_clock::now() +
        std::chrono::milliseconds(kFileCancelAudioDrainMs);
    modem_.clearRxBuffer();
    guiLog("FILE_CANCEL: RX audio drain armed for %ums (%s)",
           kFileCancelAudioDrainMs,
           reason ? reason : "cancel");
}

bool App::isFileCancelAudioDrainActive() {
    if (!file_cancel_audio_drain_active_) {
        return false;
    }

    if (std::chrono::steady_clock::now() < file_cancel_audio_drain_until_) {
        return true;
    }

    file_cancel_audio_drain_active_ = false;
    modem_.clearRxBuffer();
    modem_.expectFullOFDMAnchorOnce();
    guiLog("FILE_CANCEL: RX audio drain complete; receiver resynchronized");
    return false;
}

void App::cancelActiveFileTransfer() {
    bool receiving_file = false;
    if (protocol_.isFileTransferInProgress()) {
        const auto progress = protocol_.getFileProgress();
        receiving_file = !progress.is_sending;
    }
    if (receiving_file) {
        beginFileCancelAudioDrain("local receiver cancel");
    }
    protocol_.cancelFileTransfer();
}

void App::feedReceiver(const std::vector<float>& samples) {
    if (monitor_) {
        monitor_->pushAudio(samples);  // lock-free; the monitor's thread decodes
        return;
    }
    modem_.feedAudio(samples);
    if (modem_.isSynchronousMode()) {
        modem_.processRxBuffer();
    }
}

bool App::refuseTxWhileMonitoring(const char* what) {
    if (!monitoring_.load(std::memory_order_acquire)) {
        return false;
    }
    // Nothing in the station should try (the protocol hears nothing and answers nothing while
    // monitoring): a refusal here is a bug, counted and logged, never an emission.
    monitor_tx_refused_.fetch_add(1, std::memory_order_relaxed);
    guiLog("[monitor] TX refused while monitoring (%s): a monitor never keys",
           what ? what : "TX");
    return true;
}

bool App::setMonitorMode(bool on) {
    if (on == static_cast<bool>(monitor_)) {
        return true;
    }
    if (on) {
        const auto state = protocol_.getState();
        if (state != protocol::ConnectionState::DISCONNECTED) {
            appendRxLogLine("[monitor] Monitor refused: a call or session is in progress - "
                            "disconnect first");
            guiLog("[monitor] Monitor mode refused: connection state %d",
                   static_cast<int>(state));
            return false;
        }
        // From here every TX path refuses; nothing queued or deferred may still go out.
        monitoring_.store(true, std::memory_order_release);
        deferred_tx_.clear();
        audio_.clearTxQueue();
        tx_in_progress_ = false;
        releasePtt("monitor_on");
        // The protocol answers nothing (it also hears nothing: the audio goes to the monitor).
        protocol_.setAutoAccept(false);
        protocol_.setAnswerCalls(false);
        protocol_.dropParkedCall();
        {
            std::lock_guard<std::mutex> lock(rx_log_mutex_);
            pending_incoming_call_.clear();
        }
        MonitorRunner::Options monitor_options;
        monitor_options.callbook = callbook_;
        monitor_ = std::make_unique<MonitorRunner>(monitor_options);
        show_monitor_window_ = true;
        appendRxLogLine("[monitor] Monitor ON: decoding every station heard; this station "
                        "answers nothing and never transmits");
        guiLog("[monitor] Monitor mode ON");
        return true;
    }
    // Off: the monitor's thread is asked to stop and released by a later frame once it has (the
    // render loop never waits on it); the station's receiver starts again on fresh audio.
    monitor_->requestStop();
    monitor_retiring_ = std::move(monitor_);
    modem_.clearRxBuffer();
    applyCallAcceptance();
    protocol_.setAnswerCalls(true);
    monitoring_.store(false, std::memory_order_release);
    appendRxLogLine("[monitor] Monitor OFF: this station answers calls again");
    guiLog("[monitor] Monitor mode OFF (%llu TX attempt(s) refused while on)",
           static_cast<unsigned long long>(monitor_tx_refused_.load()));
    return true;
}

void App::pollMonitor() {
    if (options_.monitor && !monitor_option_applied_) {
        monitor_option_applied_ = true;
        setMonitorMode(true);
    }
    if (monitor_retiring_ && monitor_retiring_->finished()) {
        monitor_retiring_.reset();
    }
    if (!monitor_) {
        return;
    }
    // The queue bounds the work (MonitorRunner::Options::event_capacity); taking it all keeps it
    // from dropping.
    MonitorEvent ev;
    while (monitor_->popEvent(ev)) {
        switch (ev.kind) {
            case MonitorEvent::Kind::SessionStart:
            case MonitorEvent::Kind::SessionEnd:
            case MonitorEvent::Kind::Identified:
            case MonitorEvent::Kind::Message:
            case MonitorEvent::Kind::Binary:
                guiLog("[monitor] %s", ev.summary.c_str());
                break;
            case MonitorEvent::Kind::FileProgress:
                // Its final state (CRC OK, CRC FAIL, incomplete), not every step of its progress.
                if (ev.file_state != MonitorEvent::FileState::Receiving) {
                    guiLog("[monitor] %s", ev.summary.c_str());
                }
                break;
            default:
                break;
        }
        monitor_window_.addEvent(ev);
    }
}

void App::beginSimRadioTurnaround() {
    // The radio path at each transmission: audio_.setRxKeyed(true) - the capture runs on and
    // delivers zeros until the release.
    if (!sim_rx_paused_) {
        sim_rx_paused_at_ = std::chrono::steady_clock::now();
        LOG_MODEM(INFO, "Radio path: receiver keyed for TX (zeros until the release)");
    }
    sim_rx_paused_ = true;
    sim_rx_resume_armed_ = false;  // a transmission queued before the release re-arms it
}

void App::armSimRadioCaptureRestart() {
    // The radio path releases the receiver when the transmit queue is empty - the last sample
    // handed to the sound card, the air end less the device's latency - and, when PTT keys the
    // radio, after the PTT tail (releasePtt); the audio engine then holds the zeros for the
    // receiver's recovery (AudioEngine::receiveRecoveryMs). Here: the transmission's estimated air
    // end (tx_end_time_ without its margin) plus the tail and that hold.
    const bool ptt_keyed = pttConfigFromSettings(settings_).mode != ptt::PttMode::None;
    sim_rx_resume_at_ = tx_end_time_ - kKeyedTailMargin +
                        std::chrono::milliseconds(ptt_keyed ? std::max(0, settings_.tx_tail_ms) : 0) +
                        std::chrono::milliseconds(audio_.receiveRecoveryMs());
    sim_rx_resume_armed_ = true;
}

void App::pollOtaRx() {
    if (!ota_audio_) {
        return;
    }

    // --radio-path: capture restarts at the time armSimRadioCaptureRestart set (a transmission
    // that failed to queue armed none: restarted once nothing is keyed).
    if (sim_rx_paused_) {
        const auto now = std::chrono::steady_clock::now();
        if (!sim_rx_resume_armed_ && !tx_in_progress_.load()) {
            sim_rx_resume_at_ = now;
            sim_rx_resume_armed_ = true;
        }
        if (sim_rx_resume_armed_ && now >= sim_rx_resume_at_) {
            sim_rx_paused_ = false;
            sim_rx_resume_armed_ = false;
            LOG_MODEM(INFO, "Radio path: receiver released after %lld ms (%zu samples fed as zeros)",
                      static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                                 now - sim_rx_paused_at_)
                                                 .count()),
                      sim_rx_dropped_samples_);
            sim_rx_dropped_samples_ = 0;
        }
    }

    // Shared OTASim RX drain — the SAME discipline the headless ultra_tnc uses
    // (ultra::otasim_client::drainOtaRx): drain only real samples, never fabricate
    // filler. GUI-specific per-chunk work (record, waterfall, monitor) lives in the
    // consumer below; the drain loop itself is shared so it cannot drift.
    ultra::otasim_client::drainOtaRx(*ota_audio_, [this](const std::vector<float>& samples) {
        if (sim_rx_paused_) {
            // A keyed receiver: zeros at the sample clock (AudioEngine::setRxKeyed).
            sim_rx_dropped_samples_ += samples.size();
            const std::vector<float> keyed(samples.size(), 0.0f);
            if (recording_enabled_) {
                recorded_rx_samples_.insert(recorded_rx_samples_.end(), keyed.begin(), keyed.end());
            }
            if (!isFileCancelAudioDrainActive()) feedReceiver(keyed);
            return;
        }
        if (recording_enabled_) {
            recorded_rx_samples_.insert(recorded_rx_samples_.end(), samples.begin(), samples.end());
        }
        if (isFileCancelAudioDrainActive()) {
            return;  // drain the medium but don't feed the modem during a cancel
        }
        feedReceiver(samples);
        if (waterfall_) {
            waterfall_->addSamples(samples.data(), samples.size());
        }
        if (ota_monitor_device_id_ != 0) {
            // ~500ms cap at 48kHz mono float = 24000 samples = 96000 bytes
            constexpr Uint32 kMaxQueueBytes = 96000;
            if (SDL_GetQueuedAudioSize(ota_monitor_device_id_) > kMaxQueueBytes) {
                SDL_ClearQueuedAudio(ota_monitor_device_id_);
            }
            SDL_QueueAudio(ota_monitor_device_id_,
                           samples.data(),
                           static_cast<Uint32>(samples.size() * sizeof(float)));
        }
    });
}

void App::initAudio() {
    if (audio_initialized_) return;

    if (!audio_.initialize()) {
        return;
    }

    refreshAudioDeviceLists();
    audio_initialized_ = true;
}

void App::refreshAudioDeviceLists() {
    // Lists include the "Default" pseudo-entry, so the device counts are size() - 1.
    input_devices_ = audio_.getInputDevices();
    output_devices_ = audio_.getOutputDevices();

    // Populate settings window device lists
    settings_window_.input_devices = input_devices_;
    settings_window_.output_devices = output_devices_;
    guiLog("Audio devices: %zu recording, %zu playback",
           input_devices_.size() - 1, output_devices_.size() - 1);
}

void App::pollRxDeviceArrival() {
    if (!radio_rx_waiting_for_device_ || radio_rx_enabled_ ||
        simulation_enabled_ || !audio_initialized_) {
        return;
    }
    // SDL_GetNumAudioDevices reads SDL's hotplug-maintained list; once a second is plenty for
    // an operator plugging in a cable.
    const uint32_t now_ms = SDL_GetTicks();
    if (radio_rx_device_probe_ms_ != 0 && now_ms - radio_rx_device_probe_ms_ < 1000) {
        return;
    }
    radio_rx_device_probe_ms_ = now_ms;
    if (audio_.liveDeviceCount(true) == 0) {
        return;
    }
    guiLog("Recording device connected; starting RX capture");
    refreshAudioDeviceLists();
    // On failure startRadioRx() re-arms the wait only if the endpoint vanished again; a device
    // that is present but fails to open is left to the operator (Start RX), not retried here.
    startRadioRx();
}

void App::enqueueOperatorEvent(OperatorEvent event) {
    const bool critical = event.kind != OperatorEventKind::LogLine;
    std::unique_lock<std::mutex> lock(operator_event_mutex_, std::defer_lock);
    if (critical) {
        // Protocol callbacks are emitted after ProtocolEngine releases its mutex.
        // A received application message or terminal TX result can therefore wait
        // briefly for the GUI queue without deadlocking the modem. Never lose an
        // ACKed message merely because the render thread was draining events.
        lock.lock();
    } else {
        if (!lock.try_lock()) {
            operator_events_dropped_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
    }

    if (operator_event_queue_.size() >= operator_event_queue_limit_) {
        const auto disposable = std::find_if(
            operator_event_queue_.begin(), operator_event_queue_.end(),
            [](const OperatorEvent& queued) {
                return queued.kind == OperatorEventKind::LogLine;
            });
        if (disposable != operator_event_queue_.end()) {
            operator_event_queue_.erase(disposable);
            operator_events_dropped_.fetch_add(1, std::memory_order_relaxed);
        } else if (!critical) {
            // A diagnostic line must never evict a message/status event. Critical
            // bursts are intentionally allowed to exceed the soft display limit
            // until the next GUI drain; their volume is protocol-bounded.
            operator_events_dropped_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
    }
    operator_event_queue_.push_back(std::move(event));
}

void App::enqueueOperatorLogLine(std::string line) {
    operator_events_log_lines_.fetch_add(1, std::memory_order_relaxed);
    OperatorEvent event;
    event.kind = OperatorEventKind::LogLine;
    event.line = std::move(line);
    enqueueOperatorEvent(std::move(event));
}

void App::enqueueMessageReceived(std::string from, std::string text) {
    operator_events_rx_messages_.fetch_add(1, std::memory_order_relaxed);
    OperatorEvent event;
    event.kind = OperatorEventKind::MessageReceived;
    event.from = std::move(from);
    event.text = std::move(text);
    enqueueOperatorEvent(std::move(event));
}

void App::enqueueMessageTxStatus(protocol::ProtocolEngine::MessageTxStatusEvent event_status) {
    switch (event_status.status) {
        case protocol::ProtocolEngine::MessageTxStatus::SUBMITTED:
            operator_events_tx_submitted_.fetch_add(1, std::memory_order_relaxed);
            break;
        case protocol::ProtocolEngine::MessageTxStatus::DELIVERED:
            operator_events_tx_delivered_.fetch_add(1, std::memory_order_relaxed);
            if (!options_.auto_send_message.empty() &&
                event_status.text.rfind(options_.auto_send_message, 0) == 0) {
                scenario_messages_delivered_.fetch_add(1, std::memory_order_relaxed);
            }
            if (!options_.auto_reply_message.empty() &&
                event_status.text == options_.auto_reply_message) {
                scenario_reply_delivered_.store(true, std::memory_order_relaxed);
            }
            break;
        case protocol::ProtocolEngine::MessageTxStatus::FAILED:
            operator_events_tx_failed_.fetch_add(1, std::memory_order_relaxed);
            break;
    }
    OperatorEvent event;
    event.kind = OperatorEventKind::MessageTxStatus;
    event.tx_status = std::move(event_status);
    enqueueOperatorEvent(std::move(event));
}

void App::appendRxLogLine(const std::string& msg) {
    enqueueOperatorLogLine(msg);
}

void App::appendRxLogLineNow(const std::string& msg) {
    // Every operator line can carry text off the air (a message, a callsign, a file name): shown
    // through the display escape - controls, bidi and format characters visible as escapes, the
    // message's line breaks kept (INV-OFFAIR-001).
    const std::string line = timestampOperatorLine(ultra::displaySafeText(msg));
    {
        std::lock_guard<std::mutex> lock(rx_log_mutex_);
        rx_log_.push_back(line);
        while (rx_log_.size() > MAX_RX_LOG) {
            rx_log_.pop_front();
        }
    }
    // Mirror every operator-visible Message Log line into the GUI log file so
    // the log file is a strict superset of the on-screen message box (lines like
    // [MESSAGE], [FILE], [RX ...] and status notifications included).
    if (!operator_log_file_suppressed_) {
        guiLog("%s", line.c_str());
    }
}

void App::drainOperatorEvents(bool flush_all) {
    const size_t drain_limit = flush_all
        ? static_cast<size_t>(-1)
        : operator_event_drain_limit_;
    if (drain_limit == 0) {
        return;
    }

    std::deque<OperatorEvent> batch;
    {
        std::lock_guard<std::mutex> lock(operator_event_mutex_);
        const size_t count = std::min(drain_limit, operator_event_queue_.size());
        for (size_t i = 0; i < count; ++i) {
            batch.push_back(std::move(operator_event_queue_.front()));
            operator_event_queue_.pop_front();
        }
    }

    for (const auto& event : batch) {
        switch (event.kind) {
            case OperatorEventKind::LogLine:
                appendRxLogLineNow(event.line);
                break;
            case OperatorEventKind::MessageReceived:
                appendRxLogLineNow("[RX " + ultra::displaySafeCallsign(event.from) + "] " + event.text);
                // Scripted bidirectional test: a responder configured with
                // --auto-reply-message sends ONE reply after the configured number
                // of application messages. The default threshold remains one.
                // Submission is retried from tickScenario() until Connection accepts it;
                // only then is scenario_reply_sent_ latched. This also exercises the
                // half-duplex turn reversal (the peer must yield TURNOVER).
                if (scenario_active_ && !options_.auto_reply_message.empty() &&
                    !scenario_reply_sent_) {
                    ++scenario_reply_inbound_received_;
                    const int expected = std::max(1, options_.auto_reply_after_messages);
                    guiLog("[scenario] auto-reply inbound %d/%d from %s",
                           scenario_reply_inbound_received_, expected,
                           event.from.empty() ? "peer" : event.from.c_str());
                    if (scenario_reply_inbound_received_ == expected &&
                        !scenario_reply_pending_) {
                        scenario_reply_pending_ = true;
                        guiLog("[scenario] auto-reply threshold reached (%d/%d); scheduling %zu-byte reply",
                               scenario_reply_inbound_received_, expected,
                               options_.auto_reply_message.size());
                    } else if (scenario_reply_inbound_received_ > expected) {
                        guiLog("[scenario] auto-reply received unexpected extra inbound message (%d > %d) before reply submission",
                               scenario_reply_inbound_received_, expected);
                    }
                }
                break;
            case OperatorEventKind::MessageTxStatus:
                switch (event.tx_status.status) {
                    case protocol::ProtocolEngine::MessageTxStatus::SUBMITTED:
                        appendRxLogLineNow("TX #" + std::to_string(event.tx_status.first_seq) +
                                           " -> " +
                                           (event.tx_status.remote_call.empty()
                                                ? std::string("peer")
                                                : ultra::displaySafeCallsign(event.tx_status.remote_call)) +
                                           ": " + event.tx_status.text);
                        break;
                    case protocol::ProtocolEngine::MessageTxStatus::DELIVERED: {
                        char line[96];
                        snprintf(line, sizeof(line), "OK #%u delivered (%.1fs)",
                                 event.tx_status.first_seq,
                                 event.tx_status.elapsed_ms / 1000.0);
                        appendRxLogLineNow(line);
                        break;
                    }
                    case protocol::ProtocolEngine::MessageTxStatus::FAILED: {
                        if (event.tx_status.sequence_valid) {
                            appendRxLogLineNow(
                                "FAIL #" + std::to_string(event.tx_status.first_seq) +
                                " failed");
                        } else {
                            appendRxLogLineNow(
                                "FAIL before wire submission");
                        }
                        break;
                    }
                }
                break;
        }
    }
}

void App::logOperatorEventStats(const char* reason) {
    uint64_t queued = 0;
    {
        std::lock_guard<std::mutex> lock(operator_event_mutex_);
        queued = operator_event_queue_.size();
    }
    guiLog("OPERATOR_EVENT_STATS reason=%s log_lines=%llu rx_messages=%llu tx_submitted=%llu "
           "tx_delivered=%llu tx_failed=%llu dropped=%llu queued=%llu suppress_file=%d "
           "drain_limit=%zu queue_limit=%zu max=%zu",
           reason ? reason : "n/a",
           static_cast<unsigned long long>(operator_events_log_lines_.load(std::memory_order_relaxed)),
           static_cast<unsigned long long>(operator_events_rx_messages_.load(std::memory_order_relaxed)),
           static_cast<unsigned long long>(operator_events_tx_submitted_.load(std::memory_order_relaxed)),
           static_cast<unsigned long long>(operator_events_tx_delivered_.load(std::memory_order_relaxed)),
           static_cast<unsigned long long>(operator_events_tx_failed_.load(std::memory_order_relaxed)),
           static_cast<unsigned long long>(operator_events_dropped_.load(std::memory_order_relaxed)),
           static_cast<unsigned long long>(queued),
           operator_log_file_suppressed_ ? 1 : 0,
           operator_event_drain_limit_,
           operator_event_queue_limit_,
           MAX_OPERATOR_EVENTS);
}

bool App::startFileSend(const std::string& file_path, const std::string& success_log) {
    const uint32_t file_bytes = safeFileSizeBytes(file_path);
    {
        // Set before the send starts: its completion callback reads them on a decode thread.
        std::lock_guard<std::mutex> lock(file_stats_mutex_);
        last_progress_milestone_ = 0;
        file_transfer_start_time_ = std::chrono::steady_clock::now();
        pending_file_tx_payload_bytes_ = file_bytes;
        pending_file_tx_path_ = file_path;
    }
    if (protocol_.sendFile(file_path)) {
        appendRxLogLine(success_log);
        return true;
    }

    {
        std::lock_guard<std::mutex> lock(file_stats_mutex_);
        pending_file_tx_payload_bytes_ = 0;
        pending_file_tx_path_.clear();
    }
    appendRxLogLine("[FILE] Failed to start transfer");
    return false;
}

void App::startFileSendOrImageDialog(const std::string& file_path) {
    ImageFormat fmt = ImageFormat::Unknown;
    if (!sniffImageFormat(file_path, fmt)) {
        startFileSend(file_path, "[FILE] Sending: " + file_path);
        return;
    }

    ImageInfo info;
    if (!readImageInfo(file_path, info)) {
        appendRxLogLine("[IMAGE] Failed to read image info; sending original");
        startFileSend(file_path, "[FILE] Sending: " + file_path);
        return;
    }

    image_send_path_ = file_path;
    image_send_info_ = info;
    image_send_preset_ = 0;
    image_send_error_.clear();
    ImGui::OpenPopup("Send Image##image_send_modal");
}

void App::renderImageSendModal() {
    if (!ImGui::BeginPopupModal("Send Image##image_send_modal", nullptr,
                                ImGuiWindowFlags_AlwaysAutoResize)) {
        return;
    }

    struct Preset {
        const char* label;
        const char* details;
        int max_w;
        int max_h;
        int quality;
        uint64_t estimated_bytes;
        bool full_size;
    };

    const Preset presets[] = {
        {"Thumbnail", "320x240, JPEG q=70", 320, 240, 70, 10ull * 1024ull, false},
        {"Preview", "640x480, JPEG q=75", 640, 480, 75, 40ull * 1024ull, false},
        {"Full size", "as-is", 0, 0, 0, image_send_info_.file_size_bytes, true},
    };

    int bps = protocol_.getCurrentBitrate_bps();
    const bool fallback_bps = bps <= 0;
    if (fallback_bps) {
        bps = 1400;
    }

    ImGui::TextUnformatted("Send image");
    ImGui::Separator();
    ImGui::Text("Source: %dx%d %s, %s",
                image_send_info_.width,
                image_send_info_.height,
                imageFormatName(image_send_info_.format),
                formatByteCount(image_send_info_.file_size_bytes).c_str());
    ImGui::Spacing();

    for (int i = 0; i < 3; ++i) {
        const Preset& preset = presets[i];
        ImGui::PushID(i);
        ImGui::RadioButton(preset.label, &image_send_preset_, i);
        ImGui::SameLine();

        const std::string size_label =
            std::string(preset.full_size ? "" : "~") + formatByteCount(preset.estimated_bytes);
        std::string time_label = "~" + formatWireTime(preset.estimated_bytes, bps);
        if (fallback_bps) {
            time_label += " (R1/2 Good est)";
        }
        ImGui::TextDisabled("%s - %s %s",
                            preset.details,
                            size_label.c_str(),
                            time_label.c_str());
        ImGui::PopID();
    }

    if (!image_send_error_.empty()) {
        ImGui::Spacing();
        ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s",
                           image_send_error_.c_str());
    }

    ImGui::Separator();
    const bool can_confirm = protocol_.isConnected() && protocol_.isReadyToSend();
    ImGui::BeginDisabled(!can_confirm);
    if (ImGui::Button("Confirm", ImVec2(90, 0))) {
        const Preset& preset = presets[image_send_preset_];
        if (preset.full_size) {
            startFileSend(image_send_path_, "[FILE] Sending: " + image_send_path_);
            image_send_path_.clear();
            image_send_info_ = ImageInfo{};
            image_send_error_.clear();
            ImGui::CloseCurrentPopup();
        } else {
            std::string call(settings_.callsign, boundedCStringLen(settings_.callsign));
            for (char& ch : call) {
                const unsigned char c = static_cast<unsigned char>(ch);
                ch = std::isalnum(c) ? static_cast<char>(std::toupper(c)) : '_';
            }
            if (call.empty()) {
                call = "NOCALL";
            }

            const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            std::error_code ec;
            const std::filesystem::path tmp_dir = std::filesystem::temp_directory_path(ec);
            if (ec) {
                image_send_error_ = "failed to locate temp directory";
            } else {
                const std::filesystem::path dst =
                    tmp_dir / ("ultra_img_send_" + call + "_" +
                               std::to_string(now_ms) + ".jpg");
                std::string error;
                if (!resizeAndEncodeJPEG(image_send_path_, preset.max_w, preset.max_h,
                                         preset.quality, dst.string(), error)) {
                    image_send_error_ = error.empty() ? "failed to resize image" : error;
                } else {
                    ImageInfo resized_info;
                    const bool have_resized_info = readImageInfo(dst.string(), resized_info);
                    const uint64_t resized_bytes = have_resized_info
                        ? resized_info.file_size_bytes
                        : static_cast<uint64_t>(safeFileSizeBytes(dst.string()));
                    const int log_w = have_resized_info ? resized_info.width : preset.max_w;
                    const int log_h = have_resized_info ? resized_info.height : preset.max_h;
                    const std::string log =
                        "[IMAGE] Resized: " + std::to_string(log_w) + "x" +
                        std::to_string(log_h) + " " + formatByteCount(resized_bytes) +
                        " -> sending " + dst.string();
                    startFileSend(dst.string(), log);
                    image_send_path_.clear();
                    image_send_info_ = ImageInfo{};
                    image_send_error_.clear();
                    ImGui::CloseCurrentPopup();
                }
            }
        }
    }
    ImGui::EndDisabled();

    ImGui::SameLine();
    if (ImGui::Button("Cancel", ImVec2(90, 0))) {
        image_send_path_.clear();
        image_send_info_ = ImageInfo{};
        image_send_error_.clear();
        ImGui::CloseCurrentPopup();
    }

    ImGui::EndPopup();
}

std::deque<std::string> App::snapshotRxLog() const {
    std::lock_guard<std::mutex> lock(rx_log_mutex_);
    return rx_log_;
}

void App::clearRxLog() {
    std::lock_guard<std::mutex> lock(rx_log_mutex_);
    rx_log_.clear();
}

void App::renderDiagnosticsDialogs() {
    auto& recorder = ultra::diagnostics::DiagnosticsRecorder::instance();
    if (!recorder.hasAudioConsent() && !diagnostics_consent_popup_opened_) {
        ImGui::OpenPopup("ProjectUltra diagnostics audio consent");
        diagnostics_consent_popup_opened_ = true;
    }

    if (ImGui::BeginPopupModal("ProjectUltra diagnostics audio consent", nullptr,
                               ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextWrapped(
            "ProjectUltra can keep the last %d minutes of RX audio as lossless PCM "
            "for local field reports. RX audio may contain callsigns or third-party "
            "speech. No upload is performed by the app.",
            ultra::diagnostics::AudioRing::kDefaultWindowSeconds / 60);
        ImGui::Spacing();
        if (ImGui::Button("Enable RX Recording", ImVec2(180, 0))) {
            if (recorder.grantAudioConsent()) {
                appendRxLogLine("[DIAG] RX diagnostics recording enabled");
            } else {
                appendRxLogLine("[DIAG] Failed to save audio consent");
            }
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Not Now", ImVec2(110, 0))) {
            appendRxLogLine("[DIAG] RX diagnostics recording disabled until consent is granted");
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    if (diagnostics_report_popup_open_) {
        ImGui::OpenPopup("Create diagnostics report");
        diagnostics_report_popup_open_ = false;
    }
    if (ImGui::BeginPopupModal("Create diagnostics report", nullptr,
                               ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextWrapped(
            "Create a local report bundle with recent events, build provenance, "
            "redacted config, and consented RX audio.");
        ImGui::InputTextMultiline("Note", diagnostics_note_buffer_,
                                  sizeof(diagnostics_note_buffer_), ImVec2(420, 110));
        ImGui::Spacing();
        if (ImGui::Button("Create", ImVec2(120, 0))) {
            ultra::diagnostics::ReportOptions options;
            options.note = diagnostics_note_buffer_;
            auto report = recorder.freeze(ultra::diagnostics::FreezeReason::Manual, options);
            if (report.ok) {
                diagnostics_last_report_ = report.path.string();
                appendRxLogLine("[DIAG] Report created: " + diagnostics_last_report_);
            } else {
                appendRxLogLine("[DIAG] Report failed: " + report.error);
            }
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel", ImVec2(120, 0))) {
            ImGui::CloseCurrentPopup();
        }
        if (!diagnostics_last_report_.empty()) {
            ImGui::Separator();
            ImGui::TextWrapped("%s", diagnostics_last_report_.c_str());
        }
        ImGui::EndPopup();
    }

    if (diagnostics_debrief_popup_open_) {
        ImGui::OpenPopup("Session debrief");
        diagnostics_debrief_popup_open_ = false;
    }
    if (ImGui::BeginPopupModal("Session debrief", nullptr,
                               ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextWrapped("%s", diagnostics_last_summary_path_.c_str());
        ImGui::Separator();
        ImGui::BeginChild("DebriefText", ImVec2(620, 360), true);
        ImGui::TextWrapped("%s", diagnostics_last_summary_.c_str());
        ImGui::EndChild();
        ImGui::Spacing();
        ImGui::SetNextItemWidth(500);
        ImGui::InputText("Save path", diagnostics_debrief_save_path_,
                         sizeof(diagnostics_debrief_save_path_));
        if (ImGui::Button("Save debrief", ImVec2(140, 0))) {
            std::error_code ec;
            std::filesystem::copy_file(diagnostics_last_summary_path_,
                                       diagnostics_debrief_save_path_,
                                       std::filesystem::copy_options::overwrite_existing,
                                       ec);
            diagnostics_debrief_status_ = ec ? ("Save failed: " + ec.message())
                                             : "Debrief saved";
        }
        ImGui::SameLine();
        if (ImGui::Button("Create full report", ImVec2(160, 0))) {
            ultra::diagnostics::ReportOptions options;
            auto report = recorder.freeze(ultra::diagnostics::FreezeReason::Manual, options);
            if (report.ok) {
                diagnostics_last_report_ = report.path.string();
                diagnostics_debrief_status_ = "Report created: " + diagnostics_last_report_;
                appendRxLogLine("[DIAG] Report created: " + diagnostics_last_report_);
            } else {
                diagnostics_debrief_status_ = "Report failed: " + report.error;
                appendRxLogLine("[DIAG] Report failed: " + report.error);
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Close", ImVec2(100, 0))) {
            ImGui::CloseCurrentPopup();
        }
        if (!diagnostics_debrief_status_.empty()) {
            ImGui::Separator();
            ImGui::TextWrapped("%s", diagnostics_debrief_status_.c_str());
        }
        ImGui::EndPopup();
    }
}

void App::sendMessage() {
    const size_t text_len = boundedCStringLen(tx_text_buffer_);
    const bool scenario_drives_payload =
        !options_.auto_send_file.empty() ||
        !options_.auto_send_message.empty() ||
        !options_.auto_reply_message.empty() ||
        options_.auto_cancel_file_after_sec > 0;
    if (scenario_drives_payload || text_len == 0 || !protocol_.isConnected() ||
        protocol_.isFileTransferInProgress() || tx_in_progress_.load() ||
        protocol_.getTxBacklogBytes() != 0) {
        return;
    }

    const bool ready_now = protocol_.isReadyToSend();
    const std::string text(tx_text_buffer_, text_len);
    if (protocol_.sendMessage(text)) {
        if (!ready_now) {
            appendRxLogLine("[INFO] Message queued - waiting for DATA turn.");
        }
        // Preserve the operator's draft when submission is rejected. Clear it
        // only after Connection has accepted ownership of the message.
        tx_text_buffer_[0] = '\0';
    }
}

void App::render() {
    static bool first_render = true;
    render_frames_seen_++;

    // Process captured RX audio in the main thread.
    pollRadioRx();
    // Monitor mode: take what the monitor's thread decoded (never waits on it).
    pollMonitor();
    // Remembered callsigns learned since the last write: written on the writer's thread.
    callbook_writer_.saveIfDirty();

    // TX the decode thread asked for since the last frame, applied here in order (posted_tx_).
    drainPostedTx();
    // Carrier-sense TX gate: pollRadioRx() just refreshed the channel-busy detector,
    // so this is the right point to release any OFDM burst we deferred to avoid
    // transmitting over the peer (half-duplex collision avoidance).
    flushDeferredTxIfReady();

    // Safe-startup mode: auto-start audio shortly after first frames.
    // Keeps process bring-up lightweight while preserving "auto-listen" behavior.
    if (deferred_audio_auto_init_pending_ &&
        !simulation_enabled_ &&
        !audio_initialized_) {
        if (render_frames_seen_ < 6) {
            if (!deferred_audio_wait_logged_) {
                guiLog("Deferred audio guard: waiting for UI warm-up frames (%u/6)",
                       render_frames_seen_);
                deferred_audio_wait_logged_ = true;
            }
        } else {
            deferred_audio_wait_logged_ = false;
            uint32_t now_ms = SDL_GetTicks();
            if (now_ms >= deferred_audio_auto_init_deadline_ms_) {
                initAudio();
                if (audio_initialized_) {
                    deferred_radio_rx_start_pending_ = true;
                    deferred_radio_rx_start_deadline_ms_ = now_ms;
                    deferred_radio_rx_start_timeout_ms_ = now_ms + 3000;
                    deferred_radio_rx_start_attempts_ = 0;
                    guiLog("Deferred audio stage 1/2 complete: core ready, starting RX capture ASAP (timeout=3000ms)");
                    deferred_audio_auto_init_pending_ = false;
                } else {
                    deferred_audio_auto_init_attempts_++;
                    if (deferred_audio_auto_init_attempts_ >= 3) {
                        guiLog("Deferred audio auto-init failed after %d attempts, manual init required",
                               deferred_audio_auto_init_attempts_);
                        deferred_audio_auto_init_pending_ = false;
                    } else {
                        deferred_audio_auto_init_deadline_ms_ = now_ms + 700;
                        guiLog("Deferred audio auto-init retry %d/3 scheduled",
                               deferred_audio_auto_init_attempts_ + 1);
                    }
                }
            }
        }
    }

    // Stage 2: start RX capture only after playback is confirmed and warm.
    if (deferred_radio_rx_start_pending_ &&
        !simulation_enabled_ &&
        audio_initialized_) {
        uint32_t now_ms = SDL_GetTicks();
        if (now_ms >= deferred_radio_rx_start_deadline_ms_) {
            if (startRadioRx()) {
                guiLog("Deferred audio stage 2/2 complete: RX capture started");
                deferred_radio_rx_start_pending_ = false;
                deferred_radio_rx_start_attempts_ = 0;
            } else if (radio_rx_waiting_for_device_) {
                // No recording endpoint: retrying the open cannot help. pollRxDeviceArrival()
                // starts RX when one is connected.
                guiLog("Deferred audio stage 2/2: no recording device; waiting for one to be connected");
                deferred_radio_rx_start_pending_ = false;
                deferred_radio_rx_start_attempts_ = 0;
            } else {
                deferred_radio_rx_start_attempts_++;
                if (now_ms >= deferred_radio_rx_start_timeout_ms_) {
                    guiLog("Deferred audio stage 2/2 timeout after %d attempts (%ums); manual audio init required",
                           deferred_radio_rx_start_attempts_, 3000u);
                    deferred_radio_rx_start_pending_ = false;
                } else {
                    deferred_radio_rx_start_deadline_ms_ = now_ms + 100;
                    if (deferred_radio_rx_start_attempts_ == 1 ||
                        (deferred_radio_rx_start_attempts_ % 10) == 0) {
                        uint32_t remaining_ms = deferred_radio_rx_start_timeout_ms_ - now_ms;
                        guiLog("Deferred audio stage 2/2 waiting for RX readiness (attempt=%d, remaining=%ums)",
                               deferred_radio_rx_start_attempts_, remaining_ms);
                    }
                }
            }
        }
    }

    pollRxDeviceArrival();

    // === DEBUG: Test signal keys (F1-F7) ===
    if (ImGui::IsKeyPressed(ImGuiKey_F1)) {
        auto tone = modem_.generateTestTone(1.0f);
        if (!queueRealTxSamples(tone, "TEST tone")) {
            appendRxLogLine("[TEST] Failed to queue tone TX");
        } else {
            appendRxLogLine("[TEST] Sent 1500 Hz tone");
        }
    }
    if (ImGui::IsKeyPressed(ImGuiKey_F2)) {
        auto samples = modem_.transmitTestPattern(0);
        if (!queueRealTxSamples(samples, "TEST pattern0")) {
            appendRxLogLine("[TEST] Failed to queue pattern TX");
        } else {
            appendRxLogLine("[TEST] Sent pattern: ALL ZEROS (LDPC encoded)");
        }
    }
    if (ImGui::IsKeyPressed(ImGuiKey_F3)) {
        auto samples = modem_.transmitTestPattern(1);
        if (!queueRealTxSamples(samples, "TEST pattern1")) {
            appendRxLogLine("[TEST] Failed to queue pattern TX");
        } else {
            appendRxLogLine("[TEST] Sent pattern: DEADBEEF (LDPC encoded)");
        }
    }
    if (ImGui::IsKeyPressed(ImGuiKey_F7)) {
        const char* test_file = "tests/data/test_connect_data_sequence.f32";
        size_t injected = modem_.injectSignalFromFile(test_file);
        if (injected > 0) {
            appendRxLogLine("[TEST] Injected " + std::to_string(injected) + " samples");
        } else {
            appendRxLogLine("[TEST] Failed to inject signal");
        }
    }

    // Protocol engine tick (our protocol always ticks in main thread for UI responsiveness)
    // Virtual station's protocol ticks in its own thread (virtualProtocolLoop)
    uint32_t now = SDL_GetTicks();
    uint32_t elapsed = (last_tick_time_ == 0) ? 0 : (now - last_tick_time_);
    last_tick_time_ = now;

    // This station's transmit release, announced in CONNECT / CONNECT_ACK (INV-TX-RELEASE-001):
    // the radio's VOX delay when it keys on our audio, else nothing to wait for.
    {
        const bool vox_keyed =
            settings_.ptt_mode == static_cast<int>(GuiPttMode::None) ||
            (settings_.ptt_mode == static_cast<int>(GuiPttMode::HamlibBuiltin) &&
             settings_.ptt_hamlib_method == 0);
        const int vox_delay = options_.vox_delay_ms >= 0 ? options_.vox_delay_ms
                              : (vox_keyed ? settings_.vox_delay_ms : 0);
        const uint32_t release = protocol::connection_policy::ownTxReleaseMs(vox_delay);
        if (release != announced_tx_release_ms_) {
            announced_tx_release_ms_ = release;
            protocol_.setOwnTxReleaseMs(release);
            modem_.setOwnVoxKeying(vox_delay > 0);
        }
    }

    if (elapsed > 0 && elapsed < 1000) {
        protocol_.tick(elapsed);
    }

    // Scenario scripting: drive the real connect/accept/send actions.
    tickScenario();

    // StationCore: listen-before-ACK for a deferred tone ACK, the close-grace and half-open receivers.
    station_.tick();

    // Drain bounded modem/protocol UI events on the GUI thread after protocol
    // work for this frame. Formatting and log-file flushes happen here, never
    // on the RX decode / ARQ callback path.
    drainOperatorEvents();

    // Create main window
    if (first_render) {
    }
    ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(viewport->WorkPos);
    ImGui::SetNextWindowSize(viewport->WorkSize);

    ImGuiWindowFlags window_flags =
        ImGuiWindowFlags_NoTitleBar |
        ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoCollapse |
        ImGuiWindowFlags_NoBringToFrontOnFocus;

    ImGui::Begin("MainWindow", nullptr, window_flags);

    // Title bar
    ImGui::TextColored(ImVec4(0.4f, 0.8f, 1.0f, 1.0f), "ProjectUltra");
    ImGui::SameLine();
    ImGui::TextDisabled("High-Speed HF Modem");

    // Settings button
    ImGui::SameLine(ImGui::GetWindowWidth() - 100);
    if (ImGui::SmallButton("Settings")) {
        settings_window_.open();
    }

    ImGui::Separator();

    // Main content area - Two column layout
    float content_height = ImGui::GetContentRegionAvail().y - 30;
    bool defer_monitoring = options_.safe_startup && !audio_initialized_ && !simulation_enabled_;

    ImGui::BeginChild("ContentArea", ImVec2(0, content_height), false);

    float total_width = ImGui::GetContentRegionAvail().x;
    float left_width = total_width * 0.32f;  // Monitoring column

    // ========================================
    // LEFT COLUMN: Monitoring (Constellation + Channel Status + Waterfall)
    // ========================================
    ImGui::BeginChild("LeftPanel", ImVec2(left_width, 0), true);

    if (defer_monitoring) {
        ImGui::TextDisabled("Startup safety mode active");
        ImGui::TextDisabled("Monitoring widgets enabled after audio init");
    } else {
        // Constellation diagram
        ImGui::BeginChild("ConstellationArea", ImVec2(0, 180), false);
        auto symbols = modem_.getConstellationSymbols();
        // Draw against the modulation of the symbols actually captured (the RX
        // buffer is reset on modulation change, so it is homogeneous), not the
        // configured data mode — e.g. a file SENDER's RX shows the DQPSK ACKs it
        // receives, not its own 16QAM TX. Fall back to the configured mode when idle.
        Modulation disp_mod = symbols.empty() ? config_.modulation
                                              : modem_.getConstellationModulation();
        constellation_.render(symbols, disp_mod);
        ImGui::EndChild();

        ImGui::Separator();

        // Compact Channel Status (horizontal layout)
        auto modem_stats = modem_.getStats();
        auto data_mod = protocol_.getDataModulation();
        auto data_rate = protocol_.getDataCodeRate();
        auto conn_stats = protocol_.getStats();
        renderCompactChannelStatus(modem_stats, data_mod, data_rate, conn_stats);

        ImGui::Separator();

        // Waterfall (uses remaining space)
        if (waterfall_) {
            updateWaterfallFrequencyDisplay();
            waterfall_->render();
        } else {
            ImGui::TextDisabled("Waterfall disabled");
        }
    }

    ImGui::EndChild();
    ImGui::SameLine();

    // ========================================
    // RIGHT COLUMN: Operating (Controls + Message Log)
    // ========================================
    ImGui::BeginChild("RightPanel", ImVec2(0, 0), true);
    renderOperateTab();
    ImGui::EndChild();

    ImGui::EndChild();

    // Status bar
    ImGui::Separator();
    auto mstats = defer_monitoring ? LoopbackStats{} : modem_.getStats();
    auto dstats = defer_monitoring ? DecoderStats{} : modem_.getDecoderStats();
    const char* mode_str = simulation_enabled_ ? "OTASIM" : (ptt_active_ ? "TX" : (radio_rx_enabled_ ? "RX" : "IDLE"));
    char goodput_text[96];
    float goodput_bps = 0.0f;
    std::string goodput_label;
    {
        std::lock_guard<std::mutex> lock(file_stats_mutex_);
        goodput_bps = last_effective_goodput_bps_;
        goodput_label = last_goodput_label_;
    }
    if (goodput_bps > 0.0f) {
        snprintf(goodput_text, sizeof(goodput_text), "%.2f kbps (%s)",
                 goodput_bps / 1000.0f, goodput_label.c_str());
    } else {
        snprintf(goodput_text, sizeof(goodput_text), "n/a");
    }
    const bool status_connected =
        protocol_.getState() == protocol::ConnectionState::CONNECTED;
    const auto status_snr = updateSnrBallistics(
        selectOperatorSNRDisplay(mstats, status_connected), status_connected);
    char status_snr_text[80];
    if (status_snr.valid) {
        // The measured SNR and its estimator (no simulator-dial equivalent: see the sidebar meter).
        snprintf(status_snr_text, sizeof(status_snr_text), "%.1f dB (%s)",
                 status_snr.snr_db, snrSourceToString(status_snr.source));
    } else if (connected_peer_snr_valid_) {
        snprintf(status_snr_text, sizeof(status_snr_text), "%.1f dB (wire_peer)",
                 connected_peer_snr_db_);
    } else {
        snprintf(status_snr_text, sizeof(status_snr_text), "-- dB (none)");
    }
    ImGui::Text("Mode: %s | SNR: %s | TX: %d | RX: %d | PHY: %d bps | Goodput: %s | RXQ: %.0f ms (pk %.0f) | OF: %llu/%llu | %s%s",
                mode_str, status_snr_text, mstats.frames_sent, mstats.frames_received,
                mstats.throughput_bps, goodput_text,
                dstats.backlog_ms, dstats.peak_backlog_ms,
                static_cast<unsigned long long>(dstats.buffer_overflows),
                static_cast<unsigned long long>(dstats.overflow_samples_dropped),
                ultra::kBuildGitCommitShort,
                ultra::kBuildDirty ? "-dirty" : "");
    if (simulation_enabled_) {
        ImGui::SameLine();
        const std::string ota_status = ota_audio_ ? ota_audio_->status().text : "Disconnected";
        ImGui::TextDisabled("| OTASim: %s", ota_status.c_str());
    }
    if (ultra::diagnostics::DiagnosticsRecorder::instance().isRxAudioRecordingEnabled()) {
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(1.0f, 0.25f, 0.18f, 1.0f), "Recording");
    }

    ImGui::End();
    if (first_render) {
    }

    // Render settings window
    if (settings_window_.isVisible() && settings_window_.input_devices.empty()) {
        if (!audio_.isInitialized()) {
            audio_.initialize();
        }
        settings_window_.input_devices = audio_.getInputDevices();
        settings_window_.output_devices = audio_.getOutputDevices();
    }
    settings_window_.render(settings_);
    tx_drive_baseline_.store(settings_.tx_drive, std::memory_order_relaxed);

    if (show_monitor_window_) {
        MonitorWindow::Activity activity;
        if (monitor_) {
            activity.running = true;
            activity.channel_busy = monitor_->channelBusy();
            activity.busy_since_ms = monitor_->busySinceMs();
            activity.last_decode_ms = monitor_->lastDecodeMs();
            activity.audio_ms = monitor_->audioMs();
            activity.sessions = monitor_->followedSessions();
            activity.dropped_events = monitor_->droppedEvents();
            activity.dropped_audio_s = static_cast<double>(monitor_->droppedSamples()) /
                                       static_cast<double>(MonitorRunner::kSampleRate);
        }
        monitor_window_.render(&show_monitor_window_, activity);
    }

    // Render file browser
    if (file_browser_.render()) {
        const std::string& path = file_browser_.getSelectedPath();
        strncpy(file_path_buffer_, path.c_str(), sizeof(file_path_buffer_) - 1);
        file_path_buffer_[sizeof(file_path_buffer_) - 1] = '\0';
    }
    renderDiagnosticsDialogs();
    if (first_render) {
        first_render = false;
    }
}

std::string App::getInputDeviceName() const {
    if (strcmp(settings_.input_device, "Default") == 0 || settings_.input_device[0] == '\0') {
        return "";
    }
    return settings_.input_device;
}

std::string App::getOutputDeviceName() const {
    if (strcmp(settings_.output_device, "Default") == 0 || settings_.output_device[0] == '\0') {
        return "";
    }
    return settings_.output_device;
}

ptt::PttConfig App::pttConfigFromSettings(const AppSettings& settings) const {
    ptt::PttConfig config;
    const GuiPttMode mode = static_cast<GuiPttMode>(settings.ptt_mode);
    if (mode == GuiPttMode::SerialRTS || mode == GuiPttMode::SerialDTR) {
        config.mode = ptt::PttMode::Serial;
        const size_t port_len = boundedCStringLen(settings.ptt_serial_port);
        config.serial_port.assign(settings.ptt_serial_port, port_len);
        config.serial_baud = (settings.ptt_serial_baud > 0) ? settings.ptt_serial_baud : 9600;
        config.serial_line = (mode == GuiPttMode::SerialDTR)
                                 ? ptt::SerialLine::DTR
                                 : ptt::SerialLine::RTS;
        config.serial_inactive_high = settings.ptt_invert;
    } else if (mode == GuiPttMode::Cat) {
        config.mode = ptt::PttMode::Cat;
        const size_t host_len = boundedCStringLen(settings.ptt_cat_host);
        config.cat_host.assign(settings.ptt_cat_host, host_len);
        if (config.cat_host.empty()) {
            config.cat_host = "127.0.0.1";
        }
        int port = settings.ptt_cat_port;
        if (port < 1 || port > 65535) {
            port = 4532;
        }
        config.cat_port = static_cast<uint16_t>(port);
    } else if (mode == GuiPttMode::HamlibBuiltin) {
        config.mode = ptt::PttMode::HamlibBuiltin;
        config.hamlib_model_id = settings.ptt_hamlib_model_id > 0
                                      ? settings.ptt_hamlib_model_id
                                      : 1;
        const size_t port_len = boundedCStringLen(settings.ptt_hamlib_port);
        config.hamlib_rig_port.assign(settings.ptt_hamlib_port, port_len);
        config.hamlib_baud = settings.ptt_hamlib_baud > 0 ? settings.ptt_hamlib_baud : 9600;
        config.hamlib_ptt_method = hamlibPttMethodFromSettings(settings.ptt_hamlib_method);
    }
    return config;
}

bool App::ensurePttReadyLocked(const AppSettings& settings) {
    if (simulation_enabled_) {
        if (ptt_driver_) {
            ptt_driver_->close();
            ptt_driver_.reset();
        }
        ptt_config_ = ptt::PttConfig{};
        return true;
    }
    const ptt::PttConfig config = pttConfigFromSettings(settings);
    if (config.mode == ptt::PttMode::None) {
        if (ptt_driver_) {
            ptt_driver_->close();
            ptt_driver_.reset();
        }
        ptt_config_ = config;
        return true;
    }

    if (!ptt_driver_ || config != ptt_config_) {
        if (ptt_driver_) {
            ptt_driver_->close();
        }
        ptt_driver_ = ptt::createPttDriver(config);
        ptt_config_ = config;
    }

    if (ptt_driver_->isOpen()) {
        return true;
    }

    if (!ptt_driver_->open()) {
        const std::string error = ptt_driver_->lastError();
        guiLog("PTT: open failed: %s", error.c_str());
        appendRxLogLine("[PTT] Failed to open: " + error);
        return false;
    }

    if (config.mode == ptt::PttMode::Serial) {
        guiLog("PTT: serial ready on %s @ %d line=%s",
               config.serial_port.c_str(),
               config.serial_baud,
               ptt::serialLineName(config.serial_line));
    } else if (config.mode == ptt::PttMode::Cat) {
        guiLog("PTT: CAT ready via rigctld %s:%u",
               config.cat_host.c_str(),
               static_cast<unsigned>(config.cat_port));
    } else if (config.mode == ptt::PttMode::HamlibBuiltin) {
        guiLog("PTT: Hamlib built-in ready model=%d port=%s baud=%d ptt=%s",
               config.hamlib_model_id,
               config.hamlib_rig_port.c_str(),
               config.hamlib_baud,
               ptt::hamlibPttMethodName(config.hamlib_ptt_method));
    }
    return true;
}

void App::updateWaterfallFrequencyDisplay() {
    if (!waterfall_) {
        return;
    }

    if (simulation_enabled_) {
        std::lock_guard<std::mutex> lock(ptt_driver_mutex_);
        if (ptt_driver_) {
            ptt_driver_->close();
            ptt_driver_.reset();
            ptt_config_ = ptt::PttConfig{};
            cat_frequency_next_open_attempt_ms_ = 0;
        }
        waterfall_->setRadioFrequency(std::nullopt, false);
        return;
    }

    const ptt::PttConfig config = pttConfigFromSettings(settings_);
    if (config.mode != ptt::PttMode::Cat &&
        config.mode != ptt::PttMode::HamlibBuiltin) {
        std::lock_guard<std::mutex> lock(ptt_driver_mutex_);
        if ((ptt_config_.mode == ptt::PttMode::Cat ||
             ptt_config_.mode == ptt::PttMode::HamlibBuiltin) &&
            ptt_driver_) {
            ptt_driver_->close();
            ptt_driver_.reset();
            ptt_config_ = config;
            cat_frequency_next_open_attempt_ms_ = 0;
        }
        waterfall_->setRadioFrequency(std::nullopt, false);
        return;
    }

    ptt::IPttDriver::RadioFrequencyState frequency;
    {
        std::lock_guard<std::mutex> lock(ptt_driver_mutex_);
        if (!ptt_driver_ || config != ptt_config_) {
            if (ptt_driver_) {
                ptt_driver_->close();
            }
            ptt_driver_ = ptt::createPttDriver(config);
            ptt_config_ = config;
            cat_frequency_next_open_attempt_ms_ = 0;
        }

        if (ptt_driver_ && !ptt_driver_->isOpen()) {
            const uint32_t now_ms = SDL_GetTicks();
            if (now_ms >= cat_frequency_next_open_attempt_ms_) {
                if (ptt_driver_->startTelemetry()) {
                    cat_frequency_next_open_attempt_ms_ = 0;
                } else {
                    cat_frequency_next_open_attempt_ms_ = now_ms + 5000;
                }
            }
        }

        if (ptt_driver_) {
            frequency = ptt_driver_->radioFrequencyState();
        }
    }

    waterfall_->setRadioFrequency(frequency.hz, frequency.stale);
}

bool App::setPtt(bool asserted, const char* reason) {
    if (asserted && refuseTxWhileMonitoring(reason)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(ptt_driver_mutex_);
    if (!ensurePttReadyLocked(settings_)) {
        ptt_active_ = false;
        return false;
    }

    if (!ptt_driver_) {
        ptt_active_ = false;
        return true;
    }

    if (!ptt_driver_->setKey(asserted ? ptt::PttKey::On : ptt::PttKey::Off)) {
        const std::string error = ptt_driver_->lastError();
        guiLog("PTT: %s failed (%s): %s",
               asserted ? "ASSERT" : "RELEASE",
               reason ? reason : "n/a",
               error.c_str());
        if (asserted) {
            appendRxLogLine("[PTT] Failed to key: " + error);
        }
        ptt_active_ = false;
        return false;
    }

    ptt_active_ = asserted;
    guiLog("PTT: %s (%s)", asserted ? "ASSERT" : "RELEASE", reason ? reason : "n/a");
    return true;
}

void App::releasePtt(const char* reason) {
    ptt_release_pending_ = false;
    ptt_release_deadline_ms_ = 0;
    std::lock_guard<std::mutex> lock(ptt_driver_mutex_);
    if (!ptt_driver_ || !ptt_driver_->isOpen()) {
        ptt_active_ = false;
        return;
    }

    if (!ptt_driver_->setKey(ptt::PttKey::Off)) {
        guiLog("PTT: release failed (%s): %s",
               reason ? reason : "n/a",
               ptt_driver_->lastError().c_str());
    } else {
        guiLog("PTT: RELEASE (%s)", reason ? reason : "n/a");
    }
    ptt_active_ = false;
}

void App::closePtt() {
    std::lock_guard<std::mutex> lock(ptt_driver_mutex_);
    ptt_active_ = false;
    ptt_release_pending_ = false;
    ptt_release_deadline_ms_ = 0;
    if (ptt_driver_) {
        ptt_driver_->close();
        ptt_driver_.reset();
    }
    ptt_config_ = ptt::PttConfig{};
    cat_frequency_next_open_attempt_ms_ = 0;
}

std::string App::testPtt(AppSettings settings) {
    if (refuseTxWhileMonitoring("PTT test")) {
        return "Monitor mode is on: this station never keys (turn Monitor off first)";
    }
    std::lock_guard<std::mutex> lock(ptt_driver_mutex_);
    if (!ensurePttReadyLocked(settings)) {
        return ptt_driver_ ? ptt_driver_->lastError() : "PTT driver unavailable";
    }
    if (!ptt_driver_) {
        return {};
    }
    if (!ptt_driver_->testCycle()) {
        std::string error = ptt_driver_->lastError();
        return error.empty() ? "PTT test failed" : error;
    }
    return {};
}

std::string App::testCat(AppSettings settings) {
    std::lock_guard<std::mutex> lock(ptt_driver_mutex_);
    if (!ensurePttReadyLocked(settings)) {
        return ptt_driver_ ? ptt_driver_->lastError() : "CAT driver unavailable";
    }
    if (!ptt_driver_) {
        return {};
    }
    if (!ptt_driver_->testCat()) {
        std::string error = ptt_driver_->lastError();
        return error.empty() ? "CAT test failed" : error;
    }
    return {};
}

void App::tickScenario() {
    if (!scenario_active_) {
        return;
    }
    const auto now = std::chrono::steady_clock::now();
    if (!scenario_started_) {
        scenario_start_ = now;
        scenario_started_ = true;
    }

    if (scenario_disconnect_complete_pending_.exchange(
            false, std::memory_order_relaxed)) {
        const bool remote_owned_disconnect = !scenario_disconnect_issued_;
        scenario_disconnect_issued_ = true;
        scenario_disconnect_completed_ = true;
        scenario_disconnect_completed_at_ = now;
        guiLog(remote_owned_disconnect
                   ? "[scenario] remote disconnect complete; quitting after log grace"
                   : "[scenario] local disconnect handshake complete; quitting after log grace");
    }

    if (scenario_terminal_failure_ &&
        now - scenario_terminal_failure_at_ >= std::chrono::seconds(2)) {
        guiLog("[scenario] terminal failure grace complete; quitting");
        scenario_active_ = false;
        SDL_Event quit_event;
        quit_event.type = SDL_QUIT;
        SDL_PushEvent(&quit_event);
        return;
    }
    // --disconnect-on-file-done: consume the request HERE, outside ProtocolEngineMutex. The
    // successful FileSent callback only sets the flag; calling protocol_ from inside it
    // self-deadlocks (freeze whose only symptom is endless RX-buffer-overrun spam).
    if (file_done_disconnect_pending_.exchange(false, std::memory_order_relaxed)) {
        // Both scripted endpoints may carry the option for defense in depth, but only
        // the QSO caller owns teardown. This also prevents crossed closes in a future
        // bidirectional script where both endpoints complete outbound files together.
        if (!protocol_.isInitiator()) {
            guiLog("[scenario] file transfer finished; caller owns disconnect, waiting");
        } else if (!scenario_disconnect_issued_ &&
                   protocol_.getState() == protocol::ConnectionState::CONNECTED) {
            guiLog("[scenario] file transfer finished; disconnecting now "
                   "(--disconnect-on-file-done)");
            // Publish ownership/timing before disconnect() so synchronous state
            // callbacks and duplicate completion callbacks observe an issued close.
            scenario_disconnect_issued_ = true;
            scenario_disconnect_at_ = now;
            protocol_.disconnect();
        }
    }

    // Hard exit timer so a scripted run self-terminates and logs can be collected.
    if (options_.exit_after_sec > 0 &&
        now - scenario_start_ >= std::chrono::seconds(options_.exit_after_sec)) {
        guiLog("[scenario] exit-after %ds elapsed; quitting", options_.exit_after_sec);
        scenario_active_ = false;
        SDL_Event quit_event;
        quit_event.type = SDL_QUIT;
        SDL_PushEvent(&quit_event);
        return;
    }

    // Event-driven quit starts only after the connection state machine confirms
    // teardown.  Keep a short post-completion grace so final protocol/diagnostic
    // records are flushed; --exit-after remains the backstop for a stuck close.
    const auto disconnect_complete_elapsed_ms =
        scenario_disconnect_completed_
            ? std::chrono::duration_cast<std::chrono::milliseconds>(
                  now - scenario_disconnect_completed_at_).count()
            : 0;
    if (protocol::connection_policy::scriptedDisconnectQuitReady(
            scenario_disconnect_completed_,
            static_cast<uint64_t>(disconnect_complete_elapsed_ms))) {
        guiLog("[scenario] scripted disconnect complete; quitting");
        scenario_active_ = false;
        SDL_Event quit_event;
        quit_event.type = SDL_QUIT;
        SDL_PushEvent(&quit_event);
        return;
    }

    // Auto-accept an incoming call (drives the same path as the Accept button), accept_delay_ms
    // after its prompt appeared. Only with Ask before accepting calls is there a prompt: otherwise
    // the protocol answers every call itself.
    if (options_.auto_accept) {
        std::string pending;
        uint32_t prompt_age_ms = 0;
        {
            std::lock_guard<std::mutex> lock(rx_log_mutex_);
            pending = pending_incoming_call_;
            prompt_age_ms = SDL_GetTicks() - pending_incoming_call_since_ms_;
        }
        if (!pending.empty() &&
            prompt_age_ms >= static_cast<uint32_t>(std::max(0, options_.accept_delay_ms))) {
            {
                std::lock_guard<std::mutex> lock(rx_log_mutex_);
                pending_incoming_call_.clear();
            }
            const bool taken = protocol_.acceptCall();
            guiLog("[scenario] auto-accepting call from %s (prompt up %u ms): %s", pending.c_str(),
                   prompt_age_ms, taken ? "accepted" : "no longer waiting");
        }
    }

    const protocol::ConnectionState state = protocol_.getState();
    const bool ota_ready =
        !simulation_enabled_ || (ota_audio_ && ota_audio_->isConnected());

    // Initiate the connection once the link is up and the optional startup
    // delay has elapsed (gives the receiver + the carrier-sense detector time
    // to settle before we probe).
    const bool connect_delay_elapsed =
        options_.connect_delay_sec <= 0 ||
        now - scenario_start_ >= std::chrono::seconds(options_.connect_delay_sec);
    if (!options_.auto_connect.empty() && !scenario_connect_issued_ && ota_ready &&
        connect_delay_elapsed && state == protocol::ConnectionState::DISCONNECTED &&
        !monitoring_.load(std::memory_order_acquire)) {
        guiLog("[scenario] auto-connecting to %s", options_.auto_connect.c_str());
        protocol_.connect(options_.auto_connect);
        scenario_connect_issued_ = true;
    }

    // Once CONNECTED, run the scripted payload sequence (each phase fires once):
    //   1. send the chat message (if any),
    //   2. once the message TX has drained, start the file transfer (if any),
    //   3. mark the sequence dispatched so the disconnect phase can arm.
    // A message and a file may both run — this exercises the real operator
    // flow of chatting and then sending a file on one link.
    const int message_target = std::max(1, options_.auto_message_count);
    if (state == protocol::ConnectionState::CONNECTED) {
        if (!scenario_connected_seen_) {
            scenario_connected_seen_ = true;
            scenario_connected_first_at_ = now;
        }

        const bool message_after_file =
            options_.auto_message_after_file && !options_.auto_send_file.empty();

        if (scenario_file_started_ && !scenario_file_done_seen_ &&
            !protocol_.isFileTransferInProgress()) {
            scenario_file_done_seen_ = true;
            scenario_file_done_at_ = now;
            guiLog("[scenario] file phase cleared; auto-message-after-file may proceed");
        }

        // A received message arms one scripted reply. Connection may temporarily
        // reject submission (for example while its outbound queue is full), so do
        // not latch completion until it accepts the payload; retry on later ticks.
        if (scenario_reply_pending_ && !scenario_reply_sent_) {
            const bool ready_now = protocol_.isReadyToSend();
            if (protocol_.sendMessage(options_.auto_reply_message)) {
                scenario_reply_pending_ = false;
                scenario_reply_sent_ = true;
                guiLog("[scenario] auto-reply accepted (%zu bytes)",
                       options_.auto_reply_message.size());
                if (!ready_now) {
                    appendRxLogLine("[INFO] Auto-reply queued - waiting for DATA turn.");
                }
            }
        }

        // Phase 1: chat message(s) — send the first on connect, then optional
        // repeats at a fixed interval (a test harness for sequential interactive
        // messaging). Each repeat is numbered so RX-side delivery is unambiguous.
        if (!options_.auto_send_message.empty() &&
            scenario_messages_sent_ < message_target &&
            (!message_after_file || scenario_file_done_seen_)) {
            const auto message_start_anchor =
                message_after_file ? scenario_file_done_at_ : scenario_connected_first_at_;
            const bool start_delay_elapsed =
                options_.auto_message_start_delay_sec <= 0 ||
                now - message_start_anchor >=
                    std::chrono::seconds(options_.auto_message_start_delay_sec);
            const bool first = !scenario_message_sent_ && start_delay_elapsed;
            const bool interval_elapsed =
                scenario_message_sent_ && !tx_in_progress_ &&
                now - scenario_message_sent_at_ >=
                    std::chrono::seconds(std::max(1, options_.auto_message_interval_sec));
            if (first || interval_elapsed) {
                std::string msg;
                if (options_.auto_message_vary_len) {
                    // Randomize length per message (mix short + long) to exercise
                    // varied frame counts/timing when hunting intermittent failures.
                    static std::mt19937 rng{std::random_device{}()};
                    static const std::string pool =
                        "ProjectUltra HF modem reliability lorem ipsum dolor sit amet "
                        "consectetur adipiscing elit sed do eiusmod tempor incididunt ut "
                        "labore et dolore magna aliqua ut enim ad minim veniam quis nostrud "
                        "exercitation ullamco laboris nisi ut aliquip ex ea commodo consequat "
                        "duis aute irure dolor in reprehenderit in voluptate velit esse cillum";
                    // Span really-short (a few chars, single tiny frame) to long
                    // (multi-frame) to maximize frame-count/timing diversity.
                    std::uniform_int_distribution<size_t> dist(2, pool.size());
                    // Keep the caller-supplied base as a stable scenario identity.
                    // Delivery accounting runs on the protocol callback thread and
                    // matches this prefix; replacing it with the random pool made a
                    // varied-length run deliver successfully but wait forever to drain.
                    msg = options_.auto_send_message;
                    msg += " ";
                    msg += pool.substr(0, dist(rng));
                } else {
                    msg = options_.auto_send_message;
                }
                msg += " #" + std::to_string(scenario_messages_sent_ + 1);
                const bool file_busy = protocol_.isFileTransferInProgress();
                const bool ready_now = protocol_.isReadyToSend();
                if (protocol_.sendMessage(msg)) {
                    guiLog("[scenario] message %d/%d accepted (%zu bytes)",
                           scenario_messages_sent_ + 1, message_target, msg.size());
                    if (file_busy) {
                        appendRxLogLine("[INFO] Message queued - file transfer in progress, will send after.");
                    } else if (!ready_now) {
                        appendRxLogLine("[INFO] Message queued - waiting for DATA turn.");
                    }
                    scenario_message_sent_ = true;
                    scenario_message_sent_at_ = now;
                    ++scenario_messages_sent_;
                }
            }
        }
        // Phase 2: file, but only after ALL messages have finished transmitting
        // (TX idle) plus a short settle, so the payloads don't collide on the air.
        // Do not require protocol_.isReadyToSend() here: after the peer has
        // legitimately taken the half-duplex DATA turn, sendFile() must enter the
        // protocol queue and request the turn back instead of waiting forever.
        const bool message_phase_clear =
            message_after_file ||
            options_.auto_send_message.empty() ||
            (scenario_messages_sent_ >= message_target &&
             scenario_messages_delivered_.load(std::memory_order_relaxed) >= message_target &&
             protocol_.getTxBacklogBytes() == 0 &&
             !tx_in_progress_ &&
             now - scenario_message_sent_at_ >= std::chrono::milliseconds(2000));
        if (!options_.auto_send_file.empty() && !scenario_file_started_ &&
            message_phase_clear) {
            guiLog("[scenario] sending file %s", options_.auto_send_file.c_str());
            startFileSend(options_.auto_send_file,
                          "[scenario] file send started: " + options_.auto_send_file);
            scenario_file_started_ = true;
        }

        if (options_.auto_cancel_file_after_sec > 0 && !scenario_file_cancel_issued_) {
            if (protocol_.isFileTransferInProgress()) {
                if (!scenario_file_cancel_timer_started_) {
                    scenario_file_cancel_timer_started_ = true;
                    scenario_file_cancel_started_at_ = now;
                    guiLog("[scenario] file cancel timer armed (%ds)",
                           options_.auto_cancel_file_after_sec);
                } else if (now - scenario_file_cancel_started_at_ >=
                           std::chrono::seconds(options_.auto_cancel_file_after_sec)) {
                    guiLog("[scenario] cancelling active file transfer");
                    cancelActiveFileTransfer();
                    scenario_file_cancel_issued_ = true;
                    appendRxLogLine("[scenario] file cancel requested");
                }
            }
        }

        // Mark the whole sequence dispatched once every requested phase fired.
        if (!scenario_payload_sent_ &&
            (options_.auto_send_message.empty() || scenario_messages_sent_ >= message_target) &&
            (options_.auto_reply_message.empty() || scenario_reply_sent_) &&
            (options_.auto_send_file.empty() || scenario_file_started_)) {
            scenario_payload_sent_ = true;
            scenario_connected_at_ = now;
        }
    }

    // Optional auto-disconnect after the payload has drained. With a file in
    // the script we additionally wait for the transfer to leave "in progress"
    // (so we don't tear the link down mid-transfer); the configured delay then
    // acts as a trailing grace period for the final ACKs. 0 = never disconnect.
    if (options_.auto_disconnect_after_sec > 0 && scenario_payload_sent_ &&
        !scenario_disconnect_issued_ &&
        state == protocol::ConnectionState::CONNECTED) {
        const bool file_drained =
            options_.auto_send_file.empty() ||
            (scenario_file_started_ && !protocol_.isFileTransferInProgress());
        const bool outbound_messages_delivered =
            (options_.auto_send_message.empty() ||
             scenario_messages_delivered_.load(std::memory_order_relaxed) >= message_target) &&
            (options_.auto_reply_message.empty() ||
             scenario_reply_delivered_.load(std::memory_order_relaxed));
        const bool message_backlog_drained = protocol_.getTxBacklogBytes() == 0;
        const bool hold_elapsed =
            now - scenario_connected_at_ >=
            std::chrono::seconds(options_.auto_disconnect_after_sec);
        if (file_drained && outbound_messages_delivered &&
            message_backlog_drained && hold_elapsed) {
            guiLog("[scenario] auto-disconnect (payload drained, %ds grace)",
                   options_.auto_disconnect_after_sec);
            scenario_disconnect_issued_ = true;
            scenario_disconnect_at_ = now;
            protocol_.disconnect();
        }
    }
}

// ─── Software-ALC (closed-loop TX drive, BUG-QAM16-RIG-LEVEL-BUDGET) ───

void App::resetSoftwareAlc(const char* reason) {
    const float baseline = tx_drive_baseline_.load(std::memory_order_relaxed);
    const float prev = alc_tx_drive_.exchange(baseline, std::memory_order_relaxed);
    alc_last_group_seq_ = -1;
    alc_last_advisory_ = 0;
    if (std::fabs(prev - baseline) > 1e-4f) {
        LOG_MODEM(INFO, "ALC: tx_drive %.3f -> %.3f (reset: %s)",
                  prev, baseline, reason ? reason : "-");
    }
}

void App::handleDriveAdvisory(uint8_t advisory, uint8_t group_seq) {
    // Belt-and-braces: Connection already gates on ULTRA_SOFTWARE_ALC before
    // firing this callback; keep the loop inert here too if it ever changes.
    if (!protocol::connection_policy::softwareAlcEnabled()) {
        return;
    }
    // Rate limit: at most ONE adjustment per ACKed group. The receiver's ACK for a
    // group can be detected more than once (sliding-timer SACK repeats); every
    // repeat carries the same group_seq + advisory, so dedup on the pair.
    if (alc_last_group_seq_ == static_cast<int>(group_seq) &&
        alc_last_advisory_ == advisory) {
        return;
    }
    alc_last_group_seq_ = static_cast<int>(group_seq);
    alc_last_advisory_ = advisory;

    const float baseline = tx_drive_baseline_.load(std::memory_order_relaxed);
    // ALC ceiling: per-hardware tunable. A cheap sound card compresses above ~0.70
    // digital drive (dense-rung craters cluster there), and the walk has no natural
    // DOWN on TX-side compression (no RX clip signature), so the code ceiling IS the
    // equilibrium. The knee is a property of the attached card — ULTRA_ALC_MAX_DRIVE
    // overrides the 0.70 default (clamped [0.3, kSoftwareAlcMaxPeakTarget]).
    static const float kAlcCeiling = [] {
        const float hard_max = ultra::sim::kSoftwareAlcMaxPeakTarget;  // 0.85 abs digital
        if (const char* e = std::getenv("ULTRA_ALC_MAX_DRIVE")) {
            const float v = std::strtof(e, nullptr);
            if (v >= 0.3f && v <= hard_max) return v;
        }
        return 0.70f;  // default: rig-validated cap (cheap-card TX
                       // compression craters dense rungs above ~0.70; env may
                       // raise toward the 0.85 hard max on clean hardware)
    }();
    const float ceiling = kAlcCeiling;
    const float floor = std::min(baseline, ceiling);  // never below configured drive
    const float cur = alc_tx_drive_.load(std::memory_order_relaxed);
    float next = cur;
    const char* dir = nullptr;
    if (advisory == ultra::waveform::tone_burst_ack::kDriveAdvisoryUp) {
        next = cur * protocol::connection_policy::kAlcUpStepFactor;    // +0.5 dB
        dir = "up";
    } else if (advisory == ultra::waveform::tone_burst_ack::kDriveAdvisoryDown) {
        next = cur * protocol::connection_policy::kAlcDownStepFactor;  // -2 dB fast
        dir = "down";
    } else {
        return;  // hold / reserved
    }
    next = std::clamp(next, floor, ceiling);
    if (std::fabs(next - cur) < 1e-4f) {
        // Clamped no-op (already at the ceiling/baseline): don't spam the log.
        LOG_MODEM(DEBUG,
                  "ALC: advisory=%s group_seq=%u clamped, tx_drive stays %.3f "
                  "(baseline=%.3f ceiling=%.3f)",
                  dir, static_cast<unsigned>(group_seq), cur, baseline, ceiling);
        return;
    }
    alc_tx_drive_.store(next, std::memory_order_relaxed);
    // Applied to SUBSEQUENT bursts only: the drive is read once per queued burst
    // in doQueueRealTxSamples (one scalar per whole burst — never mid-burst).
    LOG_MODEM(INFO, "ALC: tx_drive %.3f -> %.3f (advisory=%s group_seq=%u)",
              cur, next, dir, static_cast<unsigned>(group_seq));
}

float App::effectiveTxDriveForContext(const char* context) const {
    // Scope: connected OFDM data bursts ONLY. "TX burst audio" is the single
    // context string of the burst-transport TX path (live callback + deferred
    // flush both carry it). Handshake/control ("TX audio") and ACKs
    // keep the configured baseline by context; MC-DPSK data bursts share the
    // burst context but are excluded by the waveform-mode check.
    if (!context || std::strcmp(context, "TX burst audio") != 0) {
        return settings_.tx_drive;
    }
    if (station_.state() !=
        protocol::ConnectionState::CONNECTED) {
        return settings_.tx_drive;
    }
    if (!protocol::isOFDMMode(modem_.getWaveformMode())) {
        return settings_.tx_drive;
    }
    return alc_tx_drive_.load(std::memory_order_relaxed);
}

bool App::queueRealTxSamples(const std::vector<float>& samples, const char* context,
                             bool in_qso_data, bool disconnect_control) {
    if (samples.empty()) {
        return false;
    }
    if (refuseTxWhileMonitoring(context)) {
        return false;
    }
    if (station_.teardownActive() &&
        !disconnect_control) {
        LOG_MODEM(WARN, "Teardown egress: dropped App TX audio (%s)",
                  context ? context : "unknown");
        return false;
    }

    // Carrier-sense gate is listen-before-call only. Once connected, DATA
    // access is owned by the protocol ISS/IRS turn state, not randomized CSMA.
    const auto cca_state = station_.state();
    const bool pre_connection = cca_state == protocol::ConnectionState::DISCONNECTED;
    if (pre_connection && (!deferred_tx_.empty() || modem_.channelBusyForTx())) {
        deferTxSamples(samples, context, false);
        return true;  // queued (deferred), not dropped
    }
    if (in_qso_data && tx_in_progress_.load(std::memory_order_relaxed)) {
        deferTxSamples(samples, context, true, tx_end_time_);
        return true;
    }

    return doQueueRealTxSamples(samples, context, disconnect_control);
}

// StationFrontend::queue_tx: on the main thread now, else posted for render() (true: accepted for
// the main thread; a refusal there is logged by drainPostedTx).
bool App::applyStationTx(const std::vector<float>& samples, const char* context, bool in_qso_data,
                         bool disconnect_control) {
    if (posted_tx_.onOwnerThread()) {
        drainPostedTx();  // what other threads posted first goes first
        return queueRealTxSamples(samples, context, in_qso_data, disconnect_control);
    }
    posted_tx_.post(PostedTx{samples, context ? std::string(context) : std::string("TX audio"),
                             in_qso_data, disconnect_control});
    return true;
}

void App::drainPostedTx() {
    posted_tx_.drain([this](PostedTx& tx) {
        if (!queueRealTxSamples(tx.samples, tx.context.c_str(), tx.in_qso_data,
                                tx.disconnect_control)) {
            LOG_MODEM(WARN, "TX posted off the main thread was refused on it (%s, %zu samples)",
                      tx.context.c_str(), tx.samples.size());
        }
    });
}

uint32_t App::nextInQsoDataBackoffMs() {
    static thread_local std::mt19937 rng{std::random_device{}()};
    std::uniform_int_distribution<uint32_t> dist(250, 2500);
    return dist(rng);
}

void App::deferTxSamples(const std::vector<float>& samples, const char* context,
                         bool in_qso_data,
                         std::chrono::steady_clock::time_point earliest_flush) {
    const auto now = std::chrono::steady_clock::now();
    const bool local_tx_serialized = earliest_flush != std::chrono::steady_clock::time_point{};
    const uint32_t backoff_ms =
        (in_qso_data && !local_tx_serialized) ? nextInQsoDataBackoffMs() : 0;
    if (!local_tx_serialized) {
        earliest_flush = now + std::chrono::milliseconds(backoff_ms);
    }
    if (deferred_tx_.empty()) {
        // Start the deadlock-guard clock on the first deferral of a burst.
        deferred_tx_deadline_ = now + std::chrono::milliseconds(kMaxTxDeferMs);
    }
    if (deferred_tx_.size() >= kMaxDeferredTx) {
        deferred_tx_.pop_front();  // bounded memory: drop oldest
    }
    deferred_tx_.push_back(
        DeferredTx{std::vector<float>(samples.begin(), samples.end()),
                   context ? std::string(context) : std::string("TX audio"),
                   in_qso_data,
                   earliest_flush});
    deferred_tx_.back().deferred_at = now;
    // This audio was rendered under the CURRENT data mode — stamp it so a
    // later mode commit invalidates it (purgeStaleDeferredDataTx).
    deferred_tx_.back().data_mode_gen =
        data_mode_generation_.load(std::memory_order_acquire);
    const auto wait_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        earliest_flush > now ? earliest_flush - now
                             : std::chrono::steady_clock::duration::zero()).count();
    guiLog("CCA: deferred %s%s (peak=%.1f thr=%.1f depth=%zu wait=%lldms%s)",
           context ? context : "TX audio",
           in_qso_data ? " in-QSO DATA" : "",
           modem_.channelPeakRatio(), modem_.channelThreshold(),
           deferred_tx_.size(), static_cast<long long>(wait_ms),
           local_tx_serialized ? " local-tx-serialize" : "");
}

void App::purgeStaleDeferredDataTx() {
    // Stale CCA-deferred TX guard (BUG-MC-RETRY-SPURIOUS). A data burst rendered at one
    // mode, CCA-deferred across a mode commit and flushed anyway is airtime the peer cannot
    // decode (wrong rate/geometry; on the rig 9.0 s of it) on a half-duplex channel where
    // every second of TX is the ONLY second of link time. Dropping is strictly better: the
    // ARQ still owns the un-ACKed frames and re-renders them at the committed mode on its
    // next refill.
    // Only DATA-class entries (in_qso_data) are eligible — control audio
    // (MODE_CHANGE, ACKs, tone bursts) never enters the deferred queue while
    // connected (see queueRealTxSamples), and pre-connection probes carry
    // in_qso_data=false, so the guard structurally cannot drop control frames.
    if (deferred_tx_.empty()) {
        return;
    }
    const uint32_t gen = data_mode_generation_.load(std::memory_order_acquire);
    double dropped_audio_sec = 0.0;
    size_t dropped_entries = 0;
    for (auto it = deferred_tx_.begin(); it != deferred_tx_.end();) {
        if (it->in_qso_data && it->data_mode_gen != gen) {
            dropped_audio_sec += it->samples.size() / 48000.0;
            ++dropped_entries;
            it = deferred_tx_.erase(it);
        } else {
            ++it;
        }
    }
    if (dropped_entries > 0) {
        guiLog("CCA WARN: data-mode commit invalidated %zu deferred DATA TX entr%s "
               "(%.1f s rendered audio) — dropped, ARQ re-renders at the committed mode",
               dropped_entries, dropped_entries == 1 ? "y" : "ies",
               dropped_audio_sec);
        if (deferred_tx_.empty()) {
            // Nothing left to guard; the deadline re-arms on the next deferral.
            deferred_tx_deadline_ = {};
        }
    }
}

void App::flushDeferredTxIfReady() {
    if (station_.teardownActive()) {
        if (!deferred_tx_.empty()) {
            guiLog("Teardown egress: purging %zu deferred non-close TX entr%s",
                   deferred_tx_.size(), deferred_tx_.size() == 1 ? "y" : "ies");
            deferred_tx_.clear();
        }
        deferred_tx_deadline_ = {};
        return;
    }
    purgeStaleDeferredDataTx();
    if (deferred_tx_.empty()) {
        return;
    }
    const auto st = station_.state();
    const bool pre_connection = st == protocol::ConnectionState::DISCONNECTED;
    const bool connected = (st == protocol::ConnectionState::CONNECTED);
    if (!deferred_tx_.front().in_qso_data && !pre_connection) {
        // Pre-connection probes are stale once the call phase is over.
        deferred_tx_.clear();
        return;
    }
    if (deferred_tx_.front().in_qso_data && !connected) {
        deferred_tx_.clear();
        return;
    }
    if (tx_in_progress_.load()) {
        return;  // don't stack a deferred burst on top of our own ongoing TX
    }

    const auto now = std::chrono::steady_clock::now();
    if (deferred_tx_.front().in_qso_data && now < deferred_tx_.front().earliest_flush) {
        return;
    }

    const bool channel_idle = deferred_tx_.front().in_qso_data
        ? modem_.channelIdleForTx(std::chrono::milliseconds(kInQsoDataQuietGuardMs))
        : !modem_.channelBusyForTx();
    const bool defer_timed_out =
        now >= deferred_tx_deadline_;
    const bool in_qso_timed_out =
        deferred_tx_.front().in_qso_data &&
        now - deferred_tx_.front().deferred_at >= std::chrono::milliseconds(kInQsoDataMaxDeferMs);
    if (!channel_idle) {
        if (deferred_tx_.front().in_qso_data && !in_qso_timed_out) {
            const uint32_t backoff_ms = nextInQsoDataBackoffMs();
            deferred_tx_.front().earliest_flush =
                now + std::chrono::milliseconds(backoff_ms);
            return;  // in-QSO DATA must wait for a genuinely clear channel
        }
        if (!deferred_tx_.front().in_qso_data && !defer_timed_out) {
            return;  // peer still transmitting and we haven't hit the safety bound yet
        }
    }

    // Flush one burst per call; doQueueRealTxSamples() sets tx_in_progress_, so the
    // next deferred burst waits for this TX to finish before its turn (half-duplex).
    DeferredTx front = std::move(deferred_tx_.front());
    deferred_tx_.pop_front();
    const char* flush_reason = channel_idle
        ? (front.in_qso_data ? "channel idle guard" : "channel idle")
        : "defer timeout";
    guiLog("CCA: flushing deferred %s (%s, remaining=%zu)",
           front.context.c_str(),
           flush_reason,
           deferred_tx_.size());
    if (!deferred_tx_.empty()) {
        // Re-arm the guard clock for the remaining queued bursts.
        deferred_tx_deadline_ = now + std::chrono::milliseconds(kMaxTxDeferMs);
    }
    std::vector<float> samples = std::move(front.samples);
    if (samples.empty()) {
        guiLog("CCA: dropped deferred %s because encoder returned no samples",
               front.context.c_str());
        return;
    }
    doQueueRealTxSamples(samples, front.context.c_str());
}

namespace {
// ULTRA_SIM_PAPR_PENALTY=1 (gui_qso_scenario.sh --tx-model hardware): the sim TX scales every
// burst to the same PEAK like the hardware path instead of the same average level.
bool simPaprPenaltyEnabled() {
    static const bool on = [] {
        const char* e = std::getenv("ULTRA_SIM_PAPR_PENALTY");
        return e && e[0] == '1';
    }();
    return on;
}
}  // namespace

float App::txPaprPriorDb() const {
    // Average-level normalization (the default simulator) leaves no gap between the waveforms;
    // peak normalization (the hardware path, or the sim with ULTRA_SIM_PAPR_PENALTY=1) does.
    return (simulation_enabled_ && !simPaprPenaltyEnabled())
               ? 0.0f
               : protocol::connection_policy::peakNormalizedOfdmBelowMcDpskPriorDb();
}

void App::noteTxBurstLevelForPapr(const std::vector<float>& normalized, const char* context) {
    // MC-DPSK CONNECT / CONNECT_ACK ("TX audio" before the link is up) are the frames the peer measures the connect SNR on; "TX burst audio" is the OFDM
    // data that follows. The state is the atomic cache (this can run on the RX thread); a
    // DISCONNECT sent while DISCONNECTING is in the session's waveform and is not counted.
    const auto state = station_.state();
    // Only an OFDM burst: an MC-DPSK session's data bursts share the "TX burst audio" context. A
    // 16-FSK-F burst (constant envelope, ~3 dB above OFDM) counted as OFDM data put the offset at
    // -7.1 dB where OFDM measures -3.8.
    const bool ofdm_data = context && std::strcmp(context, "TX burst audio") == 0 &&
                           protocol::isOFDMMode(modem_.getWaveformMode());
    const bool handshake = context && std::strcmp(context, "TX audio") == 0 &&
                           (state == protocol::ConnectionState::DISCONNECTED ||
                            state == protocol::ConnectionState::CONNECTING);
    float rms = 0.0f;
    float whole_rms = 0.0f;
    if (ofdm_data || handshake) {
        const auto m = ultra::sim::measureTxBurstInBandRms(normalized);
        rms = m.in_band_typical_rms;
        whole_rms = m.in_band_rms;
    }
    float offset = 0.0f;
    {
        std::lock_guard<std::mutex> lock(tx_papr_mutex_);
        if (rms > 0.0f && std::isfinite(rms)) {
            const float db = 20.0f * std::log10(rms);
            float& slot = ofdm_data ? tx_level_ofdm_db_ : tx_level_mcdpsk_db_;
            slot = std::isfinite(slot) ? slot + 0.3f * (db - slot) : db;
        }
        // Signed: with peak control the OFDM payload rides ABOVE the 8-carrier DPSK payload (the
        // reading's level), so OFDM is judged above the reading. Measured on the payload, not the
        // whole burst: the chirp would pull the offset toward 0.
        offset = (std::isfinite(tx_level_mcdpsk_db_) && std::isfinite(tx_level_ofdm_db_))
                     ? tx_level_mcdpsk_db_ - tx_level_ofdm_db_
                     : txPaprPriorDb();
    }
    if (rms > 0.0f && std::isfinite(rms)) {
        LOG_MODEM(INFO,
                  "TX level (%s): typical %.2f dB, whole burst %.2f dB in-band -> PAPR offset %.2f dB",
                  ofdm_data ? "OFDM data" : "MC-DPSK handshake", 20.0f * std::log10(rms),
                  20.0f * std::log10(std::max(whole_rms, 1e-9f)), offset);
    }
    protocol_.setTxPaprOffsetDb(offset);  // lock-free (atomic store in Connection)
}

bool App::doQueueRealTxSamples(const std::vector<float>& samples, const char* context,
                               bool disconnect_control) {
    if (samples.empty()) {
        return false;
    }
    if (refuseTxWhileMonitoring(context)) {
        return false;
    }
    // Re-check at the final physical queue boundary. The teardown callback may
    // arrive on the RX thread after queueRealTxSamples() passed its first gate.
    if (station_.teardownActive() &&
        !disconnect_control) {
        LOG_MODEM(WARN, "Teardown egress: blocked App TX at audio commit (%s)",
                  context ? context : "unknown");
        return false;
    }

    if (simulation_enabled_) {
        if (!ota_audio_) {
            initOtaAudio();
        }
        if (!ota_audio_ || !ota_audio_->isConnected()) {
            const std::string status = ota_audio_ ? ota_audio_->status().text : "Disconnected";
            guiLog("%s: OTASim TX blocked: %s",
                   context ? context : "TX audio",
                   status.c_str());
            return false;
        }

        if (options_.sim_radio_path) beginSimRadioTurnaround();

        std::vector<float> sim_samples(samples.begin(), samples.end());
        // SIMULATOR FIDELITY (ULTRA_SIM_PAPR_PENALTY, default off): by default the sim TX
        // RMS-normalizes every burst to the fixed in-band reference, so high-PAPR coherent
        // OFDM data frames ride at the same average power as the low-PAPR chirp/control
        // frames and the OTASim reference-sized noise floor never sees the peak-limited-PA
        // penalty a real radio cannot avoid. With the knob on we drive the sim TX through
        // the SAME peak normalization the hardware path uses (peak -> settings_.tx_drive):
        // one DAC/ALC gain across the whole continuous burst, so a ~14-15 dB-PAPR data frame
        // delivers only (tx_drive/PAPR) average power. The noise stays pinned to the fixed
        // reference, so the data frames' effective SNR drops by exactly their PAPR back-off
        // (~10.26 dB measured for coherent QPSK R2/3) — reproducing the IONOS burst stall
        // rig-free.
        if (simPaprPenaltyEnabled()) {
            // ULTRA_SIM_TX_PEAK optionally overrides the peak target (default = the operator
            // tx_drive). Dialing it low (e.g. 0.12) reproduces the LOW RX operating level of a
            // weak/cheap TX (real IONOS Pi5 card) so the absolute-vs-relative erasure gate can
            // be tested rig-free; clamped into the hardware peak range by normalizeTxBurstForHardware.
            static const float kSimTxPeak = [] {
                const char* e = std::getenv("ULTRA_SIM_TX_PEAK");
                return (e && *e) ? static_cast<float>(std::atof(e)) : -1.0f;
            }();
            // Software-ALC: PAPR-penalty sim TX rides the same effective drive as the
            // hardware path (connected OFDM data bursts walk with the loop; everything
            // else = configured baseline) so the loop is testable rig-free. The other
            // sim path below RMS-normalizes to reference and ignores drive entirely.
            const float peak_target = (kSimTxPeak > 0.0f)
                ? kSimTxPeak : effectiveTxDriveForContext(context);
            const auto hw = ultra::sim::normalizeTxBurstForHardware(sim_samples, peak_target);
            const auto post = ultra::sim::measureTxBurstInBandRms(sim_samples);
            LOG_WARN("AUDIO",
                     "OTASim TX PAPR-penalty ON: peak_before=%.3f peak_after=%.3f "
                     "gain=%.4f in_band_rms=%.6f (%.2f dB vs reference 0.30483)",
                     hw.peak_before_gain, hw.peak_after_gain, hw.gain_to_target,
                     post.in_band_rms,
                     20.0f * std::log10(std::max(post.in_band_rms, 1e-6f) / 0.30482664f));
        } else {
            const auto measurement =
                ultra::sim::normalizeTxBurstToReference(sim_samples);
            if (measurement.peak_warning || measurement.peak_clip_error) {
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
        }

        const size_t tx_duration_ms = (sim_samples.size() * 1000) / 48000;
        tx_end_time_ = keyedUntilAfterQueuing(tx_duration_ms);
        tx_in_progress_ = true;
        if (options_.sim_radio_path) armSimRadioCaptureRestart();

        if (waterfall_) {
            waterfall_->addSamples(sim_samples.data(), sim_samples.size());
        }
        if (recording_enabled_) {
            recorded_tx_samples_.insert(recorded_tx_samples_.end(),
                                        sim_samples.begin(),
                                        sim_samples.end());
        }

        std::string error;
        noteTxBurstLevelForPapr(sim_samples, context);
        if (!ota_audio_->queueTxSamples(sim_samples, &error)) {
            tx_in_progress_ = false;  // --radio-path: pollOtaRx resumes the receive feed
            guiLog("%s: OTASim TX failed: %s",
                   context ? context : "TX audio",
                   error.c_str());
            return false;
        }
        return true;
    }

    // Abort pending release if a new TX starts quickly after previous frame.
    ptt_release_pending_ = false;
    ptt_release_deadline_ms_ = 0;

    // Half duplex: the receiver hears nothing of this transmission. Capture keeps running and
    // delivers zeros until the release (AudioEngine::setRxKeyed), so no own-TX echo reaches the
    // decoders and their timeline keeps the device clock: the ACK duplicate window, the reply
    // windows and the warm-sync arrival count real time, and no decoder is reset. Until 2026-12-10
    // capture stopped here, the unread audio was dropped and the decoders were cleared: the
    // sender lost the peer's next 12 ms tone ACK as a duplicate of the last one
    // (BUG-GUI-RADIO-TX-CAPTURE-GAP). The simulator's half-duplex blanking is the same zeros.
    audio_.setRxKeyed(true);

    if (!audio_.hasOutputDevice()) {
        std::string output_dev = getOutputDeviceName();
        if (!audio_.openOutput(output_dev)) {
            guiLog("%s: openOutput failed for '%s'",
                   context ? context : "TX audio",
                   output_dev.empty() ? "Default" : output_dev.c_str());
            audio_.setRxKeyed(false);
            return false;
        }
    }

    const ptt::PttConfig active_ptt = pttConfigFromSettings(settings_);
    if (active_ptt.mode != ptt::PttMode::None) {
        if (!setPtt(true, context ? context : "tx_start")) {
            audio_.setRxKeyed(false);
            return false;
        }
        if (settings_.tx_delay_ms > 0) {
            SDL_Delay(static_cast<Uint32>(settings_.tx_delay_ms));
        }
    } else {
        ptt_active_ = false;
    }

    std::vector<float> hardware_samples(samples.begin(), samples.end());
    // Software-ALC: connected OFDM data bursts use the closed-loop-walked drive
    // (alc_tx_drive_, clamped [settings baseline, 0.85]); handshake/control/ACK/
    // MC-DPSK keep the configured settings_.tx_drive. One scalar per whole burst —
    // adjustments land between bursts, never inside one.
    const float requested_peak = effectiveTxDriveForContext(context);
    const auto measurement = ultra::sim::normalizeTxBurstForHardware(
        hardware_samples, requested_peak);
    noteTxBurstLevelForPapr(hardware_samples, context);
    if (protocol::connection_policy::softwareAlcEnabled() && context &&
        std::strcmp(context, "TX burst audio") == 0) {
        // This is the last software boundary before the samples enter the audio
        // playback queue.  Log the measurement returned from the operation that
        // actually scaled this burst, rather than merely logging alc_tx_drive_.
        // The campaign can therefore distinguish "the controller moved" from
        // "the transmitted sample vector moved", and any downstream sound-card,
        // radio, or channel-simulator level normalization remains separately
        // observable at the receiver.
        LOG_MODEM(INFO,
                  "ALC-TX-APPLIED: requested=%.3f target=%.3f peak_before=%.6f "
                  "gain=%.6f peak_after=%.6f active=%zu samples=%zu fragment=%d",
                  requested_peak, measurement.target_peak,
                  measurement.peak_before_gain, measurement.gain_to_target,
                  measurement.peak_after_gain, measurement.active_samples,
                  hardware_samples.size(),
                  measurement.burst_fragment_warning ? 1 : 0);
    }
    if (measurement.burst_fragment_warning) {
        LOG_WARN("AUDIO",
                 "%s: hardware TX peak normalization bypassed fragment "
                 "active=%zu minimum=%zu samples=%zu target=%.3f",
                 context ? context : "TX audio",
                 measurement.active_samples,
                 ultra::sim::kTxBurstMinimumActiveSamples,
                 hardware_samples.size(),
                 measurement.target_peak);
    }

    size_t tx_duration_ms = (hardware_samples.size() * 1000) / 48000;
    tx_end_time_ = keyedUntilAfterQueuing(tx_duration_ms);
    tx_in_progress_ = true;

    if (waterfall_) {
        waterfall_->addSamples(hardware_samples.data(), hardware_samples.size());
    }

    if (recording_enabled_) {
        recorded_tx_samples_.insert(recorded_tx_samples_.end(),
                                    hardware_samples.begin(),
                                    hardware_samples.end());
    }

    audio_.startPlayback();
    audio_.queueTxSamples(hardware_samples);
    return true;
}

bool App::startRadioRx() {
    if (!audio_initialized_) {
        guiLog("startRadioRx guard: audio not initialized");
        return false;
    }
    if (simulation_enabled_) {
        guiLog("startRadioRx guard: simulation enabled");
        return false;
    }
    if (radio_rx_enabled_) {
        return true;
    }

    audio_.setInputCaptureMode(
        radio_rx_force_queue_mode_
            ? AudioEngine::InputCaptureMode::Queue
            : AudioEngine::InputCaptureMode::Auto);

    std::string input_dev = getInputDeviceName();
    if (!input_dev.empty()) {
        bool found = false;
        for (const auto& dev : input_devices_) {
            if (dev == input_dev) {
                found = true;
                break;
            }
        }
        if (!found) {
            guiLog("startRadioRx: configured input device missing: '%s', falling back to Default",
                   input_dev.c_str());
            input_dev.clear();
        }
    }
    if (!audio_.openInput(input_dev)) {
        const bool no_endpoint = audio_.lastInputOpenNoEndpoint();
        if (no_endpoint && !radio_rx_waiting_for_device_) {
            guiLog("startRadioRx: no recording device present; RX starts when one is connected");
        } else if (!no_endpoint) {
            guiLog("startRadioRx: openInput failed for '%s'",
                   input_dev.empty() ? "Default" : input_dev.c_str());
        }
        radio_rx_waiting_for_device_ = no_endpoint;
        return false;
    }
    radio_rx_waiting_for_device_ = false;

    // Main thread polls captured samples via pollRadioRx().
    audio_.setRxCallback(AudioEngine::RxCallback{});

    audio_.startCapture();
    if (!audio_.isCapturing()) {
        guiLog("startRadioRx: capture did not start");
        audio_.closeInput();
        return false;
    }
    radio_rx_enabled_ = true;
    radio_rx_started_ms_ = SDL_GetTicks();
    radio_rx_warmup_logged_ = false;
    radio_rx_first_chunk_logged_ = false;
    radio_rx_no_data_deadline_ms_ = radio_rx_started_ms_ + 1000;
    radio_rx_rearm_attempts_ = 0;
    radio_rx_rearm_exhausted_logged_ = false;
    radio_rx_active_device_ = input_dev.empty() ? "Default" : input_dev;
    radio_rx_output_prime_attempted_ = false;
    guiLog("startRadioRx: capture started on '%s'",
           input_dev.empty() ? "Default" : input_dev.c_str());
    guiLog("startRadioRx: input capture backend=%s",
           audio_.isInputQueueMode() ? "queue" : "callback");
    return true;
}

void App::stopRadioRx() {
    audio_.stopCapture();
    audio_.closeInput();
    audio_.setRxCallback(AudioEngine::RxCallback{});
    radio_rx_enabled_ = false;
    radio_rx_started_ms_ = 0;
    radio_rx_warmup_logged_ = false;
    radio_rx_first_chunk_logged_ = false;
    radio_rx_no_data_deadline_ms_ = 0;
    radio_rx_rearm_attempts_ = 0;
    radio_rx_rearm_exhausted_logged_ = false;
    radio_rx_active_device_.clear();
    radio_rx_output_prime_attempted_ = false;
}

void App::pollRadioRx() {
    if (simulation_enabled_) {
        pollOtaRx();
        return;
    }

    if (!audio_initialized_ || simulation_enabled_ || !radio_rx_enabled_) {
        return;
    }

    uint32_t now_ms = SDL_GetTicks();
    if (radio_rx_started_ms_ > 0 && (now_ms - radio_rx_started_ms_) < 200) {
        if (!radio_rx_warmup_logged_) {
            guiLog("pollRadioRx warm-up: delaying modem feed for 200ms after capture start");
            radio_rx_warmup_logged_ = true;
        }
        // Drain a small amount during warm-up to avoid unbounded growth.
        (void)audio_.getRxSamples(2048);
        return;
    }

    // Some Linux/USB stacks can start capture without delivering samples immediately.
    // Rearm capture on the SAME configured device a few times before giving up.
    if (!radio_rx_first_chunk_logged_ &&
        radio_rx_no_data_deadline_ms_ > 0 &&
        now_ms >= radio_rx_no_data_deadline_ms_) {
        SDL_AudioStatus in_status = audio_.getInputStatus();
        const char* in_status_str = (in_status == SDL_AUDIO_PLAYING) ? "playing" :
                                    (in_status == SDL_AUDIO_PAUSED)  ? "paused"  :
                                                                       "stopped";
        guiLog("pollRadioRx: no RX data diagnostics: backend=%s status=%s queued=%u bytes",
               audio_.isInputQueueMode() ? "queue" : "callback",
               in_status_str,
               static_cast<unsigned>(audio_.getQueuedInputBytes()));

#ifndef _WIN32
        // Some USB radio codecs require an active output stream to keep duplex
        // clocking alive. Prime output once before escalating capture recovery.
        if (!radio_rx_output_prime_attempted_) {
            radio_rx_output_prime_attempted_ = true;
            std::string output_dev = getOutputDeviceName();
            if (!audio_.hasOutputDevice()) {
                if (audio_.openOutput(output_dev)) {
                    audio_.startPlayback();  // plays silence until TX queue has data
                    guiLog("pollRadioRx: primed output '%s' to wake duplex capture",
                           output_dev.empty() ? "Default" : output_dev.c_str());
                } else {
                    guiLog("pollRadioRx: output prime failed for '%s'",
                           output_dev.empty() ? "Default" : output_dev.c_str());
                }
            } else {
                audio_.startPlayback();
                guiLog("pollRadioRx: output already open; playback started for duplex prime");
            }
            radio_rx_no_data_deadline_ms_ = now_ms + 1000;
            return;
        }
#endif

        // Linux USB edge case: callback capture can stall until mixer state changes.
        // Fall back to queued capture on the SAME configured device.
#ifndef _WIN32
        if (!radio_rx_force_queue_mode_ && radio_rx_rearm_attempts_ >= 2) {
            guiLog("pollRadioRx: no data on callback capture; switching '%s' to queued capture mode",
                   radio_rx_active_device_.empty() ? "Default" : radio_rx_active_device_.c_str());
            audio_.stopCapture();
            audio_.closeInput();
            radio_rx_enabled_ = false;
            radio_rx_force_queue_mode_ = true;
            if (startRadioRx()) {
                guiLog("pollRadioRx: queued capture fallback armed on '%s'",
                       radio_rx_active_device_.empty() ? "Default" : radio_rx_active_device_.c_str());
                return;
            }
            guiLog("pollRadioRx: queued capture fallback failed on '%s'",
                   radio_rx_active_device_.empty() ? "Default" : radio_rx_active_device_.c_str());
        }
#endif

        if (radio_rx_rearm_attempts_ < 4) {
            radio_rx_rearm_attempts_++;
            guiLog("pollRadioRx: no RX chunks after %ums on '%s'; rearming capture (%d/4)",
                   now_ms - radio_rx_started_ms_,
                   radio_rx_active_device_.empty() ? "Default" : radio_rx_active_device_.c_str(),
                   radio_rx_rearm_attempts_);
            // Escalate from soft pause/unpause to hard close/open on repeated stalls.
            bool hard_reopen = audio_.isInputQueueMode() || radio_rx_rearm_attempts_ >= 3;
            if (hard_reopen) {
                std::string input_dev = getInputDeviceName();
                audio_.stopCapture();
                audio_.closeInput();
                if (!audio_.openInput(input_dev)) {
                    guiLog("pollRadioRx: hard reopen failed for '%s'",
                           input_dev.empty() ? "Default" : input_dev.c_str());
                } else {
                    audio_.setRxCallback(AudioEngine::RxCallback{});
                    audio_.startCapture();
                    guiLog("pollRadioRx: hard reopened input '%s' (backend=%s)",
                           input_dev.empty() ? "Default" : input_dev.c_str(),
                           audio_.isInputQueueMode() ? "queue" : "callback");
                }
            } else {
                audio_.stopCapture();
                audio_.startCapture();
            }
            radio_rx_no_data_deadline_ms_ = now_ms + 1000;
        } else if (!radio_rx_rearm_exhausted_logged_) {
            guiLog("pollRadioRx: still no RX chunks after rearm attempts on '%s'; check OS input level/source",
                   radio_rx_active_device_.empty() ? "Default" : radio_rx_active_device_.c_str());
            radio_rx_rearm_exhausted_logged_ = true;
        }
    }

    // Bounded drain per frame to keep UI responsive while preventing RX backlog.
    constexpr size_t kChunkSamples = 2048;
    constexpr int kMaxChunksPerFrame = 8;
    for (int i = 0; i < kMaxChunksPerFrame; ++i) {
        auto samples = audio_.getRxSamples(kChunkSamples);
        if (samples.empty()) {
            break;
        }

        if (!radio_rx_first_chunk_logged_) {
            guiLog("pollRadioRx: first RX chunk=%zu samples", samples.size());
        }
        if (recording_enabled_) {
            recorded_rx_samples_.insert(recorded_rx_samples_.end(), samples.begin(), samples.end());
        }
        if (isFileCancelAudioDrainActive()) {
            continue;
        }
        feedReceiver(samples);
        if (!radio_rx_first_chunk_logged_) {
            guiLog("pollRadioRx: first RX chunk fed to the %s", monitor_ ? "monitor" : "modem");
        }
        if (!radio_rx_first_chunk_logged_) {
            guiLog("pollRadioRx: first RX chunk modem processing complete");
            radio_rx_first_chunk_logged_ = true;
            radio_rx_no_data_deadline_ms_ = 0;
            radio_rx_rearm_attempts_ = 0;
            radio_rx_rearm_exhausted_logged_ = false;
        }
        if (waterfall_) {
            waterfall_->addSamples(samples.data(), samples.size());
        }
    }
}

// Ask before accepting calls: the setting, or --ask-before-accept for this run only (never saved).
void App::applyCallAcceptance() {
    const bool ask = settings_.ask_before_accepting_calls || options_.ask_before_accept;
    protocol_.setAutoAccept(!ask);
    guiLog("Incoming calls: %s", ask ? "ask before accepting" : "accepted automatically");
}

void App::applyBandwidthSelection(bool narrow_500hz) {
    const uint8_t narrow = static_cast<uint8_t>(protocol::WaveformMode::OFDM_NARROW);
    if (narrow_500hz) {
        settings_.forced_waveform = narrow;
    } else if (settings_.forced_waveform == narrow) {
        settings_.forced_waveform = 0xFF;  // AUTO; an Expert-forced OFDM / DPSK stays forced
    }
    // The same application as the Expert tab's forced waveform (used on the next connect).
    protocol_.setPreferredMode(static_cast<protocol::WaveformMode>(settings_.forced_waveform));
    modem_.setNarrowbandControl(settings_.forced_waveform == narrow);
    settings_.save();
    guiLog("BANDWIDTH: %s", narrow_500hz ? "500 Hz" : "2.8 kHz");
    appendRxLogLine(narrow_500hz ? "[SYS] Bandwidth 500 Hz (OFDM 500 Hz)"
                                 : "[SYS] Bandwidth 2.8 kHz (automatic)");
}

void App::stopTxNow(const char* reason) {
    // Abort protocol-level retransmit/resend timers before clearing audio queues
    // so no new outbound frames are scheduled after operator stop.
    protocol_.abortTxNow();

    size_t dropped_audio = audio_.getTxQueueSize();
    if (dropped_audio > 0) {
        audio_.clearTxQueue();
    }

    tx_in_progress_ = false;
    tx_end_time_ = std::chrono::steady_clock::time_point{};
    releasePtt(reason ? reason : "stop_tx_now");

    // Return to RX immediately after aborting TX.
    if (!simulation_enabled_ && !ptt_active_) {
        audio_.setRxKeyed(false);
    }

    guiLog("STOP TX NOW: reason='%s', dropped_audio=%zu",
           reason, dropped_audio);

    appendRxLogLine("[SYS] TX stopped immediately");
}

OperatorSNRDisplay App::updateSnrBallistics(const OperatorSNRDisplay& raw, bool connected) {
    // Idle/disconnected: no ballistics — the live idle reading is what to show, and the
    // last connected value is stale. Reset so a new connection warms from scratch.
    if (!connected) {
        snr_ballistics_valid_ = false;
        snr_ballistics_have_raw_ = false;
        return raw;
    }

    // Advance the EMA at most once per UI frame (both the channel-status meter and the
    // bottom status line call this in the same frame; only the first advances). And only
    // fold a NEW measurement: between bursts the modem holds the same per-burst sample, so
    // updating every frame would converge to it and defeat the smoothing.
    const int frame = ImGui::GetFrameCount();
    if (frame != snr_ballistics_frame_) {
        snr_ballistics_frame_ = frame;
        if (raw.valid) {
            const bool new_sample =
                !snr_ballistics_have_raw_ || raw.snr_db != snr_ballistics_last_raw_db_;
            if (new_sample) {
                snr_ballistics_last_raw_db_ = raw.snr_db;
                snr_ballistics_have_raw_ = true;
                if (!snr_ballistics_valid_) {
                    snr_ballistics_db_ = raw.snr_db;  // snap on the first sample
                } else {
                    // Mild asymmetry: respond a little faster to a DROP than a rise, so a
                    // genuine fade is shown promptly and we never hold a stale-optimistic
                    // reading, while per-burst spikes are damped. ~3-5 samples to settle.
                    const float alpha = (raw.snr_db < snr_ballistics_db_) ? 0.35f : 0.22f;
                    snr_ballistics_db_ += alpha * (raw.snr_db - snr_ballistics_db_);
                }
                snr_ballistics_valid_ = true;
                snr_ballistics_source_ = raw.source;
            }
        }
        // raw invalid while connected (between-burst gap): HOLD the smoothed value.
    }

    if (!snr_ballistics_valid_) {
        return raw;  // not warmed yet — show whatever raw says (likely "-- dB")
    }
    OperatorSNRDisplay out;
    out.valid = true;
    out.snr_db = snr_ballistics_db_;
    out.source = snr_ballistics_source_;
    return out;
}

void App::renderCompactChannelStatus(const LoopbackStats& stats, Modulation data_mod, CodeRate data_rate,
                                     const protocol::ConnectionStats& conn_stats) {
    // Compact horizontal Channel Status display
    ImGui::BeginChild("ChannelStatus", ImVec2(0, 140), false);

    auto conn_state = protocol_.getState();
    // During an active connection, show the OFDM in-band DECODE SNR (the real link SNR) and hold it
    // through between-burst gaps; when idle/disconnected, prefer the live idle reading (the last
    // OFDM value is stale then).
    const bool prefer_ofdm_snr = (conn_state == protocol::ConnectionState::CONNECTED);
    const auto operator_snr =
        updateSnrBallistics(selectOperatorSNRDisplay(stats, prefer_ofdm_snr), prefer_ofdm_snr);

    // Row 1: Connection state + Channel Quality (only when connected) + SNR bar
    if (conn_state == protocol::ConnectionState::DISCONNECTED) {
        // Not connected - show idle state
        ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "IDLE");
        ImGui::SameLine();
        ImGui::TextDisabled("[Standby]");
        ImGui::SameLine();
        ImGui::Text("%s:", operator_snr.valid
                    ? snrSourceDisplayLabel(operator_snr.source) : "SNR");
        ImGui::SameLine();
        ImVec4 snr_color = ImVec4(0.3f, 0.3f, 0.3f, 1.0f);
        float snr_normalized = 0.0f;
        char snr_text[24];
        snprintf(snr_text, sizeof(snr_text), "-- dB");
        if (operator_snr.valid) {
            snr_normalized = std::max(0.0f, std::min(1.0f, operator_snr.snr_db / 40.0f));
            if (operator_snr.snr_db >= 25.0f) {
                snr_color = ImVec4(0.2f, 1.0f, 0.2f, 1.0f);
            } else if (operator_snr.snr_db >= 15.0f) {
                snr_color = ImVec4(0.8f, 0.8f, 0.0f, 1.0f);
            } else {
                snr_color = ImVec4(1.0f, 0.4f, 0.2f, 1.0f);
            }
            snprintf(snr_text, sizeof(snr_text), "%.1f dB", operator_snr.snr_db);
        }
        ImGui::PushStyleColor(ImGuiCol_PlotHistogram, snr_color);
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        ImGui::ProgressBar(snr_normalized, ImVec2(-1, 16), snr_text);
        ImGui::PopStyleColor();
    } else if (conn_state == protocol::ConnectionState::CONNECTING) {
        // Connecting - show our outgoing mode, no channel quality yet
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "CALL");
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "[Connecting...]");
        ImGui::SameLine();
        ImGui::Text("SNR:");
        ImGui::SameLine();
        // Animated/pulsing bar to show activity
        ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImVec4(1.0f, 0.8f, 0.2f, 1.0f));
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        ImGui::ProgressBar(0.3f, ImVec2(-1, 16), "awaiting...");
        ImGui::PopStyleColor();
    } else if (conn_state == protocol::ConnectionState::DISCONNECTING) {
        // Disconnecting
        ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.2f, 1.0f), "DISC");
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.2f, 1.0f), "[Disconnecting...]");
        ImGui::SameLine();
        ImGui::Text("SNR:");
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImVec4(1.0f, 0.5f, 0.2f, 1.0f));
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        ImGui::ProgressBar(0.5f, ImVec2(-1, 16), "closing...");
        ImGui::PopStyleColor();
    } else {
        // CONNECTED - show remote mode (their view) AND our SNR (our view)
        // Row 1: Remote's negotiated mode + implied channel condition
        auto waveform = modem_.getWaveformMode();
        const char* wf_str = waveformDisplayName(waveform);
        ImVec4 wf_color = (waveform == protocol::WaveformMode::OFDM_CHIRP) ? ImVec4(0.4f, 0.8f, 1.0f, 1.0f) :
                          (waveform == protocol::WaveformMode::MC_DPSK) ? ImVec4(0.8f, 0.8f, 0.4f, 1.0f) :
                          (waveform == protocol::WaveformMode::MFSK) ? ImVec4(0.8f, 0.4f, 0.8f, 1.0f) :
                                                                       ImVec4(0.6f, 0.6f, 0.6f, 1.0f);
        ImGui::Text("RX:");
        ImGui::SameLine();
        ImGui::TextColored(wf_color, "%s", wf_str);
        ImGui::SameLine();

        // Show mode-appropriate settings
        ImVec4 mode_quality_color;
        const char* mode_quality = "Good";

        // Channel-class label (task #43). The raw fading_index CANNOT separate Good from Moderate
        // (both ~0.55) and is idle-biased (reads ~AWGN in the gaps between bursts) — so it is NOT a
        // trustworthy class and we deliberately do NOT paint it. We show a class ONLY when the
        // Doppler-coherence discriminator is valid AND confident (Good >= kCoherenceGoodThreshold,
        // Moderate <= kCoherenceModerateThreshold); that verdict is the slow channel-state estimate
        // and we hold it through between-burst gaps (it overrides the idle AWGN reading; the disc
        // resets on disconnect/mode-change so it can't go stale). Until then — warmup (~60-90s of
        // OFDM data needed to validate) or the uncertain dead zone — show a dim "acquiring" rather
        // than blink the blind raw class. (Idle/disconnected shows IDLE in the branch above.)
        bool coh_confident = false;
        if (modem_.getDopplerCoherenceValid()) {
            const float coh = modem_.getDopplerCoherenceScore();
            if (coh >= protocol::connection_policy::kCoherenceGoodThreshold) {
                mode_quality = fadingToQualityWithColor(
                    protocol::connection_policy::kRepresentativeGoodFadingIndex, mode_quality_color);
                coh_confident = true;
            } else if (coh <= protocol::connection_policy::kCoherenceModerateThreshold) {
                mode_quality = fadingToQualityWithColor(
                    protocol::connection_policy::kRepresentativeModerateFadingIndex, mode_quality_color);
                coh_confident = true;
            }
        }
        // No confident class: show nothing. "[acquiring]" beside a rung that is decoding read as
        // "sync not acquired yet" for a whole transfer (the discriminator needs 60-90 s of OFDM).

        if (waveform == protocol::WaveformMode::MC_DPSK) {
            // For MC-DPSK, just show carrier count (DQPSK R1/4 is implicit)
            int carriers = modem_.getMCDPSKCarriers();
            ImGui::Text("%d carriers", carriers);
        } else {
            // §14.36: show the LIVE decoder rate/mod (reflects the descriptor-
            // driven mid-transfer switch from adaptive bursts). When it differs
            // from the negotiated baseline (data_mod / data_rate), highlight the
            // drop in yellow so the operator can SEE the modem adapting in real
            // time — restores to normal color when it climbs back.
            const auto [live_mod, live_rate] = modem_.getDecoderDataMode();
            const bool adapted = (live_mod != data_mod) || (live_rate != data_rate);
            if (adapted) {
                ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.2f, 1.0f),
                                   "%s %s", modulationToString(live_mod),
                                   codeRateToString(live_rate));
            } else {
                ImGui::Text("%s %s", modulationToString(live_mod),
                            codeRateToString(live_rate));
            }
        }
        if (coh_confident) {
            ImGui::SameLine();
            ImGui::TextColored(mode_quality_color, "[%s]", mode_quality);
        }

        // Row 2: Our SNR measurement
        const bool connected_snr_valid = operator_snr.valid || connected_peer_snr_valid_;
        const float connected_snr_db = operator_snr.valid
            ? operator_snr.snr_db
            : connected_peer_snr_db_;
        const char* connected_snr_label = operator_snr.valid
            ? snrSourceDisplayLabel(operator_snr.source)
            : "peer SNR";
        ImVec4 sync_color = stats.synced ? ImVec4(0.2f, 1.0f, 0.2f, 1.0f) : ImVec4(0.5f, 0.5f, 0.5f, 1.0f);
        ImGui::TextColored(sync_color, "%s", stats.synced ? "SYNC" : "----");
        ImGui::SameLine();
        ImGui::Text("%s:", connected_snr_valid ? connected_snr_label : "SNR");
        ImGui::SameLine();

        // SNR bar - color indicates signal strength
        float snr_normalized = connected_snr_valid
            ? std::max(0.0f, std::min(1.0f, connected_snr_db / 40.0f))
            : 0.0f;
        // Color based on SNR value (green=good signal, yellow=moderate, red=weak)
        ImVec4 snr_color;
        if (!connected_snr_valid) {
            snr_color = ImVec4(0.3f, 0.3f, 0.3f, 1.0f);
        } else if (connected_snr_db >= 25.0f) {
            snr_color = ImVec4(0.2f, 1.0f, 0.2f, 1.0f);  // Green
        } else if (connected_snr_db >= 15.0f) {
            snr_color = ImVec4(0.8f, 0.8f, 0.0f, 1.0f);  // Yellow
        } else {
            snr_color = ImVec4(1.0f, 0.4f, 0.2f, 1.0f);  // Orange-red
        }
        ImGui::PushStyleColor(ImGuiCol_PlotHistogram, snr_color);
        char snr_text[40];
        if (connected_snr_valid) {
            // The measured SNR, nothing else: the "~X dial" companion mapped it to the simulator's
            // dial (the gate's --snr-db), a calibration convention with no meaning on a radio.
            snprintf(snr_text, sizeof(snr_text), "%.1f dB", connected_snr_db);
        } else {
            snprintf(snr_text, sizeof(snr_text), "-- dB");
        }
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        ImGui::ProgressBar(snr_normalized, ImVec2(-1, 16), snr_text);
        ImGui::PopStyleColor();

        // §14.36 adaptive-rate observability: pre-FEC decode headroom
        // (quality 0..1; we show it as a green→red bar + the % "headroom") plus
        // the most recent adaptive action ("rate R3/4 -> R2/3 (q=0.18)" / "hold
        // R3/4 (q=0.85)").
        {
            const float q = protocol_.lastGroupQuality();    // <0 = no sample yet
            const std::string action = protocol_.lastAdaptiveAction();
            ImGui::TextDisabled("Adapt:");
            ImGui::SameLine();
            if (q < 0.0f) {
                ImGui::TextDisabled("waiting for first group...");
            } else {
                // Map headroom -> color: green=lots of room (q>=0.7), yellow=okay
                // (0.25-0.7), red=at the cliff (<0.25). Same thresholds the
                // RateController uses to decide climb/drop, so the bar shows
                // operationally where the link is sitting on the rate ladder.
                ImVec4 q_color;
                if (q >= 0.70f)      q_color = ImVec4(0.2f, 1.0f, 0.2f, 1.0f);
                else if (q >= 0.25f) q_color = ImVec4(1.0f, 0.85f, 0.2f, 1.0f);
                else                 q_color = ImVec4(1.0f, 0.4f, 0.3f, 1.0f);
                ImGui::PushStyleColor(ImGuiCol_PlotHistogram, q_color);
                char qtxt[40];
                snprintf(qtxt, sizeof(qtxt), "%.0f%% headroom", q * 100.0f);
                ImGui::ProgressBar(std::max(0.0f, std::min(1.0f, q)),
                                   ImVec2(-1, 12), qtxt);
                ImGui::PopStyleColor();
                if (!action.empty()) {
                    // Color the line by whether the controller dropped, held,
                    // or climbed — a glanceable "what just happened" cue.
                    ImVec4 act_color;
                    if (action.find("-> R1_4") != std::string::npos ||
                        action.find("-> R1/4") != std::string::npos ||
                        action.find("-> R1/2") != std::string::npos ||
                        action.find("-> R2/3") != std::string::npos) {
                        // "rate X -> Y" — direction depends on ladder order.
                        // Detect drop vs climb by which rate appears second.
                        const auto arrow = action.find("->");
                        const bool to_lower = (arrow != std::string::npos) &&
                            (action.find("R1/4", arrow) != std::string::npos ||
                             action.find("R1/2", arrow) != std::string::npos);
                        act_color = to_lower ? ImVec4(1.0f, 0.6f, 0.2f, 1.0f)   // dropping (orange)
                                             : ImVec4(0.5f, 1.0f, 0.6f, 1.0f);  // climbing (green)
                    } else if (action.rfind("hold", 0) == 0) {
                        act_color = ImVec4(0.6f, 0.7f, 0.9f, 1.0f);             // holding (blue)
                    } else {
                        act_color = ImVec4(0.7f, 0.7f, 0.7f, 1.0f);
                    }
                    ImGui::TextColored(act_color, "%s", action.c_str());
                }
            }
        }
    }

    // Row 2: Waveform + Mode (for non-connected states only)
    if (conn_state == protocol::ConnectionState::DISCONNECTED) {
        // Show default connect waveform (DPSK R1/4)
        auto connect_wf = protocol_.getConnectWaveform();
        const char* wf_str = waveformDisplayName(connect_wf);
        const bool narrow_selected =
            settings_.forced_waveform == static_cast<uint8_t>(protocol::WaveformMode::OFDM_NARROW);
        ImGui::TextDisabled("%s R1/4 (default)%s", wf_str, narrow_selected ? " - 500 Hz" : "");
    } else if (conn_state == protocol::ConnectionState::CONNECTING) {
        // Show actual waveform being used for connection attempt (always R1/4)
        auto connect_wf = protocol_.getConnectWaveform();
        const char* wf_str = waveformDisplayName(connect_wf);
        ImVec4 wf_color = (connect_wf == protocol::WaveformMode::OFDM_CHIRP) ? ImVec4(0.4f, 0.8f, 1.0f, 1.0f) :
                          (connect_wf == protocol::WaveformMode::MC_DPSK) ? ImVec4(0.8f, 0.8f, 0.4f, 1.0f) :
                          (connect_wf == protocol::WaveformMode::MFSK) ? ImVec4(0.8f, 0.4f, 0.8f, 1.0f) :
                                                                         ImVec4(0.6f, 0.6f, 0.6f, 1.0f);
        ImGui::TextColored(wf_color, "%s R1/4 (calling)", wf_str);
    }
    // Connected state already shows mode in Row 1

    // Row 3: Modem frame stats
    if (stats.frames_sent > 0 || stats.frames_received > 0) {
        ImGui::Text("TX:%d RX:%d", stats.frames_sent, stats.frames_received);
        if (stats.frames_failed > 0) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "(%d fail)", stats.frames_failed);
        }
    } else if (conn_state == protocol::ConnectionState::DISCONNECTED) {
        ImGui::TextDisabled("Ready to connect");
    }

    // Row 4: ARQ health (control-path reliability visibility)
    const auto& arq = conn_stats.arq;
    bool has_arq_activity =
        arq.frames_sent > 0 || arq.frames_received > 0 || arq.acks_sent > 0 || arq.acks_received > 0 ||
        arq.retransmissions > 0 || arq.timeouts > 0;
    if (has_arq_activity) {
        ImVec4 arq_color = (arq.failed > 0 || arq.timeouts > 0) ? ImVec4(1.0f, 0.4f, 0.4f, 1.0f) :
                           (arq.retransmissions > 0) ? ImVec4(0.9f, 0.8f, 0.3f, 1.0f) :
                           ImVec4(0.7f, 0.7f, 0.7f, 1.0f);
        // Two compact lines so every counter is visible in the narrow left panel
        // (TextColored does not wrap; a single line clips nack/dupACK/fail).
        char arq_l1[128];
        snprintf(arq_l1, sizeof(arq_l1), "ARQ retx:%d to:%d fast:%d",
                 arq.retransmissions, arq.timeouts, arq.retransmissions_fast_hole);
        ImGui::TextColored(arq_color, "%s", arq_l1);
        char arq_l2[128];
        snprintf(arq_l2, sizeof(arq_l2), "  probe:%d nack:%d dup:%d fail:%d",
                 arq.retransmissions_hole_probe, arq.retransmissions_nack,
                 arq.duplicate_acks_ignored, arq.failed);
        ImVec4 arq_l2_color = (arq.failed > 0) ? ImVec4(1.0f, 0.3f, 0.3f, 1.0f) : arq_color;
        ImGui::TextColored(arq_l2_color, "%s", arq_l2);
        if (arq.failed > diagnostics_last_arq_failed_) {
            diagnostics_last_arq_failed_ = arq.failed;
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "fault", "fault.triggered",
                "{\"reason\":\"arq_failed_increment\",\"policy\":\"emit_only\"}");
        }
    }

    ImGui::EndChild();
}

void App::renderOperateTab() {
    // ========================================
    // TOP SECTION: Connection Controls (compact)
    // ========================================

    if (simulation_enabled_) {
        const auto ota_status = ota_audio_ ? ota_audio_->status() : OtaAudioStatus{};
        const ImVec4 color =
            ota_status.state == OtaAudioConnectionState::Connected ? ImVec4(0.2f, 1.0f, 0.2f, 1.0f) :
            ota_status.state == OtaAudioConnectionState::Failed ? ImVec4(1.0f, 0.35f, 0.3f, 1.0f) :
                                                                 ImVec4(1.0f, 0.8f, 0.2f, 1.0f);
        ImGui::TextColored(color, "OTASim: %s", ota_status.text.c_str());
        if (recording_enabled_) {
            ImGui::SameLine();
            const size_t total_rec = recorded_rx_samples_.size() + recorded_tx_samples_.size();
            ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "[REC %.1fs]", total_rec / 48000.0f);
        }
    }

    // Audio initialization (only when not in simulation)
    if (!simulation_enabled_ && !audio_initialized_) {
        if (deferred_audio_auto_init_pending_) {
            ImGui::TextDisabled("Starting audio...");
            if (ImGui::Button("Start Audio Now", ImVec2(-1, 28))) {
                deferred_audio_auto_init_deadline_ms_ = 0;
            }
        } else {
            if (ImGui::Button("Initialize Audio", ImVec2(-1, 28))) {
                initAudio();
            }
        }
        return;
    }

    // ========================================
    // Connection Row: Callsign input + buttons
    // ========================================
    // A callsign the protocol carries exactly (INV-CALLSIGN-CODEC-001); anything else is refused, never cut.
    bool has_callsign = protocol::isValidCallsign(
        std::string(settings_.callsign, boundedCStringLen(settings_.callsign)));
    auto conn_state = protocol_.getState();

    // Status line
    if (!simulation_enabled_ && !radio_rx_enabled_) {
        ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.2f, 1.0f), "OFFLINE");
        ImGui::SameLine();
        if (ImGui::SmallButton("Start RX")) {
            if (!audio_initialized_) initAudio();
            startRadioRx();
        }
        if (radio_rx_waiting_for_device_) {
            ImGui::SameLine();
            ImGui::TextDisabled("no recording device");
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Windows/OS reports no audio input. Connect the radio's audio\n"
                                  "interface; listening starts automatically when it appears.");
            }
        }
    } else {
        ImVec4 state_color;
        const char* state_icon;
        switch (conn_state) {
            case protocol::ConnectionState::CONNECTED:
                state_color = ImVec4(0.2f, 1.0f, 0.2f, 1.0f);
                state_icon = "CONNECTED";
                break;
            case protocol::ConnectionState::CONNECTING:
                state_color = ImVec4(1.0f, 1.0f, 0.2f, 1.0f);
                state_icon = "CONNECTING...";
                break;
            case protocol::ConnectionState::DISCONNECTING:
                state_color = ImVec4(1.0f, 1.0f, 0.2f, 1.0f);
                state_icon = "DISCONNECTING...";
                break;
            default:
                state_color = ImVec4(0.3f, 0.8f, 1.0f, 1.0f);
                state_icon = simulation_enabled_ ? "OTASIM" : "LISTENING";
                if (monitor_) {
                    state_color = ImVec4(0.85f, 0.6f, 1.0f, 1.0f);
                    state_icon = "MONITORING (never transmits)";
                }
                break;
        }
        ImGui::TextColored(state_color, "%s", state_icon);
        if (conn_state == protocol::ConnectionState::CONNECTED) {
            ImGui::SameLine();
            ImGui::Text("to %s", ultra::displaySafeCallsign(protocol_.getRemoteCallsign()).c_str());
        }
    }

    // My callsign
    if (has_callsign) {
        ImGui::SameLine(ImGui::GetContentRegionAvail().x - 100);
        ImGui::TextDisabled("My: %s", settings_.callsign);
    }

    // Connect to row: [Bandwidth] [callsign] [Connect] [Disconnect] [STOP TX]
    {
        const bool narrow_selected =
            settings_.forced_waveform == static_cast<uint8_t>(protocol::WaveformMode::OFDM_NARROW);
        int bw_idx = narrow_selected ? 1 : 0;
        const char* bw_items[] = {"2.8 kHz", "500 Hz"};
        ImGui::BeginDisabled(conn_state != protocol::ConnectionState::DISCONNECTED);
        ImGui::SetNextItemWidth(80);
        if (ImGui::Combo("##bandwidth", &bw_idx, bw_items, 2)) {
            applyBandwidthSelection(bw_idx == 1);
        }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip(
                "Bandwidth of the QSO you call.\n"
                "2.8 kHz: automatic - the full SSB channel (OFDM data 140-2906 Hz),\n"
                "fastest when the band has room.\n"
                "500 Hz: the handshake and the data stay inside 500 Hz - for a crowded\n"
                "band or a narrow IF filter (set the radio's passband to ~1250-1750 Hz\n"
                "audio). The rate still adapts within 500 Hz.\n"
                "An incoming call is answered in whatever bandwidth it arrives.");
        }
        ImGui::SameLine();
    }
    ImGui::SetNextItemWidth(120);
    ImGui::InputText("##remotecall", remote_callsign_, sizeof(remote_callsign_),
                     ImGuiInputTextFlags_CharsUppercase);
    const auto remote_parse =
        protocol::parseCallsign(std::string_view(remote_callsign_, boundedCStringLen(remote_callsign_)));
    if (!remote_parse.call && boundedCStringLen(remote_callsign_) > 0 && ImGui::IsItemHovered()) {
        ImGui::SetTooltip("%s", remote_parse.reason.c_str());
    }
    ImGui::SameLine();

    float btn_w = 80;
    const bool ota_ready = !simulation_enabled_ || (ota_audio_ && ota_audio_->isConnected());
    ImGui::BeginDisabled(conn_state != protocol::ConnectionState::DISCONNECTED ||
                         !has_callsign || !remote_parse.call ||
                         !ota_ready || monitor_ != nullptr);
    if (ImGui::Button("Connect", ImVec2(btn_w, 0))) {
        guiLog("Connect clicked: simulation=%d, remote='%s'", simulation_enabled_, remote_callsign_);
        if (!simulation_enabled_ && !radio_rx_enabled_) {
            if (!audio_initialized_) initAudio();
            startRadioRx();
        }
        std::string remote_call(remote_callsign_, boundedCStringLen(remote_callsign_));
        protocol_.connect(remote_call);
    }
    ImGui::EndDisabled();
    ImGui::SameLine();

    ImGui::BeginDisabled(conn_state == protocol::ConnectionState::DISCONNECTED);
    if (ImGui::Button("Disconnect", ImVec2(btn_w, 0))) {
        guiLog("DISCONNECT BUTTON: Pressed, modem connected_=%d, waveform_mode_=%d",
               modem_.isConnected() ? 1 : 0, static_cast<int>(modem_.getWaveformMode()));
        protocol_.disconnect();
    }
    ImGui::EndDisabled();

    ImGui::SameLine();
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.78f, 0.18f, 0.18f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.88f, 0.24f, 0.24f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.68f, 0.14f, 0.14f, 1.0f));
    if (ImGui::Button("STOP TX", ImVec2(110, 0))) {
        stopTxNow("operator_button");
    }
    ImGui::PopStyleColor(3);

    // Monitor mode: hear every station on the frequency, answer none, never transmit.
    ImGui::SameLine();
    {
        const bool monitoring = monitor_ != nullptr;
        ImGui::BeginDisabled(!monitoring && conn_state != protocol::ConnectionState::DISCONNECTED);
        if (monitoring) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.45f, 0.25f, 0.6f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.55f, 0.32f, 0.72f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.38f, 0.2f, 0.5f, 1.0f));
        }
        if (ImGui::Button(monitoring ? "Monitor: ON" : "Monitor", ImVec2(100, 0))) {
            setMonitorMode(!monitoring);
        }
        if (monitoring) ImGui::PopStyleColor(3);
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip(monitoring
                                  ? "Monitoring: every station heard is decoded in the Monitor\n"
                                    "window. This station answers nothing and never transmits.\n"
                                    "Click to stop and take calls again."
                                  : "Listen to every station on the frequency and decode what\n"
                                    "they send (any waveform, both bandwidths). While it is on,\n"
                                    "this station answers nothing and never transmits.\n"
                                    "Not during a call or a session.");
        }
        if (monitoring) {
            ImGui::SameLine();
            if (ImGui::SmallButton(show_monitor_window_ ? "Hide log" : "Show log")) {
                show_monitor_window_ = !show_monitor_window_;
            }
        }
    }

    // Stop button for real audio
    if (!simulation_enabled_ && radio_rx_enabled_) {
        ImGui::SameLine();
        if (ImGui::SmallButton("Stop RX")) {
            stopRadioRx();
            audio_.stopPlayback();
            audio_.closeOutput();
        }
    }

    // Incoming call notification
    std::string pending_call_snapshot;
    {
        std::lock_guard<std::mutex> lock(rx_log_mutex_);
        pending_call_snapshot = pending_incoming_call_;
    }
    if (!pending_call_snapshot.empty()) {
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.0f, 1.0f),
                           "Incoming from %s!", pending_call_snapshot.c_str());
        ImGui::SameLine();
        // The prompt goes first: the answer's own withdrawal notice must not read as the
        // caller's.
        const bool accept = ImGui::SmallButton("Accept");
        ImGui::SameLine();
        const bool reject = ImGui::SmallButton("Reject");
        if (accept || reject) {
            {
                std::lock_guard<std::mutex> lock(rx_log_mutex_);
                pending_incoming_call_.clear();
            }
            const bool taken = accept ? protocol_.acceptCall() : protocol_.rejectCall();
            appendRxLogLine(!taken  ? "[SYS] The call is no longer waiting"
                            : accept ? "[SYS] Call from " + pending_call_snapshot + " accepted"
                                     : "[SYS] Call from " + pending_call_snapshot + " rejected");
        }
    }

    // Audio level meter (compact, only when RX active)
    if (!simulation_enabled_ && radio_rx_enabled_) {
        float input_level = audio_.getInputLevel();
        float input_db = (input_level > 0.0001f) ? 20.0f * log10f(input_level) : -80.0f;
        float level_normalized = (input_db + 60.0f) / 60.0f;
        level_normalized = std::max(0.0f, std::min(1.0f, level_normalized));
        ImVec4 level_color = (level_normalized > 0.8f) ? ImVec4(1.0f, 0.3f, 0.3f, 1.0f) :
                             (level_normalized > 0.5f) ? ImVec4(1.0f, 1.0f, 0.3f, 1.0f) :
                                                         ImVec4(0.3f, 1.0f, 0.3f, 1.0f);
        ImGui::PushStyleColor(ImGuiCol_PlotHistogram, level_color);
        ImGui::ProgressBar(level_normalized, ImVec2(100, 14), "");
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::TextDisabled("%.0fdB", input_db);
        if (modem_.isSynced()) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "SIGNAL");
        }
    }

    ImGui::Separator();

    // ========================================
    // MESSAGE LOG (takes most of the space)
    // ========================================
    ImGui::Text("Message Log");
    ImGui::SameLine();
    if (ImGui::SmallButton("Clear")) clearRxLog();
    auto rx_log_snapshot = snapshotRxLog();
    ImGui::SameLine();
    if (ImGui::SmallButton("Copy")) {
        std::string all_log;
        for (const auto& msg : rx_log_snapshot) all_log += msg + "\n";
        ImGui::SetClipboardText(all_log.c_str());
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Report...")) {
        diagnostics_report_popup_open_ = true;
    }
    ImGui::SameLine();
    auto mstats = modem_.getStats();
    ImGui::TextDisabled("TX:%d RX:%d", mstats.frames_sent, mstats.frames_received);

    // Calculate remaining height for message log (leave space for TX and file transfer)
    float bottom_section_height = 130;  // TX input + File transfer
    float log_height = ImGui::GetContentRegionAvail().y - bottom_section_height;
    if (log_height < 100) log_height = 100;  // Minimum height

    ImGui::BeginChild("RXLogRadio", ImVec2(-1, log_height), true);
    // Auto-scroll only when the operator is already parked at the bottom. The
    // check uses last frame's scroll extent (rows for this frame are not
    // submitted yet), so if the user scrolled up to read history we leave their
    // position untouched. The old code called SetScrollHereY() unconditionally
    // every frame, which re-pinned to the bottom and made it impossible to
    // scroll back up at all.
    const bool rx_log_stick_bottom =
        ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 2.0f;
    for (const auto& msg : rx_log_snapshot) {
        ImVec4 color(0.7f, 0.7f, 0.7f, 1.0f);
        if (operatorLineStartsWith(msg, "TX #") ||
            operatorLineStartsWith(msg, "[TX]")) {
            color = ImVec4(0.35f, 0.95f, 0.45f, 1.0f);
        } else if (operatorLineStartsWith(msg, "OK #")) {
            color = ImVec4(0.35f, 0.65f, 1.0f, 1.0f);
        } else if (operatorLineStartsWith(msg, "FAIL ")) {
            color = ImVec4(1.0f, 0.35f, 0.2f, 1.0f);
        } else if (operatorLineStartsWith(msg, "[RX")) {
            color = ImVec4(0.35f, 0.95f, 0.95f, 1.0f);
        } else if (operatorLineStartsWith(msg, "[SIM") ||
                   operatorLineStartsWith(msg, "[OTASIM")) {
            color = ImVec4(1.0f, 0.8f, 0.3f, 1.0f);
        } else if (operatorLineStartsWith(msg, "[SYS")) {
            color = ImVec4(0.8f, 0.8f, 0.8f, 1.0f);
        } else if (msg.find("[FAILED]") != std::string::npos) {
            color = ImVec4(1.0f, 0.4f, 0.4f, 1.0f);
        }
        ImGui::PushStyleColor(ImGuiCol_Text, color);
        ImGui::TextWrapped("%s", msg.c_str());
        ImGui::PopStyleColor();
    }
    if (rx_log_stick_bottom) ImGui::SetScrollHereY(1.0f);
    ImGui::EndChild();

    // ========================================
    // BOTTOM SECTION: TX Input + File Transfer
    // ========================================
    ImGui::Separator();

    // TX Message Input
    if (tx_in_progress_) {
        if (simulation_enabled_) {
            if (std::chrono::steady_clock::now() >= tx_end_time_) {
                tx_in_progress_ = false;
            }
        } else if (audio_.isTxPlayedOut()) {
            // The transmission is over when its last sample is on the air, not when the queue
            // empties: up to two device periods later (INV-TX-AIR-END-001; at the default period
            // the queue rule dropped PTT ~100-275 ms before the audio ended,
            // BUG-PTT-RELEASE-BEFORE-AIR-END). The PTT tail covers the device's own latency.
            tx_in_progress_ = false;
            if (ptt_active_) {
                ptt_release_pending_ = true;
                ptt_release_deadline_ms_ = SDL_GetTicks() + static_cast<uint32_t>(std::max(0, settings_.tx_tail_ms));
            } else {
                audio_.setRxKeyed(false);
            }
        }
    }

    if (ptt_release_pending_ && !simulation_enabled_ &&
        SDL_TICKS_PASSED(SDL_GetTicks(), ptt_release_deadline_ms_)) {
        releasePtt("tx_tail_elapsed");
        audio_.setRxKeyed(false);
    }
    // The receiver is keyed exactly while this station transmits (its audio playing, or PTT held):
    // whichever path ended the transmission, the received audio comes back with it.
    if (!simulation_enabled_ && audio_.rxKeyed() && !tx_in_progress_ && !ptt_active_) {
        audio_.setRxKeyed(false);
    }

    // Connection/accept/exit conveniences do not own the payload plane. Keep
    // manual message/file controls available unless automation can itself submit
    // or cancel application data.
    const bool scenario_drives_payload =
        !options_.auto_send_file.empty() ||
        !options_.auto_send_message.empty() ||
        !options_.auto_reply_message.empty() ||
        options_.auto_cancel_file_after_sec > 0;
    const bool file_transfer_busy = protocol_.isFileTransferInProgress();
    const bool tx_inprog = tx_in_progress_.load();
    const size_t tx_text_len = boundedCStringLen(tx_text_buffer_);
    const size_t tx_backlog_bytes = protocol_.getTxBacklogBytes();
    const bool connected_now = protocol_.isConnected();
    const bool would_enable_send =
        !file_transfer_busy && !tx_inprog && tx_text_len > 0 && connected_now &&
        tx_backlog_bytes == 0;
    const bool can_send = !scenario_drives_payload && would_enable_send;

    if (!send_btn_log_valid_ ||
        send_btn_log_enabled_ != can_send ||
        send_btn_log_scenario_ != scenario_drives_payload ||
        send_btn_log_file_busy_ != file_transfer_busy ||
        send_btn_log_tx_inprog_ != tx_inprog ||
        send_btn_log_textlen_ != tx_text_len ||
        send_btn_log_backlog_bytes_ != tx_backlog_bytes ||
        send_btn_log_connected_ != connected_now ||
        send_btn_log_would_enable_ != would_enable_send) {
        guiLog("SEND_BTN enabled=%d scenario=%d file_busy=%d tx_inprog=%d textlen=%zu backlog=%zu connected=%d would_enable=%d",
               can_send ? 1 : 0,
               scenario_drives_payload ? 1 : 0,
               file_transfer_busy ? 1 : 0,
               tx_inprog ? 1 : 0,
               tx_text_len,
               tx_backlog_bytes,
               connected_now ? 1 : 0,
               would_enable_send ? 1 : 0);
        send_btn_log_valid_ = true;
        send_btn_log_enabled_ = can_send;
        send_btn_log_scenario_ = scenario_drives_payload;
        send_btn_log_file_busy_ = file_transfer_busy;
        send_btn_log_tx_inprog_ = tx_inprog;
        send_btn_log_textlen_ = tx_text_len;
        send_btn_log_backlog_bytes_ = tx_backlog_bytes;
        send_btn_log_connected_ = connected_now;
        send_btn_log_would_enable_ = would_enable_send;
    }

    // Operator text messages are intentionally capped at 255 bytes by the
    // 256-byte NUL-terminated compose buffer. Keep one payload outstanding at a
    // time so a message and file cannot share ambiguous ARQ completion state.
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - 90);
    const bool send_on_enter =
        ImGui::InputText("##txinput", tx_text_buffer_, sizeof(tx_text_buffer_),
                         ImGuiInputTextFlags_EnterReturnsTrue);
    ImGui::SameLine();

    const ImVec4 send_color = can_send
        ? ImVec4(0.3f, 0.6f, 0.3f, 1.0f)
        : ImVec4(0.4f, 0.4f, 0.4f, 1.0f);
    ImGui::PushStyleColor(ImGuiCol_Button, send_color);
    ImGui::BeginDisabled(!can_send);
    const bool send_clicked = ImGui::Button("Send##msg", ImVec2(80, 0));
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
        if (file_transfer_busy) {
            ImGui::SetTooltip("File transfer in progress - cancel it before sending a message.");
        } else if (tx_backlog_bytes != 0 || tx_inprog) {
            ImGui::SetTooltip("Wait for the current transmission to finish.");
        }
    }
    // InputText mutates the buffer after can_send was sampled above. Let the
    // handler re-check current state so Enter on a previously empty composer
    // submits immediately instead of requiring a second key press.
    if (send_clicked || send_on_enter) {
        sendMessage();
    }
    ImGui::EndDisabled();
    ImGui::PopStyleColor();

    // File Transfer (compact row)
    if (protocol_.isFileTransferInProgress()) {
        auto progress = protocol_.getFileProgress();
        ImGui::TextColored(progress.is_sending ? ImVec4(0.5f, 0.8f, 1.0f, 1.0f) : ImVec4(0.5f, 1.0f, 0.5f, 1.0f),
            "%s: %s", progress.is_sending ? "TX" : "RX", progress.filename.c_str());
        ImGui::SameLine();
        // Bar reflects the TRUE received total (contiguous + SR-ARQ out-of-order buffered).
        ImGui::ProgressBar(progress.receivedPercentage() / 100.0f, ImVec2(100, 16));
        ImGui::SameLine();
        const float kKB = 1024.0f;
        if (progress.is_sending) {
            // TX: received == transferred (sender's acked offset).
            if (progress.total_bytes >= 1024)
                ImGui::Text("%.1f/%.1f KB (%.0f%%)",
                    progress.transferred_bytes / kKB, progress.total_bytes / kKB,
                    progress.percentage());
            else
                ImGui::Text("%u/%u B (%.0f%%)",
                    progress.transferred_bytes, progress.total_bytes,
                    progress.percentage());
        } else {
            // RX: actual bytes received, with the contiguous (file-safe) % alongside —
            // the gap between "rcvd" and "asm" is the SR-ARQ recovery in flight.
            if (progress.total_bytes >= 1024)
                ImGui::Text("%.1f/%.1f KB (%.0f%% rcvd, %.0f%% asm)",
                    progress.received_bytes / kKB, progress.total_bytes / kKB,
                    progress.receivedPercentage(), progress.percentage());
            else
                ImGui::Text("%u/%u B (%.0f%% rcvd, %.0f%% asm)",
                    progress.received_bytes, progress.total_bytes,
                    progress.receivedPercentage(), progress.percentage());
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Cancel")) cancelActiveFileTransfer();
        // Live burst group # alongside the bar, so you can watch it advance.
        {
            auto burst = protocol_.getBurstActivity();
            if (burst.active && burst.groups_seen > 0) {
                ImGui::SameLine();
                ImGui::TextDisabled("grp %u", burst.group_seq);
            }
        }
    } else {
        // "Incoming burst, please hold..." — a burst is arriving but no file transfer is
        // established yet (FILE_START not decoded). Flash liveness so the operator doesn't
        // think the modem is dead: the group # advances and X/Y frames decode in real time.
        {
            auto burst = protocol_.getBurstActivity();
            if (burst.active) {
                // Start the RX throughput clock HERE — at the first burst — not at the
                // late FILE_START decode, so the receiver's kbps measures the real window.
                {
                    std::lock_guard<std::mutex> lock(file_stats_mutex_);
                    if (!rx_transfer_clock_armed_) {
                        file_transfer_start_time_ = std::chrono::steady_clock::now();
                        rx_transfer_clock_armed_ = true;
                    }
                }
                const float pulse =
                    0.55f + 0.45f * std::sin(static_cast<float>(ImGui::GetTime()) * 5.0f);
                ImGui::TextColored(
                    ImVec4(1.0f, 0.82f, 0.25f, pulse),
                    ">> INCOMING BURST - group %u, %u/%u frames decoded  (receiving, hold...)",
                    burst.group_seq, burst.frames_decoded, burst.frames_in_group);
            }
        }
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - 160);
        ImGui::InputText("##filepath", file_path_buffer_, sizeof(file_path_buffer_));
        ImGui::SameLine();
        if (ImGui::Button("Browse", ImVec2(60, 0))) {
            file_browser_.setTitle("Select File");
            file_browser_.open();
        }
        ImGui::SameLine();
        bool can_send_file = !scenario_drives_payload &&
                             protocol_.isConnected() &&
                             protocol_.getTxBacklogBytes() == 0 &&
                             boundedCStringLen(file_path_buffer_) > 0;
        ImGui::BeginDisabled(!can_send_file);
        if (ImGui::Button("Send##file", ImVec2(60, 0))) {
            std::string file_path(file_path_buffer_, boundedCStringLen(file_path_buffer_));
            startFileSendOrImageDialog(file_path);
        }
        ImGui::EndDisabled();
    }

    renderImageSendModal();
}

} // namespace gui
} // namespace ultra
