#include "ultra_tnc_config.hpp"

#include "protocol/frame_v2.hpp"
#include "sim/cli_enums.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <ostream>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#elif defined(__APPLE__)
#include <mach-o/dyld.h>
#else
#include <unistd.h>
#endif

namespace ultra::tnc::config {

namespace {

// Directory containing THIS executable (cross-platform; empty on failure). Used to find a
// config sitting next to the binary — the reliable location when another program (e.g. Winlink
// Express) launches tnc.exe with no args and an unknown working directory.
std::string executableDir() {
    std::string full;
#if defined(_WIN32)
    char buf[1024] = {};
    const DWORD n = GetModuleFileNameA(nullptr, buf, static_cast<DWORD>(sizeof(buf)));
    if (n > 0 && n < sizeof(buf)) full.assign(buf, n);
#elif defined(__APPLE__)
    char buf[4096] = {};
    uint32_t size = sizeof(buf);
    if (_NSGetExecutablePath(buf, &size) == 0) full = buf;
#else
    char buf[4096] = {};
    const ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n > 0) { buf[n] = '\0'; full = buf; }
#endif
    if (full.empty()) return {};
    const auto slash = full.find_last_of("/\\");
    return (slash == std::string::npos) ? std::string{} : full.substr(0, slash);
}

}  // namespace

std::string lower(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

bool isNoneDevice(const std::string& device) {
    return lower(device) == "none";
}

bool parsePositiveIntStrict(const std::string& text, int& out, int min_v, int max_v) {
    if (text.empty()) return false;
    if (text[0] == '-' || text[0] == '+') return false;
    try {
        size_t parsed = 0;
        long long value = std::stoll(text, &parsed, 10);
        if (parsed != text.size()) return false;
        if (value < min_v || value > max_v) return false;
        out = static_cast<int>(value);
        return true;
    } catch (...) {
        return false;
    }
}

bool parseBoolStrict(const std::string& text, bool& out) {
    std::string lc = lower(text);
    if (lc == "true" || lc == "1" || lc == "yes" || lc == "on") { out = true; return true; }
    if (lc == "false" || lc == "0" || lc == "no" || lc == "off") { out = false; return true; }
    return false;
}

bool parseUint16(const std::string& text, uint16_t& out) {
    try {
        size_t parsed = 0;
        int value = std::stoi(text, &parsed, 10);
        if (parsed != text.size() || value < 0 || value > 65535) {
            return false;
        }
        out = static_cast<uint16_t>(value);
        return true;
    } catch (...) {
        return false;
    }
}

std::optional<float> parseFloat(const std::string& text) {
    try {
        size_t parsed = 0;
        float value = std::stof(text, &parsed);
        if (parsed != text.size()) {
            return std::nullopt;
        }
        return value;
    } catch (...) {
        return std::nullopt;
    }
}

std::optional<ultra::CodeRate> parseCodeRate(const std::string& value) {
    return ultra::tools::cli::parseCodeRate(value, ultra::tools::cli::AllowAuto::Yes);
}

std::optional<ultra::Modulation> parseModulation(const std::string& value, bool expert_phy) {
    const auto allow_experimental = expert_phy
        ? ultra::tools::cli::AllowExperimentalModulation::Yes
        : ultra::tools::cli::AllowExperimentalModulation::No;
    return ultra::tools::cli::parseModulation(
        value, ultra::tools::cli::AllowAuto::Yes, allow_experimental);
}

std::optional<float> parseTxDriveTarget(const std::string& value) {
    auto parsed = parseFloat(value);
    if (!parsed || !std::isfinite(*parsed)) {
        return std::nullopt;
    }
    return std::clamp(*parsed,
                      ultra::radio::kHardwareTxMinPeakTarget,
                      ultra::radio::kHardwareTxMaxPeakTarget);
}

bool envFlagEnabled(const char* name) {
    if (const char* value = std::getenv(name)) {
        const std::string v = lower(value);
        return v == "1" || v == "true" || v == "yes" || v == "on";
    }
    return false;
}

bool parseForcedModulation(const std::string& value,
                           bool expert_phy,
                           ultra::Modulation& out) {
    const auto parsed_any = ultra::tools::cli::parseModulation(
        value,
        ultra::tools::cli::AllowAuto::Yes,
        ultra::tools::cli::AllowExperimentalModulation::Yes);
    if (!parsed_any) {
        return false;
    }
    if (ultra::tools::cli::isExpertOnlyModulation(*parsed_any)) {
        if (!expert_phy) {
            std::cerr << "EXPERT PHY MODE BLOCKED: --mod " << value
                      << " is outside the operator ladder. Re-run with --expert "
                         "only for controlled lab testing.\n";
            return false;
        }
        std::cerr << "EXPERT PHY MODE: forcing --mod " << value
                  << " outside the operator ladder; results are lab-only.\n";
    }
    out = *parsed_any;
    return true;
}

void printUsage(std::ostream& out) {
    out << "ultra_tnc [options]\n"
        << "  --config <path>             Read options from a config file\n"
        << "                              (key = value, # comments). CLI flags override.\n"
        << "                              With NO args, auto-loads ultra_tnc.conf from the\n"
        << "                              cwd, next to the binary, or the per-user config\n"
        << "                              dir (so Winlink Express / Pat can launch it bare).\n"
        << "  --audio-output <name>       SDL audio output device, or none\n"
        << "  --audio-input <name>        SDL audio input device, or none\n"
        << "  --console                   Chat and run the TNC from this terminal (type a\n"
        << "                              message, /help for commands); logs go to a file\n"
        << "  --sim-audio                 Use OTASim audio instead of SDL devices\n"
        << "  --ota-host <host:port>      OTASim gRPC endpoint for --sim-audio\n"
        << "  --ota-udp-host <host:port>  Optional OTASim UDP endpoint override\n"
        << "  --token <bearer_token>      OTASim bearer token for --sim-audio\n"
        << "  --station-id <id>           OTASim station id for --sim-audio\n"
        << "  --session-id <id>           OTASim session id (default: lobby)\n"
        << "  --port <N>                  TNC command port (default: 8300; data=N+1)\n"
        << "  --bind <addr>               Bind address (default: 127.0.0.1)\n"
        << "  --callsign <call>           Default callsign (default: NOCALL)\n"
        << "  --snr <db>                  Placeholder SNR until the first measured reading\n"
        << "                              (default: 20)\n"
        << "  --tx-drive <0.05..0.70>     Hardware TX target peak (default: 0.50)\n"
        << "  --papr-reduction <on|off>   OFDM data PAPR reduction (default: on)\n"
        << "  --rate <auto|r1_4|r1_2|r2_3|r3_4>\n"
        << "  --mod <auto|dqpsk>\n"
        << "  --expert                    Allow lab-only forced PHY modes in --mod\n"
        << "  --ofdm-config <default|nvis> No effect (kept for old configs; the protocol\n"
        << "                              negotiates the OFDM geometry)\n"
        << "  --ptt-serial-port <path>    Serial device for hardware PTT\n"
        << "                              (e.g. /dev/cu.usbserial or COM3)\n"
        << "  --ptt-serial-baud <N>       Serial baud (default: 9600; line\n"
        << "                              toggling works at any baud)\n"
        << "  --ptt-serial-line <rts|dtr> Which line keys TX (default: rts)\n"
        << "  --ptt-inactive-high         Some radios invert; default is\n"
        << "                              inactive=low / asserted=high\n"
        << "  --ptt-active-high           Override config ptt_inactive_high=true\n"
        << "                              back to default polarity (also: --no-ptt-inactive-high)\n"
        << "  --ptt-cat                   Enable Hamlib rigctld CAT PTT\n"
        << "                              (mutually exclusive with --ptt-serial-port\n"
        << "                              and --ptt-hamlib)\n"
        << "  --ptt-cat-host <host>       rigctld host (default: 127.0.0.1)\n"
        << "  --ptt-cat-port <N>          rigctld TCP port (default: 4532)\n"
        << "  --ptt-hamlib                Enable Hamlib (built-in) CAT PTT\n"
        << "                              (links libhamlib directly; mutually\n"
        << "                              exclusive with --ptt-serial-port and\n"
        << "                              --ptt-cat)\n"
        << "  --ptt-hamlib-model <id>     Hamlib rig model id (default: 1 = Dummy;\n"
        << "                              e.g. IC-705 ~ 3085, FT-991A ~ 1042)\n"
        << "  --ptt-hamlib-port <path>    Serial port for the radio (e.g.\n"
        << "                              /dev/cu.usbserial-FT001 or COM5)\n"
        << "  --ptt-hamlib-baud <N>       Serial baud (default: 9600)\n"
        << "  --ptt-hamlib-ptt <m>        PTT method: vox | cat | dtr | rts (default: cat)\n"
        << "  --receive-dir <dir>         where files sent with SENDFILE / the GUI are saved\n"
        << "                              (default: ~/Downloads, else the current directory)\n"
        << "  --callbook <path|none>      remembered callsigns (default: callbook.txt in the\n"
        << "                              per-user ultra_tnc config directory; none = off)\n"
        << "  --vox-delay-ms <ms>         the radio keys by VOX and holds TX this long after the\n"
        << "                              audio (its VOX delay); the peer waits it out (default 0)\n"
        << "  --log-level <error|warn|info|debug|trace>\n"
        << "                              Console verbosity (default: info)\n"
        << "  --log-category <list>       Comma list: operator,audio,tnc,modem,\n"
        << "                              demod,sync,ldpc,channel,all\n"
        << "  --log-file <path>           Write logs to file instead of stderr\n"
        << "  --list-audio-devices        Print available SDL audio devices and exit\n"
        << "  --accept-audio-consent      Grant diagnostics RX-audio capture consent\n"
        << "                              (headless equivalent of the GUI's first-run\n"
        << "                              dialog; without this, report bundles omit audio)\n"
        << "  --version                   Print build provenance and exit\n"
        << "  --help\n"
        << "\n"
        << "Config file format (key=value, one per line, # comments):\n"
        << "  audio_output = USB Audio CODEC\n"
        << "  audio_input  = USB Audio CODEC\n"
        << "  callsign     = N0CALL\n"
        << "  port         = 8300\n"
        << "  ptt_serial_port = /dev/cu.usbserial-FT001\n"
        << "  ptt_serial_line = rts\n"
        << "  ptt_cat = false\n"
        << "  ptt_cat_host = 127.0.0.1\n"
        << "  ptt_cat_port = 4532\n"
        << "  ptt_hamlib = false\n"
        << "  ptt_hamlib_model = 1\n"
        << "  ptt_hamlib_port = /dev/cu.usbserial-FT001\n"
        << "  ptt_hamlib_baud = 9600\n"
        << "  ptt_hamlib_ptt = cat\n"
        << "  log_level   = info\n"
        << "\n"
        << "Default config search path: ./ultra_tnc.conf, ultra_tnc.conf next to the\n"
        << "  binary, $XDG_CONFIG_HOME/ultra_tnc/config, ~/.config/ultra_tnc/config,\n"
        << "  %APPDATA%\\ultra_tnc\\config (or ultra_tnc.conf there).\n";
}

std::vector<std::string> inertOptionWarnings(const Config& cfg) {
    std::vector<std::string> out;
    const Config defaults;
    auto inert = [&out](const char* option, const char* reason) {
        out.push_back(std::string(option) + " has no effect: " + reason);
    };
    if (cfg.ofdm_config_set) {
        inert("--ofdm-config (ofdm_config)",
              "every session runs the OFDM geometry the protocol negotiates");
    }
    if (!cfg.sim_audio) {
        const char* why = "it configures OTASim audio, used only with --sim-audio";
        if (!cfg.ota_host.empty()) inert("--ota-host (ota_host)", why);
        if (!cfg.ota_udp_host.empty()) inert("--ota-udp-host (ota_udp_host)", why);
        if (!cfg.token.empty()) inert("--token (token)", why);
        if (!cfg.station_id.empty()) inert("--station-id (station_id)", why);
        if (cfg.session_id != defaults.session_id) inert("--session-id (session_id)", why);
    } else {
        const char* why = "--sim-audio carries the audio through OTASim, not a sound card";
        if (!cfg.audio_output.empty()) inert("--audio-output (audio_output)", why);
        if (!cfg.audio_input.empty()) inert("--audio-input (audio_input)", why);
    }
    // makePttConfig (ultra_tnc.cpp) reads one backend's settings: Hamlib, else rigctld CAT, else
    // the serial port; parseArgs refuses more than one.
    if (!cfg.ptt_hamlib) {
        const char* why = "built-in Hamlib PTT is off (--ptt-hamlib)";
        if (cfg.ptt_hamlib_model != defaults.ptt_hamlib_model) {
            inert("--ptt-hamlib-model (ptt_hamlib_model)", why);
        }
        if (!cfg.ptt_hamlib_port.empty()) inert("--ptt-hamlib-port (ptt_hamlib_port)", why);
        if (cfg.ptt_hamlib_baud != defaults.ptt_hamlib_baud) {
            inert("--ptt-hamlib-baud (ptt_hamlib_baud)", why);
        }
        if (cfg.ptt_hamlib_ptt != defaults.ptt_hamlib_ptt) {
            inert("--ptt-hamlib-ptt (ptt_hamlib_ptt)", why);
        }
    }
    if (!cfg.ptt_cat) {
        const char* why = "rigctld CAT PTT is off (--ptt-cat)";
        if (cfg.ptt_cat_host != defaults.ptt_cat_host) inert("--ptt-cat-host (ptt_cat_host)", why);
        if (cfg.ptt_cat_port != defaults.ptt_cat_port) inert("--ptt-cat-port (ptt_cat_port)", why);
    }
    if (cfg.ptt_serial_port.empty()) {
        const char* why = "serial PTT is off (no --ptt-serial-port)";
        if (cfg.ptt_serial_baud != defaults.ptt_serial_baud) {
            inert("--ptt-serial-baud (ptt_serial_baud)", why);
        }
        if (cfg.ptt_serial_line != defaults.ptt_serial_line) {
            inert("--ptt-serial-line (ptt_serial_line)", why);
        }
        if (cfg.ptt_inactive_high != defaults.ptt_inactive_high) {
            inert("--ptt-inactive-high (ptt_inactive_high)", why);
        }
    }
    return out;
}

bool applyConfigKey(const std::string& key, const std::string& value, Config& cfg) {
    if (key == "audio_output" || key == "audio-output") {
        cfg.audio_output = value;
    } else if (key == "audio_input" || key == "audio-input") {
        cfg.audio_input = value;
    } else if (key == "sim_audio" || key == "sim-audio") {
        if (!parseBoolStrict(value, cfg.sim_audio)) return false;
    } else if (key == "console") {
        if (!parseBoolStrict(value, cfg.console)) return false;
    } else if (key == "ota_host" || key == "ota-host") {
        if (value.empty()) return false;
        cfg.ota_host = value;
    } else if (key == "ota_udp_host" || key == "ota-udp-host") {
        cfg.ota_udp_host = value;
    } else if (key == "token") {
        if (value.empty()) return false;
        cfg.token = value;
    } else if (key == "station_id" || key == "station-id") {
        if (value.empty()) return false;
        cfg.station_id = value;
    } else if (key == "session_id" || key == "session-id") {
        if (value.empty()) return false;
        cfg.session_id = value;
    } else if (key == "port") {
        if (!parseUint16(value, cfg.port) ||
            cfg.port == std::numeric_limits<uint16_t>::max()) return false;
    } else if (key == "bind" || key == "bind_address") {
        cfg.bind_address = value;
    } else if (key == "callsign") {
        // Carried exactly or refused, never cut (INV-CALLSIGN-CODEC-001).
        const auto parsed = ultra::protocol::parseCallsign(value);
        if (!parsed.call) return false;
        cfg.callsign = parsed.call->text();
    } else if (key == "snr" || key == "snr_db") {
        auto parsed = parseFloat(value);
        if (!parsed) return false;
        cfg.snr_db = *parsed;
    } else if (key == "tx_drive" || key == "tx-drive") {
        auto parsed = parseTxDriveTarget(value);
        if (!parsed) return false;
        cfg.tx_drive = *parsed;
    } else if (key == "papr_reduction" || key == "papr-reduction") {
        if (!parseBoolStrict(value, cfg.papr_reduction)) return false;
    } else if (key == "rate") {
        auto parsed = parseCodeRate(value);
        if (!parsed) return false;
        cfg.forced_rate = *parsed;
    } else if (key == "mod" || key == "modulation") {
        if (!parseForcedModulation(value, cfg.expert_phy, cfg.forced_mod)) return false;
    } else if (key == "ofdm_config" || key == "ofdm-config") {
        const std::string preset = lower(value);
        if (preset == "default") cfg.ofdm_config = OFDMConfigPreset::Default;
        else if (preset == "nvis") cfg.ofdm_config = OFDMConfigPreset::Nvis;
        else return false;
        cfg.ofdm_config_set = true;
    } else if (key == "ptt_serial_port" || key == "ptt-serial-port") {
        cfg.ptt_serial_port = value;
    } else if (key == "ptt_serial_baud" || key == "ptt-serial-baud") {
        if (!parsePositiveIntStrict(value, cfg.ptt_serial_baud, 50, 4000000)) return false;
    } else if (key == "ptt_serial_line" || key == "ptt-serial-line") {
        const std::string line = lower(value);
        if (line != "rts" && line != "dtr") return false;
        cfg.ptt_serial_line = line;
    } else if (key == "ptt_inactive_high" || key == "ptt-inactive-high") {
        if (!parseBoolStrict(value, cfg.ptt_inactive_high)) return false;
    } else if (key == "ptt_cat" || key == "ptt-cat") {
        if (!parseBoolStrict(value, cfg.ptt_cat)) return false;
    } else if (key == "ptt_cat_host" || key == "ptt-cat-host") {
        if (value.empty()) return false;
        cfg.ptt_cat_host = value;
    } else if (key == "ptt_cat_port" || key == "ptt-cat-port") {
        uint16_t port = 0;
        if (!parseUint16(value, port) || port == 0) return false;
        cfg.ptt_cat_port = port;
    } else if (key == "ptt_hamlib" || key == "ptt-hamlib") {
        if (!parseBoolStrict(value, cfg.ptt_hamlib)) return false;
    } else if (key == "ptt_hamlib_model" || key == "ptt-hamlib-model") {
        if (!parsePositiveIntStrict(value, cfg.ptt_hamlib_model, 1, 99999)) return false;
    } else if (key == "ptt_hamlib_port" || key == "ptt-hamlib-port") {
        cfg.ptt_hamlib_port = value;
    } else if (key == "ptt_hamlib_baud" || key == "ptt-hamlib-baud") {
        if (!parsePositiveIntStrict(value, cfg.ptt_hamlib_baud, 50, 4000000)) return false;
    } else if (key == "ptt_hamlib_ptt" || key == "ptt-hamlib-ptt") {
        const std::string m = lower(value);
        if (m != "vox" && m != "cat" && m != "dtr" && m != "rts") return false;
        cfg.ptt_hamlib_ptt = m;
    } else if (key == "receive_dir" || key == "receive-dir") {
        cfg.receive_dir = value;
    } else if (key == "callbook") {
        if (value.empty()) return false;
        cfg.callbook = value;
    } else if (key == "vox_delay_ms" || key == "vox-delay-ms") {
        if (!parsePositiveIntStrict(value, cfg.vox_delay_ms, 0, 2500)) return false;
    } else if (key == "log_level" || key == "log-level") {
        if (!ultra::parseLogLevel(value, cfg.log_level)) return false;
        cfg.log_level_set = true;
    } else if (key == "log_category" || key == "log-category" ||
               key == "log_categories" || key == "log-categories") {
        if (value.empty()) return false;
        cfg.log_categories = value;
        cfg.log_categories_set = true;
    } else if (key == "log_file" || key == "log-file") {
        cfg.log_file = value;
    } else {
        std::cerr << "Unknown config key: " << key << "\n";
        return false;
    }
    return true;
}

bool loadConfigFile(const std::string& path, Config& cfg) {
    std::ifstream in(path);
    if (!in) return false;
    std::string line;
    int line_no = 0;
    while (std::getline(in, line)) {
        ++line_no;
        const auto hash = line.find('#');
        if (hash != std::string::npos) line.resize(hash);
        auto trim = [](std::string& s) {
            while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.erase(0, 1);
            while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
        };
        trim(line);
        if (line.empty()) continue;
        const auto eq = line.find('=');
        if (eq == std::string::npos) {
            std::cerr << "Config " << path << ":" << line_no << ": missing '='\n";
            return false;
        }
        std::string key = line.substr(0, eq);
        std::string value = line.substr(eq + 1);
        trim(key); trim(value);
        if (key.empty()) continue;
        if (!applyConfigKey(key, value, cfg)) {
            std::cerr << "Config " << path << ":" << line_no << ": bad value for '"
                      << key << "': " << value << "\n";
            return false;
        }
    }
    return true;
}

std::string findDefaultConfigFile() {
    // Search order: a local override in the CWD first, then NEXT TO THE EXECUTABLE (the
    // reliable spot when Winlink Express / Pat launch tnc.exe with no args and an unknown
    // working directory), then the per-user config dirs (Unix XDG/HOME and Windows APPDATA/
    // USERPROFILE — the Unix ones are usually unset on Windows and vice-versa).
    std::vector<std::string> candidates = {"ultra_tnc.conf"};  // cwd-local override
    if (const std::string exe_dir = executableDir(); !exe_dir.empty()) {
        candidates.push_back(exe_dir + "/ultra_tnc.conf");      // beside the binary
    }
    if (const char* xdg = std::getenv("XDG_CONFIG_HOME")) {
        candidates.push_back(std::string(xdg) + "/ultra_tnc/config");
    }
    if (const char* home = std::getenv("HOME")) {
        candidates.push_back(std::string(home) + "/.config/ultra_tnc/config");
    }
    if (const char* appdata = std::getenv("APPDATA")) {        // Windows: %APPDATA%\ultra_tnc
        candidates.push_back(std::string(appdata) + "/ultra_tnc/config");
        candidates.push_back(std::string(appdata) + "/ultra_tnc/ultra_tnc.conf");
    }
    if (const char* userprofile = std::getenv("USERPROFILE")) {  // Windows home fallback
        candidates.push_back(std::string(userprofile) + "/.config/ultra_tnc/config");
    }
    for (const auto& path : candidates) {
        std::ifstream in(path);
        if (in) return path;
    }
    return {};
}

bool parseArgs(int argc, char** argv, Config& cfg) {
    std::string explicit_config;
    bool needs_config = true;
    if (envFlagEnabled("ULTRA_EXPERT_PHY")) {
        cfg.expert_phy = true;
    }
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--expert") {
            cfg.expert_phy = true;
        }
        if (arg == "--help" || arg == "-h" || arg == "--list-audio-devices" ||
            arg == "--version") {
            needs_config = false;
            break;
        }
    }
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--config" && i + 1 < argc) {
            explicit_config = argv[i + 1];
            break;
        }
    }
    if (needs_config) {
        if (!explicit_config.empty()) {
            if (!loadConfigFile(explicit_config, cfg)) {
                std::cerr << "Failed to load --config " << explicit_config << "\n";
                return false;
            }
        } else {
            const std::string default_path = findDefaultConfigFile();
            if (!default_path.empty()) {
                if (!loadConfigFile(default_path, cfg)) {
                    std::cerr << "Failed to load default config " << default_path << "\n";
                    return false;
                }
                std::cout << "Loaded config: " << default_path << "\n";
            }
        }
    }

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto requireValue = [&](const char* name) -> std::optional<std::string> {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << name << "\n";
                return std::nullopt;
            }
            return std::string(argv[++i]);
        };

        if (arg == "--help" || arg == "-h") {
            cfg.help = true;
        } else if (arg == "--list-audio-devices") {
            cfg.list_audio = true;
        } else if (arg == "--version") {
            cfg.version = true;
        } else if (arg == "--accept-audio-consent") {
            cfg.accept_audio_consent = true;
        } else if (arg == "--config") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --config\n";
                return false;
            }
            ++i;
        } else if (arg == "--audio-output") {
            auto value = requireValue("--audio-output");
            if (!value) return false;
            cfg.audio_output = *value;
        } else if (arg == "--audio-input") {
            auto value = requireValue("--audio-input");
            if (!value) return false;
            cfg.audio_input = *value;
        } else if (arg == "--sim-audio") {
            cfg.sim_audio = true;
        } else if (arg == "--console") {
            cfg.console = true;
        } else if (arg == "--ota-host") {
            auto value = requireValue("--ota-host");
            if (!value || value->empty()) {
                std::cerr << "Invalid --ota-host value\n";
                return false;
            }
            cfg.ota_host = *value;
        } else if (arg == "--ota-udp-host") {
            auto value = requireValue("--ota-udp-host");
            if (!value) return false;
            cfg.ota_udp_host = *value;
        } else if (arg == "--token") {
            auto value = requireValue("--token");
            if (!value || value->empty()) {
                std::cerr << "Invalid --token value\n";
                return false;
            }
            cfg.token = *value;
        } else if (arg == "--station-id") {
            auto value = requireValue("--station-id");
            if (!value || value->empty()) {
                std::cerr << "Invalid --station-id value\n";
                return false;
            }
            cfg.station_id = *value;
        } else if (arg == "--session-id") {
            auto value = requireValue("--session-id");
            if (!value || value->empty()) {
                std::cerr << "Invalid --session-id value\n";
                return false;
            }
            cfg.session_id = *value;
        } else if (arg == "--port") {
            auto value = requireValue("--port");
            if (!value || !parseUint16(*value, cfg.port) ||
                cfg.port == std::numeric_limits<uint16_t>::max()) {
                std::cerr << "Invalid --port value (must leave room for data port N+1)\n";
                return false;
            }
        } else if (arg == "--bind") {
            auto value = requireValue("--bind");
            if (!value) return false;
            cfg.bind_address = *value;
        } else if (arg == "--callsign") {
            auto value = requireValue("--callsign");
            if (!value) return false;
            const auto parsed = ultra::protocol::parseCallsign(*value);
            if (!parsed.call) {
                std::cerr << "Invalid --callsign value: " << parsed.reason << "\n";
                return false;
            }
            cfg.callsign = parsed.call->text();
        } else if (arg == "--snr") {
            auto value = requireValue("--snr");
            auto parsed = value ? parseFloat(*value) : std::nullopt;
            if (!parsed) {
                std::cerr << "Invalid --snr value\n";
                return false;
            }
            cfg.snr_db = *parsed;
        } else if (arg == "--tx-drive") {
            auto value = requireValue("--tx-drive");
            auto parsed = value ? parseTxDriveTarget(*value) : std::nullopt;
            if (!parsed) {
                std::cerr << "Invalid --tx-drive value\n";
                return false;
            }
            cfg.tx_drive = *parsed;
        } else if (arg == "--papr-reduction") {
            auto value = requireValue("--papr-reduction");
            if (!value || !parseBoolStrict(*value, cfg.papr_reduction)) {
                std::cerr << "Invalid --papr-reduction value (use on or off)\n";
                return false;
            }
        } else if (arg == "--rate") {
            auto value = requireValue("--rate");
            auto parsed = value ? parseCodeRate(*value) : std::nullopt;
            if (!parsed) {
                std::cerr << "Unknown code rate (use auto, r1_4, r1_2, r2_3, r3_4)\n";
                return false;
            }
            cfg.forced_rate = *parsed;
        } else if (arg == "--mod") {
            auto value = requireValue("--mod");
            if (!value || !parseForcedModulation(*value, cfg.expert_phy, cfg.forced_mod)) {
                if (value) {
                    std::cerr << "Allowed --mod values here: "
                              << ultra::tools::cli::modulationChoices(
                                     ultra::tools::cli::AllowAuto::Yes,
                                     cfg.expert_phy
                                         ? ultra::tools::cli::AllowExperimentalModulation::Yes
                                         : ultra::tools::cli::AllowExperimentalModulation::No)
                              << "\n";
                }
                return false;
            }
        } else if (arg == "--expert") {
            cfg.expert_phy = true;
        } else if (arg == "--ofdm-config") {
            auto value = requireValue("--ofdm-config");
            if (!value) return false;
            const std::string preset = lower(*value);
            if (preset == "default") {
                cfg.ofdm_config = OFDMConfigPreset::Default;
            } else if (preset == "nvis") {
                cfg.ofdm_config = OFDMConfigPreset::Nvis;
            } else {
                std::cerr << "Unknown OFDM config (use default or nvis)\n";
                return false;
            }
            cfg.ofdm_config_set = true;
        } else if (arg == "--ptt-serial-port") {
            auto value = requireValue("--ptt-serial-port");
            if (!value) return false;
            cfg.ptt_serial_port = *value;
        } else if (arg == "--ptt-serial-baud") {
            auto value = requireValue("--ptt-serial-baud");
            if (!value) return false;
            if (!parsePositiveIntStrict(*value, cfg.ptt_serial_baud, 50, 4000000)) {
                std::cerr << "Invalid --ptt-serial-baud value (must be 50..4000000)\n";
                return false;
            }
        } else if (arg == "--ptt-serial-line") {
            auto value = requireValue("--ptt-serial-line");
            if (!value) return false;
            const std::string line = lower(*value);
            if (line != "rts" && line != "dtr") {
                std::cerr << "--ptt-serial-line must be rts or dtr\n";
                return false;
            }
            cfg.ptt_serial_line = line;
        } else if (arg == "--ptt-inactive-high") {
            cfg.ptt_inactive_high = true;
        } else if (arg == "--ptt-active-high" || arg == "--no-ptt-inactive-high") {
            cfg.ptt_inactive_high = false;
        } else if (arg == "--ptt-cat") {
            cfg.ptt_cat = true;
        } else if (arg == "--ptt-cat-host") {
            auto value = requireValue("--ptt-cat-host");
            if (!value || value->empty()) {
                std::cerr << "Invalid --ptt-cat-host value\n";
                return false;
            }
            cfg.ptt_cat_host = *value;
        } else if (arg == "--ptt-cat-port") {
            auto value = requireValue("--ptt-cat-port");
            uint16_t port = 0;
            if (!value || !parseUint16(*value, port) || port == 0) {
                std::cerr << "Invalid --ptt-cat-port value (must be 1..65535)\n";
                return false;
            }
            cfg.ptt_cat_port = port;
        } else if (arg == "--ptt-hamlib") {
            cfg.ptt_hamlib = true;
        } else if (arg == "--ptt-hamlib-model") {
            auto value = requireValue("--ptt-hamlib-model");
            if (!value || !parsePositiveIntStrict(*value, cfg.ptt_hamlib_model, 1, 99999)) {
                std::cerr << "Invalid --ptt-hamlib-model id (must be 1..99999)\n";
                return false;
            }
        } else if (arg == "--ptt-hamlib-port") {
            auto value = requireValue("--ptt-hamlib-port");
            if (!value) return false;
            cfg.ptt_hamlib_port = *value;
        } else if (arg == "--ptt-hamlib-baud") {
            auto value = requireValue("--ptt-hamlib-baud");
            if (!value || !parsePositiveIntStrict(*value, cfg.ptt_hamlib_baud, 50, 4000000)) {
                std::cerr << "Invalid --ptt-hamlib-baud value (must be 50..4000000)\n";
                return false;
            }
        } else if (arg == "--ptt-hamlib-ptt") {
            auto value = requireValue("--ptt-hamlib-ptt");
            if (!value) return false;
            const std::string m = lower(*value);
            if (m != "vox" && m != "cat" && m != "dtr" && m != "rts") {
                std::cerr << "--ptt-hamlib-ptt must be vox|cat|dtr|rts\n";
                return false;
            }
            cfg.ptt_hamlib_ptt = m;
        } else if (arg == "--receive-dir") {
            auto value = requireValue("--receive-dir");
            if (!value) return false;
            cfg.receive_dir = *value;
        } else if (arg == "--vox-delay-ms") {
            auto value = requireValue("--vox-delay-ms");
            if (!value || !parsePositiveIntStrict(*value, cfg.vox_delay_ms, 0, 2500)) {
                std::cerr << "Invalid --vox-delay-ms value (must be 0..2500)\n";
                return false;
            }
        } else if (arg == "--log-level") {
            auto value = requireValue("--log-level");
            if (!value || !ultra::parseLogLevel(*value, cfg.log_level)) {
                std::cerr << "Invalid --log-level (use error, warn, info, debug, or trace)\n";
                return false;
            }
            cfg.log_level_set = true;
        } else if (arg == "--log-category" || arg == "--log-categories") {
            auto value = requireValue(arg.c_str());
            if (!value || value->empty()) {
                std::cerr << "Invalid --log-category value\n";
                return false;
            }
            cfg.log_categories = *value;
            cfg.log_categories_set = true;
        } else if (arg == "--callbook") {
            auto value = requireValue("--callbook");
            if (!value || value->empty()) {
                std::cerr << "Invalid --callbook value\n";
                return false;
            }
            cfg.callbook = *value;
        } else if (arg == "--log-file") {
            auto value = requireValue("--log-file");
            if (!value || value->empty()) {
                std::cerr << "Invalid --log-file value\n";
                return false;
            }
            cfg.log_file = *value;
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            return false;
        }
    }
    {
        int ptt_backends = 0;
        if (cfg.ptt_cat) ++ptt_backends;
        if (!cfg.ptt_serial_port.empty()) ++ptt_backends;
        if (cfg.ptt_hamlib) ++ptt_backends;
        if (ptt_backends > 1) {
            std::cerr << "PTT must be exactly one of: serial, --ptt-cat, "
                         "or --ptt-hamlib (built-in).\n";
            return false;
        }
    }
    if (cfg.sim_audio) {
        if (cfg.ota_host.empty() || cfg.token.empty() || cfg.station_id.empty()) {
            std::cerr << "--sim-audio requires --ota-host, --token, and --station-id\n";
            return false;
        }
        if (cfg.session_id.empty()) {
            cfg.session_id = "lobby";
        }
    }
    return true;
}

}  // namespace ultra::tnc::config
