#pragma once

// Configuration plumbing for ultra_tnc. Pulled out of the main
// translation unit so applyConfigKey, loadConfigFile, parseArgs, and
// the strict parsers can be unit tested without standing up audio,
// PTT, or the protocol engine. ultra_tnc.cpp consumes the same
// declarations to keep the runtime path identical.

#include "ultra/types.hpp"
#include "ultra/logging.hpp"
#include "ultra/papr_reduction.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <climits>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

namespace ultra::tnc::config {

enum class OFDMConfigPreset {
    Default,
    Nvis,
};

struct Config {
    std::string audio_output;
    std::string audio_input;
    bool sim_audio = false;
    // An operator at this terminal: chat and commands typed here, events printed readably
    // (src/tnc/tnc_console.hpp). The command port stays open for a host program alongside.
    bool console = false;
    std::string ota_host;
    std::string ota_udp_host;
    std::string token;
    std::string station_id;
    std::string session_id = "lobby";
    std::string bind_address = "127.0.0.1";
    uint16_t port = 8300;
    std::string callsign = "NOCALL";
    float snr_db = 20.0f;
    float tx_drive = ultra::radio::kHardwareTxDefaultPeakTarget;
    bool papr_reduction = ultra::phy::kPaprReductionDefaultEnabled;
    ultra::CodeRate forced_rate = ultra::CodeRate::AUTO;
    ultra::Modulation forced_mod = ultra::Modulation::AUTO;
    // Accepted for old config files, read by nothing: every session runs the OFDM geometry the
    // protocol negotiates (the NVIS preset was that same geometry). inertOptionWarnings reports it.
    OFDMConfigPreset ofdm_config = OFDMConfigPreset::Default;
    bool ofdm_config_set = false;
    std::string ptt_serial_port;
    int ptt_serial_baud = 9600;
    std::string ptt_serial_line = "rts";
    bool ptt_inactive_high = false;
    bool ptt_cat = false;
    std::string ptt_cat_host = "127.0.0.1";
    uint16_t ptt_cat_port = 4532;
    bool ptt_hamlib = false;
    int ptt_hamlib_model = 1;
    std::string ptt_hamlib_port;
    int ptt_hamlib_baud = 9600;
    std::string ptt_hamlib_ptt = "cat";
    // The radio's VOX delay when it keys on the audio (VOX / external PTT): it stays in transmit
    // this long after our audio ends. Announced to the peer (INV-TX-RELEASE-001). 0 = PTT keying.
    int vox_delay_ms = 0;
    // Where a named file from the peer (SENDFILE / the GUI's Send File) is saved. Empty = the
    // user's Downloads folder when it exists, else the current directory.
    std::string receive_dir;
    // The callbook: callsigns this station heard name themselves, remembered across runs
    // (callbook.hpp, INV-CALLBOOK-001). Empty = Callbook::defaultTncPath() (the per-user config
    // directory); "none" = nothing remembered, nothing written.
    std::string callbook;
    ultra::LogLevel log_level = ultra::LogLevel::INFO;
    bool log_level_set = false;
    std::string log_categories;
    bool log_categories_set = false;
    std::string log_file;
    bool expert_phy = false;
    bool accept_audio_consent = false;
    bool help = false;
    bool list_audio = false;
    bool version = false;
};

// Strict parsers — full string consumed, no silent partial accept.
bool parsePositiveIntStrict(const std::string& text, int& out,
                            int min_v = 0, int max_v = INT_MAX);
bool parseBoolStrict(const std::string& text, bool& out);
bool parseUint16(const std::string& text, uint16_t& out);
std::optional<float> parseFloat(const std::string& text);
std::optional<ultra::CodeRate> parseCodeRate(const std::string& value);
std::optional<ultra::Modulation> parseModulation(const std::string& value,
                                                 bool expert_phy = false);

// ASCII lower-case (no locale). Exposed alongside the parsers
// because ultra_tnc.cpp uses it on the runtime PTT path too.
std::string lower(std::string s);

bool isNoneDevice(const std::string& device);

// Apply one "key = value" pair from a config file or env. Returns
// false on bad value or unknown key (with stderr message).
bool applyConfigKey(const std::string& key, const std::string& value, Config& cfg);

// Load all key=value pairs from a config file. Returns false if the
// file can't be opened or any line is malformed.
bool loadConfigFile(const std::string& path, Config& cfg);

// Search for a default config in conventional locations:
//   ./ultra_tnc.conf, ultra_tnc.conf next to the executable,
//   $XDG_CONFIG_HOME/ultra_tnc/config, ~/.config/ultra_tnc/config,
//   %APPDATA%/ultra_tnc/{config,ultra_tnc.conf}, %USERPROFILE%/.config/ultra_tnc/config.
// Returns empty string if none found.
std::string findDefaultConfigFile();

void printUsage(std::ostream& out);

// One line per option the operator set that this run ignores: an option no code reads
// (ofdm_config), or one whose backend is not in use (an OTASim option without sim_audio, a sound
// card with it, a PTT backend's settings while another or none keys the radio). ultra_tnc logs
// each as a warning at startup; an option at its default is never reported.
std::vector<std::string> inertOptionWarnings(const Config& cfg);

// argv parser. Loads explicit/default config first (skipped for
// --help / --list-audio-devices so a bad config doesn't lock the
// operator out of recovery modes). CLI flags override config values.
bool parseArgs(int argc, char** argv, Config& cfg);

}  // namespace ultra::tnc::config
