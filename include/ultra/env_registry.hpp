#pragma once
// The environment-switch registry (N5, docs/ARCHITECTURE_PLAN.md step 1): every ULTRA_* variable
// the product reads, its class, its default and what it does. A run's behaviour is its code plus
// these switches, so a journal or a gate summary that does not record the ones set cannot be
// reproduced: `nonDefaultEnvironment()` lists them for the session journal (DiagnosticsRecorder)
// and the gate's summary.env.
//
// The table is the only list. CTest `EnvRegistry` scans src/ and include/: a name read there and
// missing here fails, and so does a name here the code no longer reads. The other way round, a
// process reports every ULTRA_* name set in its environment that is not here
// (`unknownEnvironment`): the GUI, the TNC and the CLI print it at start-up, the journal records it. Adding a switch is a
// decision (no new env knobs during the freeze, ARCHITECTURE_PLAN §5); removing one removes its row.

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

#if defined(_WIN32)
#include <stdlib.h>  // _environ
#define ULTRA_ENV_REGISTRY_ENVIRON _environ
#else
extern char** environ;
#define ULTRA_ENV_REGISTRY_ENVIRON environ
#endif

namespace ultra::env {

enum class EnvClass {
    Operator,    // a rig or station setting an operator may need (audio buffer, ALC, TX timing)
    Bench,       // a measured default with an off arm for A/B on a bench (same on both stations)
    Force,       // a forced mode / rate / geometry override: not a production path
    Simulator,   // read by the simulator or its channel only
    Diagnostic,  // logging, traces, genie validators: changes what is written, not what is sent
    Path,        // where files go (journalled as set, never by value)
};

inline const char* envClassName(EnvClass c) {
    switch (c) {
        case EnvClass::Operator: return "operator";
        case EnvClass::Bench: return "bench";
        case EnvClass::Force: return "force";
        case EnvClass::Simulator: return "simulator";
        case EnvClass::Diagnostic: return "diagnostic";
        case EnvClass::Path: return "path";
    }
    return "?";
}

struct EnvSwitch {
    const char* name;
    EnvClass cls;
    const char* default_value;  // what the code does unset ("unset" where unset is the default)
    const char* what;
};

// Sorted by name.
inline constexpr EnvSwitch kEnvSwitches[] = {
    {"ULTRA_ALC_CLIP_CF_DB", EnvClass::Operator, "6.5",
     "software ALC: crest factor (dB) under which a burst reads as clipped"},
    {"ULTRA_ALC_LOW_DB", EnvClass::Operator, "12",
     "software ALC: data level over chain noise (dB) under which a burst reads as low"},
    {"ULTRA_ALC_MAX_DRIVE", EnvClass::Operator, "0.70",
     "software ALC: the drive ceiling (digital peak, 0.3-0.85)"},
    {"ULTRA_AUDIO_BUFFER", EnvClass::Operator, "8192",
     "GUI audio period in samples (64-16384)"},
    {"ULTRA_CHANNEL_DELAY_MS", EnvClass::Simulator, "unset",
     "simulated channel: the fading model's delay spread override (ms)"},
    {"ULTRA_CHANNEL_DOPPLER_HZ", EnvClass::Simulator, "unset",
     "simulated channel: the fading model's Doppler spread override (Hz)"},
    {"ULTRA_DIAGNOSTICS_DIR", EnvClass::Path, "unset",
     "the diagnostics journal and report directory (unset: the per-user default)"},
    {"ULTRA_DIAG_FORCE_SYNC_CFO", EnvClass::Diagnostic, "unset",
     "genie: replace the measured OFDM sync CFO with this value (Hz). Never on a radio"},
    {"ULTRA_E2E_DEBUG_LOG", EnvClass::Path, "unset",
     "OTASim client: append end-to-end debug lines to this file"},
    {"ULTRA_EQ_TRACE", EnvClass::Diagnostic, "unset",
     "equalizer trace (=1)"},
    {"ULTRA_FORCE_DATA_MOD", EnvClass::Force, "unset",
     "force the data modulation (DBPSK, BPSK, DQPSK, QPSK, ...)"},
    {"ULTRA_FORCE_DATA_RATE", EnvClass::Force, "unset",
     "force the data code rate (an implemented rate only)"},
    {"ULTRA_FORCE_MCDPSK_RUNG", EnvClass::Force, "unset",
     "force the MC-DPSK rung (LOW, MID, ROBUST, ...)"},
    {"ULTRA_FORCE_WAVEFORM", EnvClass::Force, "unset",
     "force the waveform (OFDM_CHIRP, OFDM_NARROW, MC_DPSK)"},
    {"ULTRA_FRAME_CW", EnvClass::Force, "unset",
     "force the data frame's codeword count"},
    {"ULTRA_GENIE_DEBUG", EnvClass::Diagnostic, "unset",
     "genie TX capture: print its counters"},
    {"ULTRA_GENIE_VERIFY", EnvClass::Diagnostic, "unset",
     "genie: validate the key against the equalized symbols (=1)"},
    {"ULTRA_GUI_OPERATOR_EVENT_DRAIN_LIMIT", EnvClass::Diagnostic, "128",
     "GUI: operator events drained per frame"},
    {"ULTRA_GUI_OPERATOR_EVENT_QUEUE_LIMIT", EnvClass::Diagnostic, "MAX_OPERATOR_EVENTS",
     "GUI: operator event queue bound"},
    {"ULTRA_GUI_OPERATOR_LOG_SUPPRESS", EnvClass::Diagnostic, "unset",
     "GUI: do not write the operator log file"},
    {"ULTRA_HARQ_DEBUG_CW", EnvClass::Diagnostic, "unset",
     "HARQ debug log: only this codeword index"},
    {"ULTRA_HARQ_DEBUG_LOG", EnvClass::Diagnostic, "unset",
     "HARQ soft-combine debug log"},
    {"ULTRA_HARQ_DEBUG_SEQ", EnvClass::Diagnostic, "unset",
     "HARQ debug log: only this sequence number"},
    {"ULTRA_LOCK_RATE", EnvClass::Force, "unset",
     "hold the data rate fixed for the transfer (=1)"},
    {"ULTRA_MAX_BURST_AIRTIME_MS", EnvClass::Operator, "8600",
     "the longest burst a key-down may carry (ms; a PA duty bound)"},
    {"ULTRA_MAX_OFDM_RATE", EnvClass::Operator, "unset",
     "the operator's ceiling on the automatic OFDM code rate (R1_2, R2_3, R3_4)"},
    {"ULTRA_MCDPSK_WINDOW_CAP", EnvClass::Diagnostic, "unset",
     "cap the MC-DPSK ARQ window (A/B round-trip measurement)"},
    {"ULTRA_OFDM_FLOOR_AWGN_DB", EnvClass::Force, "kOFDMEntryFloorAwgnMeasuredDb",
     "override the OFDM entry floor on AWGN (dB)"},
    {"ULTRA_OFDM_FLOOR_GOOD_DB", EnvClass::Force, "kOFDMEntryFloorGoodMeasuredDb",
     "override the OFDM entry floor on fading (dB)"},
    {"ULTRA_PAPR_SNR_CORRECTION", EnvClass::Bench, "on",
     "the connect pick's PAPR correction (=0 off: a bench whose noise tracks the signal)"},
    {"ULTRA_PEAK_CONTROL", EnvClass::Bench, "on",
     "OFDM peak control (=0 off; same on both stations)"},
    {"ULTRA_PHY_DIAG_LOG", EnvClass::Path, "unset",
     "PHY diagnostics log file"},
    {"ULTRA_RX_BLANKER", EnvClass::Bench, "on",
     "the RX impulse blanker (=0 off)"},
    {"ULTRA_SIM_PAPR_PENALTY", EnvClass::Simulator, "unset",
     "GUI -sim: PAPR-penalty TX model (=1)"},
    {"ULTRA_SIM_TX_PEAK", EnvClass::Simulator, "unset",
     "GUI -sim: the TX peak target"},
    {"ULTRA_SOFTWARE_ALC", EnvClass::Bench, "on",
     "closed-loop TX drive (=0 off)"},
    {"ULTRA_STATION_ID_INTERVAL_MS", EnvClass::Force, "unset",
     "a shorter station-ID interval (gate: a short transfer carries a mid-session ID)"},
    {"ULTRA_TNC_FLUSH_LOG", EnvClass::Diagnostic, "unset",
     "TNC: log every data-port flush"},
    {"ULTRA_TONE_ACK_TRACE", EnvClass::Diagnostic, "unset",
     "tone-ACK monitor candidate trace (=1)"},
    {"ULTRA_TXLAT_DIAG", EnvClass::Diagnostic, "unset",
     "GUI audio: TX latency trace"},
    {"ULTRA_TX_ACK_LEADIN_MS", EnvClass::Operator, "derived",
     "tone-ACK lead-in (ms; unset: derived from the VOX delay)"},
    {"ULTRA_TX_LEADIN_MS", EnvClass::Operator, "kDefaultTxLeadInMs",
     "TX lead-in before the first symbol (ms)"},
    {"ULTRA_TX_TAIL_MS", EnvClass::Operator, "kDefaultTxTailMs",
     "TX tail after the last symbol (ms)"},
};

inline const EnvSwitch* findEnvSwitch(std::string_view name) {
    for (const auto& s : kEnvSwitches) {
        if (name == s.name) return &s;
    }
    return nullptr;
}

struct EnvSetting {
    const EnvSwitch* sw = nullptr;
    std::string value;
};

// Every registered switch set in this process's environment (an empty value counts as set: some
// switches test presence only), in table order.
inline std::vector<EnvSetting> nonDefaultEnvironment() {
    std::vector<EnvSetting> out;
    for (const auto& s : kEnvSwitches) {
        if (const char* v = std::getenv(s.name)) out.push_back({&s, v});
    }
    return out;
}

// ULTRA_* names the product does not read but its tooling does (a gate script's variable a shell may
// export to the stations it starts). Not switches: no class, no default.
inline constexpr const char* kToolingEnvNames[] = {
    "ULTRA_REPLAY_CORPUS",          // tools/replay_corpus.sh
    "ULTRA_SCENARIO_PAYLOAD_SEED",  // tools/gui_qso_scenario.sh
};

// Every ULTRA_* name set in this process's environment that is neither a switch nor a tooling name:
// a typo, or a switch this build no longer has (many were removed 2026-12-04 - an operator still
// setting one believes it acts). Sorted by name, each once.
inline std::vector<std::string> unknownEnvironment() {
    std::vector<std::string> out;
    for (char** e = ULTRA_ENV_REGISTRY_ENVIRON; e != nullptr && *e != nullptr; ++e) {
        const char* entry = *e;
        if (std::strncmp(entry, "ULTRA_", 6) != 0) continue;
        const char* eq = std::strchr(entry, '=');
        const std::string name = eq ? std::string(entry, static_cast<size_t>(eq - entry)) : std::string(entry);
        if (findEnvSwitch(name) != nullptr) continue;
        bool tooling = false;
        for (const char* t : kToolingEnvNames) tooling = tooling || name == t;
        if (tooling) continue;
        out.push_back(name);
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

// One line per unknown name, for a frontend's start-up (empty when none).
inline std::string unknownEnvironmentReport() {
    std::string report;
    for (const auto& name : unknownEnvironment()) {
        report += "WARNING: environment variable " + name +
                  " is not a switch of this build (a typo, or a removed switch): it has no effect\n";
    }
    return report;
}

// "NAME=value NAME=value" (empty when none), for a log line or summary.env.
inline std::string nonDefaultEnvironmentLine() {
    std::string line;
    for (const auto& e : nonDefaultEnvironment()) {
        if (!line.empty()) line += ' ';
        line += e.sw->name;
        line += '=';
        line += e.value;
    }
    return line;
}

}  // namespace ultra::env
