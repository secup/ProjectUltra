#pragma once

// Every frontend reads the same settings and checks the station it makes (docs/design/app.md).

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "audio/ptt.hpp"
#include "audio/sound_card.hpp"
#include "base/band.hpp"
#include "engine/station_core.hpp"

namespace ultra::app {

// Kept beside the settings. An override removes its entry so a later refusal names only the
// values still coming from the file.
struct SettingsSource {
    std::string file;
    std::map<std::string, std::size_t> lines;
    std::string at(const std::string& name) const;
};

struct OperatorSettings {
    std::string callsign;
    // A sound card's name, or a part of it no other holds; empty: the system default.
    std::string capture;
    std::string playback;
    // What keys the radio: its VOX, a serial port's line, or a running rigctld.
    audio::PttConfig ptt;
    // Keyed by VOX: audio the radio swallows before it transmits, and how long it stays keyed after
    // the last.
    double vox_attack_ms = 30.0;
    double vox_hang_ms = 500.0;
    // Keyed by command: the slowest one, unset the kind's usual (audio::firstCommandLatency); the
    // radio's own switching, and how long it is held after the audio, against a latency
    // set too short.
    std::optional<double> command_latency_ms;
    double tx_delay_ms = 30.0;
    double ptt_tail_ms = 20.0;
    double rx_recovery_ms = 20.0;  // released, until it hears again
    // The air to the card's input and its output to the radio. Unset, the card's own buffering.
    std::optional<double> input_latency_ms;
    std::optional<double> output_latency_ms;
    double tx_level = 0.5;  // the transmit envelope's peak, as a fraction of full scale
    Band band = Band::Wide;
    // What a station that calls gets: only when the operator says so is it answered.
    session::Answering answering = session::Answering::Off;
    // Hears that the frequency is free before it places a call (engine.md, Listening first). Every
    // frontend says so for as long as it is off.
    bool listen_first = true;
    // A call this station places stays up once its items are received, and the turn passes between
    // the stations until one of them hangs up (link.md, Turn hand-over).
    bool keep_open = false;
    // Writes everything heard and played into files in `recording_folder` (audio.md, Recording),
    // some 700 MB an hour.
    bool recording = false;
    std::string recording_folder;
    // The monitor saves the files it reads whole in `monitor_folder`, so many MB a UTC day.
    bool monitor_save = false;
    std::string monitor_folder;
    double monitor_mb_a_day = 100.0;
    // The duty meter's window, and the rig's rating if either part of one is entered: no fraction
    // is 100 %, no longest key-down is the window.
    double duty_window_min = static_cast<double>(engine::kDefaultDutyWindow) / (60.0 * 48000.0);
    std::optional<double> duty_limit_pct;
    std::optional<double> duty_longest_s;

    friend bool operator==(const OperatorSettings&, const OperatorSettings&) = default;
};

struct StationPlan {
    engine::StationSettings station;  // Threads; its seed is the caller's to draw
    audio::SoundCardConfig card;
    audio::PttConfig ptt;
    SampleTime longest_key_down = 0;  // keyed any longer, something is wrong
};

// The station as one that only listens (Monitoring): it needs no callsign and no keying.
struct MonitorPlan {
    audio::SoundCardConfig card;  // capture alone
    std::optional<std::filesystem::path> save_to;
    std::uint64_t bytes_a_day = 0;

    friend bool operator==(const MonitorPlan&, const MonitorPlan&) = default;
};

// A keying kind as the settings file and a command line name it: "vox", "rts", "dtr", "rigctld".
const char* keyingName(audio::PttKind kind);
std::optional<audio::PttKind> keyingNamed(const std::string& name);
// What a command of this kind is taken to need until one is measured.
double firstCommandMs(audio::PttKind kind);

// The station and card of `settings`, checked before any device opens; none, and `error` in plain
// words, when a value is out of range or no station may run on them. The optional list holds
// the names behind the first fault even for values entered in the window. Empty on success.
std::optional<StationPlan> planStation(const OperatorSettings& settings, std::string& error,
                                       const SettingsSource& source = {},
                                       std::vector<std::string>* fields = nullptr);

// Whether `settings` may be kept: planStation's checks, but for a callsign not entered yet. One who
// only listens has none, and every setting is still theirs to change.
bool checkSettings(const OperatorSettings& settings, std::string& error,
                   const SettingsSource& source = {}, std::vector<std::string>* fields = nullptr);

// The same for the monitor, which these settings may allow where they allow no station.
std::optional<MonitorPlan> planMonitor(const OperatorSettings& settings, std::string& error,
                                       const SettingsSource& source = {},
                                       std::vector<std::string>* fields = nullptr);

}  // namespace ultra::app
