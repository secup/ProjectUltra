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
#include "rig/radio_config.hpp"

namespace ultra::app {

// Kept beside the settings. An override removes its entry so a later refusal names only the
// values still coming from the file.
struct SettingsSource {
    std::string file;
    std::map<std::string, std::size_t> lines;
    // The first value that does not parse of those the TNC alone reads, with its line. It stands at
    // its default, and planHost refuses it.
    std::string host_fault{};
    std::string at(const std::string& name) const;
};

struct OperatorSettings {
    std::string callsign;
    // The radio's sound devices by their whole names. No station runs without both: the system's
    // default is the computer's own microphone and loudspeakers.
    std::string capture;
    std::string playback;
    // The input's channel that carries the radio, from 1; 0: all of them, averaged. Averaged with
    // one that carries nothing of it, the radio has half its level, and the other's noise.
    int input_channel = 0;
    // What keys the radio: its VOX, a serial port's line, or the radio's own command (CAT). `port`
    // is the serial port, or a network radio's host:port.
    audio::PttConfig ptt;
    // The radio on CAT, as rig::RadioSettings takes each (rig.md, The settings). `radio`: empty
    // when CAT reaches none, which a radio keyed by CAT cannot do without; the others only say how.
    std::string radio;
    std::string cat_port;  // where RTS or DTR of another port keys it; empty: the same port
    std::string keying_baud;
    std::string keying_audio;
    std::string cat_lines;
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
    // The air to the card's input and its output to the radio. Unset: assumedLatency().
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
    // The TNC's (app.md, The TNC): where a host program connects, its commands on `host_port` and
    // its data on the next one. Another address than this computer's own lets others there run the
    // station.
    std::string host_address = "127.0.0.1";
    int host_port = 8300;
    // After a host's ABORT the station sends the callsign it then owes by itself.
    bool ident_after_abort = true;
    // Where a file that another station sends to the TNC goes; empty: it is not kept.
    std::string received_folder;
    // The duty meter's window, and the rig's rating if either part of one is entered: no fraction
    // is 100 %, no longest key-down is the window.
    double duty_window_min = static_cast<double>(engine::kDefaultDutyWindow) / (60.0 * 48000.0);
    std::optional<double> duty_limit_pct;
    std::optional<double> duty_longest_s;

    friend bool operator==(const OperatorSettings&, const OperatorSettings&) = default;
};

// What keys the radio and asks it.
struct RadioPlan {
    audio::PttConfig ptt;
    std::optional<rig::RadioConfig> radio;  // CAT's; none: only `ptt` and the card reach the radio
    SampleTime longest_key_down = 0;        // keyed any longer, something is wrong
};

struct StationPlan : RadioPlan {
    engine::StationSettings station;  // Threads; its seed is the caller's to draw
    audio::SoundCardConfig card;
};

// The station as one that only listens (Monitoring): it needs no callsign and no keying.
struct MonitorPlan {
    audio::SoundCardConfig card;              // capture alone
    std::optional<rig::RadioConfig> radio{};  // on CAT, to read where it stands and nothing else
    std::optional<std::filesystem::path> save_to{};
    std::uint64_t bytes_a_day = 0;

    friend bool operator==(const MonitorPlan&, const MonitorPlan&) = default;
};

// A keying kind as the settings file and a command line name it: "vox", "rts", "dtr", "cat".
const char* keyingName(audio::PttKind kind);
std::optional<audio::PttKind> keyingNamed(const std::string& name);
constexpr bool keyedByLine(audio::PttKind kind) {
    return kind == audio::PttKind::SerialRts || kind == audio::PttKind::SerialDtr;
}
// What a command of this kind is taken to need until one is measured.
double firstCommandMs(audio::PttKind kind);

// What a card's latencies are taken as until they are entered.
struct CardLatency {
    SampleTime input = 0;
    SampleTime output = 0;
};
CardLatency assumedLatency(const audio::SoundCardConfig& card);

// The station and card of `settings`, checked before any device opens; none, and `error` in plain
// words, when a value is out of range or no station may run on them. The optional list holds
// the names behind the first fault even for values entered in the window. Empty on success.
std::optional<StationPlan> planStation(const OperatorSettings& settings, std::string& error,
                                       const SettingsSource& source = {},
                                       std::vector<std::string>* fields = nullptr);

// Whether `settings` may be kept: planStation's checks, but for a callsign or a sound
// device not chosen yet: starting asks for those. One who only listens has no callsign and no
// output, and every setting is still theirs to change.
bool checkSettings(const OperatorSettings& settings, std::string& error,
                   const SettingsSource& source = {}, std::vector<std::string>* fields = nullptr);

// The same for the monitor, which these settings may allow where they allow no station.
std::optional<MonitorPlan> planMonitor(const OperatorSettings& settings, std::string& error,
                                       const SettingsSource& source = {},
                                       std::vector<std::string>* fields = nullptr);

// Where the TNC takes a host program (app.md, The TNC). Only the TNC asks: a wrong one keeps nobody
// else from starting.
struct HostPlan {
    std::string address;                // IPv4
    std::uint16_t port = 0;             // commands; data on the next one
    std::filesystem::path received_to;  // empty: files from the air are not kept
};
std::optional<HostPlan> planHost(const OperatorSettings& settings, std::string& error,
                                 const SettingsSource& source = {},
                                 std::vector<std::string>* fields = nullptr);

// The radio alone, by the same check, whatever else is not set yet: `longest_key_down` is the
// caller's to say.
std::optional<RadioPlan> planRadio(const OperatorSettings& settings, std::string& error);

}  // namespace ultra::app
