#pragma once

// What an operator sets, in an operator's units, and the station it makes: every frontend reads
// the same settings and refuses the same ones (docs/design/app.md).

#include <optional>
#include <string>

#include "audio/sound_card.hpp"
#include "base/band.hpp"
#include "engine/station_core.hpp"

namespace ultra::app {

struct OperatorSettings {
    std::string callsign;
    // A sound card's name, or a part of it no other holds; empty: the system default.
    std::string capture;
    std::string playback;
    // The radio keys by VOX: audio it swallows before it transmits, how long it stays keyed after
    // the last, and how long it then takes to hear again.
    double vox_attack_ms = 30.0;
    double vox_hang_ms = 500.0;
    double rx_recovery_ms = 20.0;
    // The air to the card's input and its output to the radio. Unset, the card's own buffering.
    std::optional<double> input_latency_ms;
    std::optional<double> output_latency_ms;
    double tx_level = 0.5;  // the transmit envelope's peak, as a fraction of full scale
    Band band = Band::Wide;
    // What a station that calls gets: only when the operator says so is it answered.
    session::Answering answering = session::Answering::Off;
    // A call this station places stays up once its items are received, and the turn passes between
    // the stations until one of them hangs up (link.md, Turn hand-over).
    bool keep_open = false;
    // The duty meter's window, and the rig's rating if either part of one is entered: no fraction
    // is 100 %, no longest key-down is the window.
    double duty_window_min = static_cast<double>(engine::kDefaultDutyWindow) / (60.0 * 48000.0);
    std::optional<double> duty_limit_pct;
    std::optional<double> duty_longest_s;

    friend bool operator==(const OperatorSettings&, const OperatorSettings&) = default;
};

struct StationPlan {
    engine::StationSettings station;  // Threads, VOX; its seed is the caller's to draw
    audio::SoundCardConfig card;
};

// The station and card of `settings`, checked before any device opens; none, and `error` in plain
// words, when a value is out of range or no station may run on them.
std::optional<StationPlan> planStation(const OperatorSettings& settings, std::string& error);

}  // namespace ultra::app
