#pragma once

// robust_fer's command line (main.cpp's header comment): the plan it asks for, or none when it is
// malformed (exit 2).

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "rx/read_budget.hpp"
#include "sim/if_filter.hpp"
#include "sim/path.hpp"

namespace ultra::robustfer {

// The robust modems by name: as --modem takes them, as the rows show them.
struct ModemName {
    Modulation modulation;
    const char* option;
    const char* shown;
};
inline constexpr std::array<ModemName, 4> kModemNames{{{Modulation::Fsk16, "fsk16", "16-FSK"},
                                                       {Modulation::Dbpsk, "dbpsk", "DBPSK"},
                                                       {Modulation::Dqpsk, "dqpsk", "DQPSK"},
                                                       {Modulation::Spread, "spread", "spread"}}};

struct Plan {
    std::vector<RungCode> rungs;  // robust data rungs (1-3), in the order given
    // The modem every rung's block is sent on (dataShapeOn); none: each rung's own.
    std::optional<Modulation> modem;
    std::vector<double> snrs;  // channel SNR, connect_sweep's and transfer_sweep's scale
    std::string fading = "awgn";
    std::optional<sim::FadingProfile> profile;  // the fading's, none on AWGN
    double dial_hz = 7.3;                       // the dials' difference (sweep::Radios)
    double clock_ppm = 0.0;                     // the cards' difference (sweep::Radios)
    std::uint64_t frames = 200;
    std::uint64_t seed = 1;  // frame f of a point runs on seed + f
    std::uint64_t jobs = 1;
    double require_fer = 2.0;  // exit 3 when a row's FER reaches it; above 1, never
    // --outcomes: every frame's outcome appended to this file in ofdm_fer's outcome format, the
    // arm named tx_label, so two runs on the same seeds pair frame by frame
    // (tools/ofdm_fer/paired_outcomes.py --by tx).
    std::string outcomes;
    std::string tx_label = "station";
    // --read-budget BOUND:READ:PASS, samples at 48 kHz: the station's read budget on every frame
    // (rx::ReadBudget's decode_bound and robust costs); none: unbudgeted, every read and pass runs.
    std::optional<rx::ReadBudget> read_budget;
    // --if-filter LOW,HIGH[,SKIRT[,TILT]]: the receiving radio's IF filter (sweep::parseIfFilter);
    // none: the audio passes as it arrives.
    std::optional<sim::IfFilter> if_filter;
};

// The plan of `args` (argv after the program name); none when an option is unknown or repeated, a
// value does not parse whole or lies outside its range.
std::optional<Plan> planOf(std::span<const std::string> args);

}  // namespace ultra::robustfer
