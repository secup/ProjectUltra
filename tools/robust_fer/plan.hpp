#pragma once

// robust_fer's command line (main.cpp's header comment): the plan it asks for, or none when it is
// malformed (exit 2).

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "rx/read_budget.hpp"
#include "sim/if_filter.hpp"
#include "sim/path.hpp"
#include "sweep_common/options.hpp"
#include "sync/chirp.hpp"

namespace ultra::robustfer {

struct FrameSetup;

struct Plan {
    std::vector<RungCode> rungs;  // robust data rungs (1-3), in the order given
    std::vector<double> snrs;     // channel SNR, connect_sweep's and transfer_sweep's scale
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
    // (rx::ReadBudget's decode_bound, every robust modem's row at READ and PASS); none:
    // unbudgeted, every read and pass runs.
    std::optional<rx::ReadBudget> read_budget;
    // --if-filter LOW,HIGH[,SKIRT[,TILT]]: the receiving radio's IF filter (sweep::parseIfFilter);
    // none: the audio passes as it arrives.
    std::optional<sim::IfFilter> if_filter;
    // --band wide|narrow: the call's band. A rung the band does not carry, or a short chirp it
    // does not have, is refused.
    Band band = Band::Wide;
    // --chirp full|short: the DATA frame's chirp (FrameSetup::chirp). A short arm's outcomes take
    // the label station.short unless --tx-label names them.
    sync::ChirpLength chirp = sync::ChirpLength::Full;
    // --prior-error-hz E (with --chirp short): the short chirp's prior centred E Hz above the
    // offset the receiver hears, |E| at most the prior's bound (FrameSetup::prior_error_hz). A
    // nonzero E names its arm station.short.priorpE or .priormE unless --tx-label names it: the
    // prior's centre is the arm, so its frames pair with the full and centred arms' seeds.
    double prior_error_hz = 0.0;
    // --prior previous (either chirp, never with --prior-error-hz): each frame after the sender's
    // frame before it, a Short frame read at the prior a station keeps from that one when it
    // decoded, else Full (FrameSetup::prior_previous). The short arm is station.short.previous
    // unless --tx-label names it; every frame's prior column says "previous" or "unheard", the
    // same in both arms, so they pair on the frames whose frame before decoded.
    bool prior_previous = false;
    // --prior-bound-hz B (with --chirp short, not --prior previous): the centred prior's bound,
    // 0 < B < the short chirp's own phantom bound (from it rx reads at the chirp's own estimate);
    // none: kShortPriorBoundHz (FrameSetup::prior_bound_hz). A given B names its arm
    // station.short.boundB (after the prior's error, if one) unless --tx-label names it.
    std::optional<double> prior_bound_hz;
};

// The plan of `args` (argv after the program name); none when an option is unknown or repeated, a
// value does not parse whole or lies outside its range.
std::optional<Plan> planOf(std::span<const std::string> args);

// The same channel, counts and output path for DATA and call frames. No SNR for listening.
bool readSweep(const sweep::Options& options, Plan& plan);
// --band, if given: wide or narrow, and every rung of the plan one it carries.
bool readBand(const sweep::Options& options, Plan& plan);
FrameSetup setupOf(const Plan& plan, RungCode rung);

}  // namespace ultra::robustfer
