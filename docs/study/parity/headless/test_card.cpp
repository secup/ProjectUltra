// One silent card with no channel or peer. Opening a call must queue, key,
// play and retire exactly one complete transmission on the sample clock.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <sstream>
#include <string>

#include "sweep_common/stations.hpp"
#include "v1_card.hpp"
#include "v1_data.hpp"

namespace {

bool checkedCutoff() {
    using namespace ultra::parity;
    // An earlier control, a completed DATA key-down, one reported by
    // lookahead beyond the cutoff and one without a playout report.
    const KeyLevel levels[] = {
        {0, 10, 1, 1, 10, 20}, {30, 10, 1, 1, 40, 50}, {60, 10, 1, 1, 70, 80}, {90, 10, 1, 1}};
    V1Data row{};
    row.waveform = "MC-DPSK";
    row.modulation = "16FSK";
    row.rate = "R1/4";
    row.session_rate = row.rate;
    row.compact = 1;
    row.members = 1;
    row.seq = 7;
    V1Data rows[] = {row, row, row};
    for (std::size_t i = 0; i < 3; ++i)
        rows[i].key_down = i + 1;
    std::ostringstream out;
    // At 50 the first DATA ends exactly on the cutoff. At 79 the next
    // key-down has one sample to go. At 100 the last has no report.
    writeV1Rows(out, 'A', levels, rows, 50);
    writeV1Rows(out, 'B', levels, rows, 79);
    writeV1Rows(out, 'A', levels, rows, 100);
    const std::string text = out.str();
    return text.starts_with("A,1,30,10,40,50,1,0,1,7,") &&
           text.find("\nB,2,60,10,70,80,0,0,1,7,") != std::string::npos &&
           text.find("\nA,2,60,10,70,80,1,0,1,7,") != std::string::npos &&
           text.find("\nA,3,90,10,-1,-1,0,0,1,7,") != std::string::npos &&
           text.ends_with(",R1/4,0,1\n");
}

bool run() {
    const auto radio = ultra::sweep::stationConfig({}, -1.0);
    ultra::parity::V1Card card(radio, "VE2ABC", "W1AW", ".");
    if (!pu_v1_dial_message(card.station(), "Silent card")) return false;
    std::array<float, 480> heard{};
    std::array<float, 480> played{};
    bool keyed = false;
    bool audible = false;
    for (std::size_t i = 1; i <= 1500; ++i) {
        const bool ptt = card.period(heard, played);
        if (card.report().samples != static_cast<ultra::SampleTime>(i * heard.size())) return false;
        if (card.report().received >= 0 || card.report().connected >= 0 ||
            card.report().confirmed >= 0 || card.report().failed >= 0)
            return false;
        if (ptt) keyed = true;
        for (float s : played) {
            if (!std::isfinite(s) || std::abs(s) > 0.501F) return false;
            if (s != 0.0F) {
                if (!ptt) return false;
                audible = true;
            }
        }
        if (card.completed() == 1 && !ptt) {
            const auto levels = card.levels();
            return keyed && audible && levels.size() == 1 && levels[0].count > 0 &&
                   levels[0].frame_start >= levels[0].queued &&
                   levels[0].frame_end - levels[0].frame_start ==
                       static_cast<ultra::SampleTime>(levels[0].count) &&
                   std::abs(levels[0].raw_peak * levels[0].gain - ultra::sweep::kPeak) < 1e-10;
        }
    }
    return false;
}

}  // namespace

int main() {
    if (checkedCutoff() && run()) return 0;
    std::fputs("v1 card clock, playout or drive check failed\n", stderr);
    return 1;
}
