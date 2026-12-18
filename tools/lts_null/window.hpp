#pragma once

// One window of S7's false-candidate study (docs/study/s7_structure/README.md, False candidates):
// a reply window of one scene alone, with the filter's and the search's context before it, read as
// rx reads it. Nothing of it, its samples or its filter's history, is another window's.

#include <cstddef>
#include <span>

#include "base/sample_time.hpp"
#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"
#include "sim/random.hpp"
#include "sync/lts_search.hpp"

namespace ultra::ltsnull {

enum class Scene : unsigned char {
    White,    // white noise through the simulated radio's receiver
    Silence,  // digital silence: the sound card's zeros
};

// One window's counts over the peaks that can place an origin in it: the window's starts and the
// design delay after its last.
struct WindowCounts {
    double cfo_hz = 0.0;        // the call's prior the window is searched at
    std::size_t crossings = 0;  // starts whose statistic is at or above the threshold
    std::size_t retained = 0;   // peaks reported at the real window end, including earlier origins
    std::size_t reads = 0;  // candidates whose origin lies in the window, found as rx finds them
    double max_statistic = 0.0;  // the largest statistic
};

// The search at the production width (link::replyWindowStarts), its threshold the union bound for
// `false_per_window` (rx's: 10^-3).
sync::LtsSearch nullSearch(const phy::OfdmGeometry& geometry, double false_per_window);

// Count a window of an analytic recording starting at sample zero. The recording must supply
// the pair statistic through the last start plus the design delay, with context on both sides.
WindowCounts countWindow(const sync::LtsSearch& search, std::span<const dsp::Complex> analytic,
                         double cfo_hz, SampleTime from, SampleTime to);

// The window drawn from `random`: its scene from the child "noise", its CFO prior uniform in
// +-20 Hz from the child "prior".
WindowCounts nullWindow(const sync::LtsSearch& search, Scene scene, const sim::Random& random);

}  // namespace ultra::ltsnull
