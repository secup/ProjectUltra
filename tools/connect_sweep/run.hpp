#pragma once

// One CONNECT between two whole stations over the simulated air (docs/design/tools.md): A calls
// B, each a StationCore behind its own virtual sound card and radio, and the run ends when both
// are connected, when A gives up, or at the timeout.

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "connect_sweep/truth.hpp"
#include "sim/path.hpp"

namespace ultra::sweep {

// One cell of the sweep: the channel both ways and how both radios key.
struct Cell {
    double snr_db = 10.0;                      // each sender's PEP over the other's noise, 3 kHz
    std::optional<sim::FadingProfile> fading;  // none: AWGN
    double dial_hz = 0.0;                      // B's dial above A's: each radio off by half
    double clock_ppm = 0.0;                    // B's card clock against A's: each off by half
    bool vox = false;                          // VOX with a 500 ms hang; else PTT by CAT
    double timeout_s = 300.0;
};

struct RunResult {
    bool connected = false;  // both ends Connected at the end, the only success
    double connect_s = 0.0;  // the later end's Connected on the air, from the call
    int attempts = 0;        // A's key-downs until it connected, or in all
    int a_connects = 0;      // Connected events, each end: exactly one each on a success
    int b_connects = 0;
    int a_found = 0;  // frames each receiver found, and decoded
    int a_decoded = 0;
    int b_found = 0;
    int b_decoded = 0;
    bool call_failed = false;  // A gave up after its attempts
    // Every frame each end heard, against its path's truth: [0] A's, [1] B's. One per frame found.
    std::array<std::vector<TruthReading>, 2> readings;
};

// Whether both cards can run clock_ppm apart: each, off by half either way, resamples to the air
// and back, so both steps must stay within the resampler's range (dsp::kMaxStepOffset).
bool clockFits(double clock_ppm);

RunResult runConnect(const Cell& cell, std::uint64_t seed);

}  // namespace ultra::sweep
