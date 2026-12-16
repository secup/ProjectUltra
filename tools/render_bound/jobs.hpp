#pragma once

// render_bound's cases (main.cpp): one job each, encoded from a seed's file as a call's sender
// encodes it, and its render timed from dispatch until Playout has its audio.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "sync/chirp.hpp"

namespace ultra::renderbound {

enum class Geometry : std::uint8_t { Wide, Narrow, Robust };

struct Case {
    Geometry geometry;
    RungCode rung;
    std::size_t members;
    bool vox;  // the slowest station's 500 ms attack and the engine's margin of lead-in
    sync::ChirpOrder order;  // the burst's mark: either chirp order
};

// What one seed's job took, in ns: an OFDM job from an empty cache (a rung move) and with its
// head and members rendered ahead (renderAhead's), a robust job by the direct path (cold only).
struct Timed {
    std::int64_t cold_ns;
    std::int64_t hot_ns;
    bool same_audio;  // hot played exactly what cold did (a robust job: true)
};

// Wideband rungs 4-13 at the call's window, 500 Hz rungs 4-13 at two and four members, robust
// rungs 1-3 at the call's window; each under PTT, VOX or both, and in both mark orders.
std::vector<Case> casesFor(bool wide, bool narrow, bool ptt, bool vox);

// One job of `c` on `seed`: the same air for every keying and cache, so the arms pair.
Timed timeCase(const Case& c, std::uint64_t seed);

}  // namespace ultra::renderbound
