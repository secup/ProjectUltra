#pragma once

#include "replay/bundle_loader.hpp"
#include "replay/divergence_report.hpp"

#include <cstddef>
#include <string>

namespace ultra::replay {

struct ReplayOptions {
    std::string audio_side = "rx";
    bool realtime = false;
    size_t block_samples = 960;
    int drain_ms = 3000;
    // Station actions apply this long after their live time. Most are the protocol's reaction to
    // a frame the receiver just decoded (the PONG to a PING, CONNECTED to a CONNECT_ACK, a data
    // mode to a CONNECT): applied first, an action changes how the replay decodes that very frame
    // (a PONG's "no more bare chirps" before the PING is classified). The bundle's audio start is
    // known to ~10 ms (total_fed's resolution), and every reaction keys the transmitter, whose
    // receive blank (>= 150 ms lead-in on a half-duplex radio) leaves nothing to hear meanwhile.
    int action_delay_ms = 100;
};

ReplayTimeline runReplay(const Bundle& bundle,
                         const ParsedTimeline& live,
                         const ReplayOptions& options);

} // namespace ultra::replay
