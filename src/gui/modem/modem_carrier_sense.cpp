// modem_carrier_sense.cpp - Half-duplex turnaround timing for ModemEngine
//
// Carrier sense itself is SpectralCarrierSense (src/audio/spectral_carrier_sense.cpp,
// INV-CS-SPECTRAL-001), read through ModemEngine::channelIdleForTx / channelActiveForTx.

#include "modem_engine.hpp"
#include <algorithm>
#include <chrono>

namespace ultra {
namespace gui {

uint32_t ModemEngine::peerTxReleaseRemainingMs() const {
    const uint32_t release = peer_tx_release_ms_.load(std::memory_order_relaxed);
    if (release == 0) return 0;
    // When the peer's audio ended, as late as the evidence allows (an early guess keys into its
    // release, a late one only waits longer): the last completed decode (after its frame's audio)
    // and the carrier sense's last hits (each after the audio that made it) - whichever is latest.
    // The sense alone can be stale (a peer under its reach) and the decode alone early (a burst
    // whose last frames failed).
    const int64_t end = std::max({last_rx_complete_ms_.load(std::memory_order_relaxed),
                                  spectral_carrier_sense_.lastBusyAtMs(),
                                  spectral_carrier_sense_.lastActiveAtMs()});
    if (end == ultra::audio::SpectralCarrierSense::kNever) return 0;  // nothing heard yet
    const int64_t elapsed = clock_.ms() - end;
    if (elapsed < 0) return release;
    if (static_cast<uint64_t>(elapsed) >= release) return 0;
    return static_cast<uint32_t>(release - static_cast<uint32_t>(elapsed));
}

} // namespace gui
} // namespace ultra
