#pragma once

// The one absolute receive level: digital silence. Part of the signal policy
// (sync/signal_policy.hpp includes every part).

namespace ultra {
namespace sync {
namespace signal_policy {

// Below one step of a 24-bit converter (2^-23 of full scale = 1.2e-7): no live input, only a muted
// or disconnected stream (or unwritten memory), reads this low. The ONE absolute level the
// receiver may test; every other presence decision is a ratio or relative to measured noise
// (INV-RX-LEVEL-001).
inline constexpr float kDigitalSilenceRms = 1.0e-7f;

}  // namespace signal_policy
}  // namespace sync
}  // namespace ultra
