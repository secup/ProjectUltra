#pragma once

#include "ota_channel_core/models.hpp"

#include <cmath>

namespace ultra::sim {

// Compatibility aliases for simulator code. The canonical modem SNR reference
// constants live in ota_channel_core because that is where channel/noise
// injection is defined.
inline constexpr float kModemReferenceBroadbandRms =
    ota_channel_core::kModemReferenceBroadbandRms;
inline constexpr float kModemReferenceInBandRms =
    ota_channel_core::kModemReferenceInBandRms;
inline constexpr float kModemReferenceRms = kModemReferenceInBandRms;
inline constexpr double kModemReferencePower =
    ota_channel_core::kModemReferencePower;

}  // namespace ultra::sim
