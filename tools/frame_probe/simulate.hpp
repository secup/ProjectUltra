#pragma once

// The probe's transmission through the simulated air: one station plays it with its PTT keyed,
// another records, on the channel server with its radios, sound-card clocks and path.

#include <cstdint>
#include <optional>
#include <vector>

#include "sim/air.hpp"

namespace ultra::probe {

struct SimChannel {
    double snr_db = 0.0;
    std::optional<sim::FadingProfile> fading = std::nullopt;
    double dial_hz = 0.0;    // how far the player's dial sits above the recorder's
    double clock_ppm = 0.0;  // how fast the recorder's sound card runs against the player's
    std::uint64_t seed = 1;
    double peak = 0.5;  // the audio's peak: the player's radio reaches PEP there
};

struct SimCapture {
    std::vector<float> recorded;
    sim::LinkTruth truth;
};

SimCapture simulateCapture(const std::vector<float>& played, const SimChannel& channel);

}  // namespace ultra::probe
