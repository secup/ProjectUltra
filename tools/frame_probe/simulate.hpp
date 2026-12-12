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
    double peak = 0.5;  // the audio's peak: the player's radio reaches PEP there at drive 0
    // The player's radio's audio gain against that level, as its operator set it: below 0 the
    // radio never reaches PEP (the channel SNR scale is its PEP, so every frame arrives that much
    // weaker), above 0 its ALC and PA hold the overdriven audio at PEP.
    double drive_db = 0.0;
};

struct SimCapture {
    std::vector<float> recorded;
    sim::LinkTruth truth;
};

SimCapture simulateCapture(const std::vector<float>& played, const SimChannel& channel);

}  // namespace ultra::probe
