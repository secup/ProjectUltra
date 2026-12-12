#pragma once

// WAV files: a recorded sound card. Captures from a rig or a channel simulator come in as WAV,
// and test transmissions leave as WAV for a player on the other end.

#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace ultra::audio {

// One channel of audio at its sample rate, in full scale (-1..1).
struct WavAudio {
    double sample_rate_hz = 0.0;
    std::vector<float> samples;
};

// One channel of a WAV file: PCM of 16, 24 or 32 bits, or 32-bit float, with a plain or an
// extensible format header. nullopt, and `error` says why, when the file is not such a WAV or
// has no such channel.
std::optional<WavAudio> readWav(const std::filesystem::path& path, std::size_t channel,
                                std::string& error);

// Writes the audio as one channel of 16-bit PCM, the format every player takes; a sample beyond
// full scale is clipped to it. false on an I/O error.
bool writeWav(const std::filesystem::path& path, const WavAudio& audio);

}  // namespace ultra::audio
