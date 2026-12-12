#pragma once

// A recording on disk, as a rig delivers it: a WAV file, or a raw .f32 (48 kHz mono float32,
// little-endian, no header: what the Windows capture probe writes).

#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>

#include "audio/wav_file.hpp"

namespace ultra::probe {

// One channel of the recording; a raw .f32 has one, at 48 kHz. nullopt, and `error` says why,
// when the file cannot be read.
std::optional<audio::WavAudio> readCapture(const std::filesystem::path& path, std::size_t channel,
                                           std::string& error);

// Writes a raw .f32 when the path ends in .f32, else a 16-bit WAV. false on an I/O error.
bool writeCapture(const std::filesystem::path& path, const audio::WavAudio& audio);

}  // namespace ultra::probe
