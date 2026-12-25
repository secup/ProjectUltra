#pragma once

// WAV files: a recorded sound card. Captures from a rig or a channel simulator come in as WAV,
// and test transmissions leave as WAV for a player on the other end.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <span>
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

// A WAV that grows, in 16-bit PCM: a sample beyond full scale is clipped to it.
class WavWriter {
   public:
    WavWriter(const std::filesystem::path& path, std::size_t channels, double sample_rate_hz);
    // Whole frames, one sample a channel in turn. false on an I/O error, now or before.
    bool append(std::span<const float> frames);
    // Writes the length so far into the header and hands all of it to the system: the file reads
    // whole from here on. false on an I/O error, now or before.
    bool sync();

   private:
    void header();
    std::ofstream out_;
    std::uint32_t channels_;
    std::uint32_t rate_;
    std::uint32_t data_bytes_ = 0;
    std::vector<char> bytes_;
};

// One channel of 16-bit PCM. writeWav replaces an existing file.
bool writeWav(const std::filesystem::path& path, const WavAudio& audio);

// Claims the name at open. An existing file is left alone. On a failed write or close, removes
// the incomplete file and reports any cleanup error.
bool createWav(const std::filesystem::path& path, const WavAudio& audio, std::string& error);

}  // namespace ultra::audio
