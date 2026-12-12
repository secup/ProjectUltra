#include "frame_probe/capture.hpp"

#include <array>
#include <bit>
#include <cstdint>
#include <fstream>
#include <system_error>
#include <vector>

#include "base/units.hpp"

namespace ultra::probe {

namespace {

constexpr std::size_t kFloatBytes = 4;

bool isRawFloat(const std::filesystem::path& path) {
    return path.extension() == ".f32";
}

std::optional<audio::WavAudio> readRawFloat(const std::filesystem::path& path, std::size_t channel,
                                            std::string& error) {
    std::error_code code;
    const std::uintmax_t size = std::filesystem::file_size(path, code);
    std::vector<char> bytes(code ? 0 : static_cast<std::size_t>(size));
    std::ifstream file(path, std::ios::binary);
    file.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    if (code || !file || channel != 0 || bytes.size() % kFloatBytes != 0) {
        error = channel != 0 ? "a raw .f32 has one channel" : "not a raw float32 file";
        return std::nullopt;
    }
    audio::WavAudio audio{.sample_rate_hz = kSampleRateHz, .samples = {}};
    audio.samples.reserve(bytes.size() / kFloatBytes);
    for (std::size_t i = 0; i < bytes.size(); i += kFloatBytes) {
        std::uint32_t word = 0;
        for (std::size_t b = 0; b < kFloatBytes; ++b)
            word |= static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[i + b])) << (8 * b);
        audio.samples.push_back(std::bit_cast<float>(word));
    }
    return audio;
}

bool writeRawFloat(const std::filesystem::path& path, const audio::WavAudio& audio) {
    std::ofstream file(path, std::ios::binary);
    for (const float sample : audio.samples) {
        const auto word = std::bit_cast<std::uint32_t>(sample);
        std::array<char, kFloatBytes> bytes{};
        for (std::size_t b = 0; b < kFloatBytes; ++b)
            bytes[b] = static_cast<char>((word >> (8 * b)) & 0xFFU);
        file.write(bytes.data(), bytes.size());
    }
    file.close();  // the last buffered bytes reach the file here, and may fail
    return !file.fail();
}

}  // namespace

std::optional<audio::WavAudio> readCapture(const std::filesystem::path& path, std::size_t channel,
                                           std::string& error) {
    return isRawFloat(path) ? readRawFloat(path, channel, error)
                            : audio::readWav(path, channel, error);
}

bool writeCapture(const std::filesystem::path& path, const audio::WavAudio& audio) {
    return isRawFloat(path) ? writeRawFloat(path, audio) : audio::writeWav(path, audio);
}

}  // namespace ultra::probe
