#include <bit>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "audio/wav_file.hpp"
#include "check.hpp"

namespace ultra::audio {

namespace {

std::filesystem::path scratchFile(const std::string& name) {
    return std::filesystem::temp_directory_path() / ("ultra_test_wav_" + name + ".wav");
}

void putLe(std::vector<std::uint8_t>& bytes, std::uint32_t value, std::size_t count) {
    for (std::size_t i = 0; i < count; ++i)
        bytes.push_back(static_cast<std::uint8_t>((value >> (8 * i)) & 0xFFU));
}

struct Layout {
    std::uint16_t tag;  // 1 PCM, 3 float
    std::uint16_t channels;
    std::uint16_t bits;
    bool extensible;
};

// A WAV file as another program writes it, with a chunk before the data to skip.
void writeRaw(const std::filesystem::path& path, const Layout& layout,
              const std::vector<std::uint32_t>& samples) {
    const std::size_t width = layout.bits / 8U;
    std::vector<std::uint8_t> fmt;
    putLe(fmt, layout.extensible ? 0xFFFEU : layout.tag, 2);
    putLe(fmt, layout.channels, 2);
    putLe(fmt, 48000, 4);
    putLe(fmt, static_cast<std::uint32_t>(48000 * width * layout.channels), 4);
    putLe(fmt, static_cast<std::uint32_t>(width * layout.channels), 2);
    putLe(fmt, layout.bits, 2);
    if (layout.extensible) {
        putLe(fmt, 22, 2);
        putLe(fmt, layout.bits, 2);
        putLe(fmt, 0, 4);  // channel mask
        putLe(fmt, layout.tag, 2);
        for (int i = 0; i < 14; ++i)
            fmt.push_back(0);  // the GUID's remaining bytes
    }
    std::vector<std::uint8_t> file = {'R', 'I', 'F', 'F', 0, 0, 0, 0, 'W', 'A', 'V', 'E'};
    file.insert(file.end(), {'f', 'm', 't', ' '});
    putLe(file, static_cast<std::uint32_t>(fmt.size()), 4);
    file.insert(file.end(), fmt.begin(), fmt.end());
    file.insert(file.end(), {'L', 'I', 'S', 'T', 3, 0, 0, 0, 'a', 'b', 'c', 0});  // odd: padded
    file.insert(file.end(), {'d', 'a', 't', 'a'});
    putLe(file, static_cast<std::uint32_t>(samples.size() * width), 4);
    for (const std::uint32_t sample : samples)
        putLe(file, sample, width);
    std::ofstream out(path, std::ios::binary);
    out.write(reinterpret_cast<const char*>(file.data()),
              static_cast<std::streamsize>(file.size()));
}

}  // namespace

ULTRA_TEST(writtenAudioReadsBackWithin16BitRounding) {
    const std::vector<float> samples = {0.0F, 0.5F, -0.5F, 0.999F, -1.0F, 0.123456F};
    const std::filesystem::path path = scratchFile("round_trip");
    CHECK(writeWav(path, {.sample_rate_hz = 48000.0, .samples = samples}));
    std::string error;
    const std::optional<WavAudio> read = readWav(path, 0, error);
    CHECK(read.has_value());
    if (!read) return;
    CHECK(read->sample_rate_hz == 48000.0);
    CHECK(read->samples.size() == samples.size());
    for (std::size_t n = 0; n < samples.size() && n < read->samples.size(); ++n)
        CHECK_NEAR(read->samples[n], samples[n], 1.0 / 32768.0);
    std::filesystem::remove(path);
}

ULTRA_TEST(readsFloat24BitExtensibleAndAChannel) {
    const std::filesystem::path path = scratchFile("formats");
    std::string error;
    writeRaw(path, {.tag = 3, .channels = 1, .bits = 32, .extensible = false},
             {std::bit_cast<std::uint32_t>(0.25F), std::bit_cast<std::uint32_t>(-0.75F)});
    std::optional<WavAudio> read = readWav(path, 0, error);
    CHECK(read && read->samples == std::vector<float>({0.25F, -0.75F}));
    // 24-bit, two channels, extensible: the second channel holds -0.5 and 0.25.
    writeRaw(path, {.tag = 1, .channels = 2, .bits = 24, .extensible = true},
             {0x100000U, 0xC00000U, 0x000000U, 0x200000U});
    read = readWav(path, 1, error);
    CHECK(read && read->samples == std::vector<float>({-0.5F, 0.25F}));
    CHECK(!readWav(path, 2, error));
    CHECK(error == "no such channel");
    std::filesystem::remove(path);
}

// A file that cannot be written (here, into a directory that does not exist) is reported.
ULTRA_TEST(aWriteThatCannotHappenFails) {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "ultra_test_no_such_dir" / "out.wav";
    CHECK(!writeWav(path, WavAudio{.sample_rate_hz = 48000.0, .samples = {0.5F, -0.5F}}));
}

ULTRA_TEST(refusesWhatIsNotAWav) {
    const std::filesystem::path path = scratchFile("garbage");
    std::ofstream(path) << "this is not audio";
    std::string error;
    CHECK(!readWav(path, 0, error));
    CHECK(!error.empty());
    std::filesystem::remove(path);
}

}  // namespace ultra::audio
