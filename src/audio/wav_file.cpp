#include "audio/wav_file.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <span>

namespace ultra::audio {

namespace {

constexpr std::uint16_t kFormatPcm = 1;
constexpr std::uint16_t kFormatFloat = 3;
constexpr std::uint16_t kFormatExtensible = 0xFFFE;

// Little-endian fields, whatever the host's byte order.
std::uint32_t le(std::span<const std::uint8_t> bytes) {
    std::uint32_t value = 0;
    for (std::size_t i = bytes.size(); i > 0; --i)
        value = (value << 8U) | bytes[i - 1];
    return value;
}

struct Format {
    std::uint16_t tag = 0;
    std::uint16_t channels = 0;
    std::uint32_t rate = 0;
    std::uint16_t bits = 0;
};

std::optional<Format> parseFormat(std::span<const std::uint8_t> body) {
    if (body.size() < 16) return std::nullopt;
    Format format{.tag = static_cast<std::uint16_t>(le(body.subspan(0, 2))),
                  .channels = static_cast<std::uint16_t>(le(body.subspan(2, 2))),
                  .rate = le(body.subspan(4, 4)),
                  .bits = static_cast<std::uint16_t>(le(body.subspan(14, 2)))};
    // An extensible header names its format in the first two bytes of the sub-format GUID.
    if (format.tag == kFormatExtensible && body.size() >= 26)
        format.tag = static_cast<std::uint16_t>(le(body.subspan(24, 2)));
    return format;
}

// One sample in full scale.
float decodeSample(const Format& format, std::span<const std::uint8_t> bytes) {
    const std::uint32_t raw = le(bytes);
    if (format.tag == kFormatFloat) return std::bit_cast<float>(raw);
    const unsigned shift = 32U - format.bits;
    const auto value = static_cast<std::int32_t>(raw << shift);  // sign in the top bit
    return static_cast<float>(static_cast<double>(value) / 2147483648.0);
}

bool supported(const Format& format) {
    if (format.tag == kFormatFloat) return format.bits == 32;
    return format.tag == kFormatPcm &&
           (format.bits == 16 || format.bits == 24 || format.bits == 32);
}

std::vector<float> decodeChannel(const Format& format, std::span<const std::uint8_t> data,
                                 std::size_t channel) {
    const std::size_t width = format.bits / 8U;
    const std::size_t frame = width * format.channels;
    std::vector<float> samples(data.size() / frame);
    for (std::size_t n = 0; n < samples.size(); ++n)
        samples[n] = decodeSample(format, data.subspan(n * frame + channel * width, width));
    return samples;
}

void put(std::ofstream& out, std::uint32_t value, std::size_t bytes) {
    for (std::size_t i = 0; i < bytes; ++i)
        out.put(static_cast<char>((value >> (8 * i)) & 0xFFU));
}

}  // namespace

std::optional<WavAudio> readWav(const std::filesystem::path& path, std::size_t channel,
                                std::string& error) {
    std::ifstream in(path, std::ios::binary);
    const std::vector<std::uint8_t> file{std::istreambuf_iterator<char>(in), {}};
    const std::span<const std::uint8_t> bytes(file);
    if (bytes.size() < 12 || std::memcmp(bytes.data(), "RIFF", 4) != 0 ||
        std::memcmp(bytes.data() + 8, "WAVE", 4) != 0) {
        error = "not a RIFF/WAVE file";
        return std::nullopt;
    }
    std::optional<Format> format;
    for (std::size_t at = 12; at + 8 <= bytes.size();) {
        const std::size_t size = le(bytes.subspan(at + 4, 4));
        const std::span<const std::uint8_t> body =
            bytes.subspan(at + 8, std::min(size, bytes.size() - at - 8));
        if (std::memcmp(bytes.data() + at, "fmt ", 4) == 0) format = parseFormat(body);
        if (std::memcmp(bytes.data() + at, "data", 4) == 0 && format) {
            if (!supported(*format) || channel >= format->channels) {
                error = !supported(*format) ? "unsupported sample format" : "no such channel";
                return std::nullopt;
            }
            return WavAudio{.sample_rate_hz = static_cast<double>(format->rate),
                            .samples = decodeChannel(*format, body, channel)};
        }
        at += 8 + size + (size & 1U);  // chunks are padded to an even length
    }
    error = "no format and data chunks";
    return std::nullopt;
}

bool writeWav(const std::filesystem::path& path, const WavAudio& audio) {
    std::ofstream out(path, std::ios::binary);
    const auto data_bytes = static_cast<std::uint32_t>(audio.samples.size() * 2);
    const auto rate = static_cast<std::uint32_t>(std::lround(audio.sample_rate_hz));
    out.write("RIFF", 4);
    put(out, 36 + data_bytes, 4);
    out.write("WAVEfmt ", 8);
    put(out, 16, 4);
    put(out, kFormatPcm, 2);
    put(out, 1, 2);  // channels
    put(out, rate, 4);
    put(out, rate * 2, 4);  // bytes per second
    put(out, 2, 2);         // bytes per frame
    put(out, 16, 2);        // bits per sample
    out.write("data", 4);
    put(out, data_bytes, 4);
    for (const float sample : audio.samples) {
        const double clipped = std::clamp(static_cast<double>(sample), -1.0, 32767.0 / 32768.0);
        put(out,
            static_cast<std::uint32_t>(static_cast<std::int32_t>(std::lround(clipped * 32768.0))),
            2);
    }
    out.close();  // the last buffered bytes reach the file here, and may fail
    return !out.fail();
}

}  // namespace ultra::audio
