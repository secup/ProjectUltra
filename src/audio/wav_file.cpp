#include "audio/wav_file.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <span>
#include <string_view>
#include <system_error>

namespace ultra::audio {

namespace {

constexpr std::uint16_t kFormatPcm = 1;
constexpr std::uint16_t kFormatFloat = 3;
constexpr std::uint16_t kFormatExtensible = 0xFFFE;
constexpr std::uint32_t kSampleBytes = 2;    // written
constexpr std::uint32_t kRiffOverhead = 36;  // WAVE (4), fmt chunk (24) and data header (8)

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

void put(std::vector<char>& out, std::uint32_t value, std::size_t bytes) {
    for (std::size_t i = 0; i < bytes; ++i)
        out.push_back(static_cast<char>((value >> (8 * i)) & 0xFFU));
}

void wavHeader(std::vector<char>& out, std::uint32_t channels, std::uint32_t rate,
               std::uint32_t data_bytes) {
    const std::uint32_t frame_bytes = channels * kSampleBytes;
    const auto tag = [&](std::string_view name) {
        for (const char c : name)
            out.push_back(c);
    };
    out.clear();
    out.reserve(8 + kRiffOverhead);  // RIFF tag and size, then its payload before the samples
    tag("RIFF");
    put(out, kRiffOverhead + data_bytes, 4);
    tag("WAVEfmt ");
    put(out, 16, 4);
    put(out, kFormatPcm, 2);
    put(out, channels, 2);
    put(out, rate, 4);
    put(out, rate * frame_bytes, 4);  // bytes per second
    put(out, frame_bytes, 2);
    put(out, 8 * kSampleBytes, 2);  // bits per sample
    tag("data");
    put(out, data_bytes, 4);
}

void appendPcm(std::vector<char>& bytes, std::span<const float> frames) {
    bytes.reserve(bytes.size() + frames.size() * kSampleBytes);
    for (const float sample : frames) {
        const double clipped = std::clamp(static_cast<double>(sample), -1.0, 32767.0 / 32768.0);
        put(bytes, static_cast<std::uint32_t>(std::lround(clipped * 32768.0)), kSampleBytes);
    }
}

std::FILE* openExclusive(const std::filesystem::path& path) {
    if (path.empty()) return nullptr;
#if defined(_WIN32)
    std::FILE* file = nullptr;
    return _wfopen_s(&file, path.c_str(), L"wbx") == 0 ? file : nullptr;
#else
    return std::fopen(path.c_str(), "wbx");
#endif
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

WavWriter::WavWriter(const std::filesystem::path& path, std::size_t channels, double sample_rate_hz)
    : out_(path, std::ios::binary),
      channels_(static_cast<std::uint32_t>(channels)),
      rate_(static_cast<std::uint32_t>(std::lround(sample_rate_hz))) {
    header();
}

void WavWriter::header() {
    wavHeader(bytes_, channels_, rate_, data_bytes_);
    out_.write(bytes_.data(), static_cast<std::streamsize>(bytes_.size()));
}

bool WavWriter::append(std::span<const float> frames) {
    bytes_.clear();
    appendPcm(bytes_, frames);
    out_.write(bytes_.data(), static_cast<std::streamsize>(bytes_.size()));
    data_bytes_ += static_cast<std::uint32_t>(bytes_.size());
    return out_.good();
}

bool WavWriter::sync() {
    out_.seekp(0);
    header();
    out_.seekp(0, std::ios::end);
    out_.flush();
    return out_.good();
}

bool writeWav(const std::filesystem::path& path, const WavAudio& audio) {
    WavWriter out(path, 1, audio.sample_rate_hz);
    return out.append(audio.samples) && out.sync();
}

bool createWav(const std::filesystem::path& path, const WavAudio& audio, std::string& error) {
    error.clear();
    constexpr auto kMaxData = std::numeric_limits<std::uint32_t>::max() - kRiffOverhead;
    if (audio.samples.size() > kMaxData / kSampleBytes) {
        error = "recording exceeds the WAV size limit";
        return false;
    }
    // Prepare the complete recording before claiming the name so an allocation failure leaves
    // no partial file.
    std::vector<char> bytes;
    wavHeader(bytes, 1, static_cast<std::uint32_t>(std::lround(audio.sample_rate_hz)),
              static_cast<std::uint32_t>(audio.samples.size() * kSampleBytes));
    appendPcm(bytes, audio.samples);
    std::FILE* file = openExclusive(path);
    if (!file) {
        error = "could not create a new WAV file";
        return false;
    }
    const auto written = std::fwrite(bytes.data(), 1, bytes.size(), file);
    const bool whole = written == bytes.size() && std::ferror(file) == 0;
    if (std::fclose(file) == 0 && whole) return true;
    std::error_code cleanup;
    std::filesystem::remove(path, cleanup);
    error = cleanup ? "could not remove incomplete WAV file" : "could not write WAV file";
    return false;
}

}  // namespace ultra::audio
