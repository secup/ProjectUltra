#pragma once

#include <cctype>
#include <cstddef>
#include <optional>
#include <string_view>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "link/file_stream.hpp"
#include "link/item_header.hpp"
#include "link/item_metadata.hpp"

namespace ultra::parity {

inline SampleTime timeoutSamples(double seconds) {
    return samplesFromSeconds(seconds);
}

// A band as the plan and every record spell it.
constexpr std::string_view bandName(Band band) {
    return band == Band::Narrow ? "narrow" : "wide";
}

constexpr std::optional<Band> bandOf(std::string_view name) {
    for (const Band band : kBands)
        if (bandName(band) == name) return band;
    return std::nullopt;
}

inline constexpr std::size_t kMessageLimit = 256;

inline bool payloadFits(bool file, std::size_t bytes) {
    if (!file) return bytes > 0 && bytes <= kMessageLimit;
    // Admit the same uncompressed file on both arms. A stream too full for the
    // short caller's prefix takes the production full Connect instead.
    constexpr std::size_t kV1MaxBytes = (1U << 24) - 1;
    if (!bytes || bytes > kV1MaxBytes) return false;
    const auto metadata = link::encodeMetadata({link::ContentType::File, "sample.bin"});
    return metadata && bytes <= link::kMaxFileBytes - link::kFileHeaderBytes - metadata->size();
}

// The baseline honors environment overrides for timing, rates and acquisition.
// Refuse them before either arm creates output. Never log environment values.
inline bool cleanEnvironment(const char* const* environment) {
    if (!environment) return false;
    constexpr std::string_view kPrefix = "ULTRA_";
    for (; *environment; ++environment) {
        const std::string_view name(*environment);
        if (name.size() < kPrefix.size()) continue;
        std::size_t i = 0;
        while (i < kPrefix.size() &&
               std::toupper(static_cast<unsigned char>(name[i])) == kPrefix[i])
            ++i;
        if (i == kPrefix.size()) return false;
    }
    return true;
}

}  // namespace ultra::parity
