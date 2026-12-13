#include "ofdm_fer/outcomes.hpp"

#include <chrono>
#include <cstring>
#include <string>
#include <vector>

#include "ofdm_fer/measure.hpp"

namespace ultra::ofdmfer {

namespace {

// A run's id: the start time in nanoseconds, in hex; enough to tell two runs' lines apart.
std::string runId() {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count();
    std::vector<char> text(24, '\0');
    std::snprintf(text.data(), text.size(), "%llx", static_cast<unsigned long long>(ns));
    return text.data();
}

// Whether the file's first line is the header (the file opened to read and append).
bool holdsHeader(std::FILE* file) {
    if (std::fseek(file, 0, SEEK_SET) != 0) return false;
    const std::size_t length = std::strlen(kOutcomesHeader);
    std::vector<char> line(length + 2, '\0');
    if (std::fgets(line.data(), static_cast<int>(line.size()), file) == nullptr) return false;
    return std::strncmp(line.data(), kOutcomesHeader, length) == 0 && line[length] == '\n';
}

}  // namespace

Outcomes::Outcomes(const std::string& path) : run_(runId()) {
    if (path.empty()) return;
    file_ = std::fopen(path.c_str(), "a+");
    if (file_ == nullptr) {
        failed_ = true;
        return;
    }
    // The size, not ftell after opening: where an appending stream starts is the platform's.
    if (std::fseek(file_, 0, SEEK_END) != 0) {
        failed_ = true;
        return;
    }
    const long size = std::ftell(file_);
    if (size < 0)
        failed_ = true;
    else if (size == 0)
        failed_ = std::fprintf(file_, "%s\n", kOutcomesHeader) < 0 || std::fflush(file_) != 0;
    else
        failed_ = !holdsHeader(file_);
}

Outcomes::~Outcomes() {
    if (file_ != nullptr) std::fclose(file_);
}

void Outcomes::write(const OutcomePoint& point, std::span<const std::uint8_t> frames,
                     std::uint64_t first_seed) {
    if (file_ == nullptr || failed_) return;
    for (std::size_t f = 0; f < frames.size() && !failed_; ++f)
        failed_ =
            std::fprintf(file_, "%s,%u,%s,%s,%s,%s,%zu,%s,%s,%s,%llu,%d,%d\n", run_.c_str(),
                         point.rung, point.geometry, point.channel.c_str(), point.if_filter.c_str(),
                         point.dial_hz.c_str(), point.pilot_spacing, point.prior, point.noise,
                         point.snr_db.c_str(), static_cast<unsigned long long>(first_seed + f),
                         (frames[f] & kFrameDecoded) != 0 ? 1 : 0,
                         (frames[f] & kFrameResidualRead) != 0 ? 1 : 0) < 0;
    failed_ = failed_ || std::fflush(file_) != 0;
}

void Outcomes::close() {
    if (file_ == nullptr) return;
    failed_ = (std::fflush(file_) != 0) || failed_;
    failed_ = (std::fclose(file_) != 0) || failed_;
    file_ = nullptr;
}

}  // namespace ultra::ofdmfer
