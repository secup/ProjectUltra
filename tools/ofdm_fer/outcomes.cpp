#include "ofdm_fer/outcomes.hpp"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <string>
#include <system_error>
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

// Whether the file's first line is the header, ended by its newline. A file is read, closed, then
// opened again to append: one stream never reads and then writes, which C allows only with a
// reposition between them (C11 7.21.5.3; MSVC's runtime drops such writes).
bool holdsHeader(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::string first;
    return in && std::getline(in, first) && !in.eof() && first == kOutcomesHeader;
}

}  // namespace

Outcomes::Outcomes(const std::string& path) : run_(runId()) {
    if (path.empty()) return;
    std::error_code error;
    const bool exists = std::filesystem::exists(path, error);
    const std::uintmax_t size = !error && exists ? std::filesystem::file_size(path, error) : 0;
    if (error || (size > 0 && !holdsHeader(path))) {
        failed_ = true;
        return;
    }
    file_.open(path, std::ios::binary | std::ios::app);
    if (file_ && size == 0) file_ << kOutcomesHeader << '\n' << std::flush;
    failed_ = !file_;
}

Outcomes::~Outcomes() = default;

void Outcomes::write(const OutcomePoint& point, std::span<const std::uint8_t> frames,
                     std::uint64_t first_seed) {
    if (!file_.is_open() || failed_) return;
    std::vector<char> line(512, '\0');
    for (std::size_t f = 0; f < frames.size(); ++f) {
        const int length = std::snprintf(
            line.data(), line.size(), "%s,%u,%s,%s,%s,%s,%zu,%s,%s,%s,%s,%s,%s,%llu,%d,%d\n",
            run_.c_str(), point.rung, point.geometry, point.channel.c_str(),
            point.if_filter.c_str(), point.dial_hz.c_str(), point.pilot_spacing,
            point.advance.c_str(), point.lock_error.c_str(), point.prior, point.noise,
            point.tx.c_str(), point.snr_db.c_str(), static_cast<unsigned long long>(first_seed + f),
            (frames[f] & kFrameDecoded) != 0 ? 1 : 0,
            (frames[f] & kFrameResidualRead) != 0 ? 1 : 0);
        if (length < 0 || static_cast<std::size_t>(length) >= line.size()) {
            failed_ = true;  // a line the buffer cannot hold is refused, never cut
            return;
        }
        file_.write(line.data(), length);
    }
    file_.flush();
    failed_ = !file_;
}

void Outcomes::close() {
    if (!file_.is_open()) return;
    file_.flush();
    file_.close();
    failed_ = failed_ || file_.fail();
}

}  // namespace ultra::ofdmfer
