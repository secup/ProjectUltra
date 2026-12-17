#include "sweep_common/outcomes.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <system_error>
#include <vector>

namespace ultra::sweep {

namespace {

// Whether the file's first line is the header, ended by its newline. A file is read, closed, then
// opened again to append: one stream never reads and then writes, which C allows only with a
// reposition between them (C11 7.21.5.3; MSVC's runtime drops such writes).
bool holdsHeader(const std::string& path, const char* header) {
    std::ifstream in(path, std::ios::binary);
    std::string first;
    return in && std::getline(in, first) && !in.eof() && first == header;
}

// One reading's column: ",V", empty when it is not a number.
std::string column(const char* format, double value) {
    std::array<char, 32> text{};
    if (std::isfinite(value)) std::snprintf(text.data(), text.size(), format, value);
    return std::string(",") + text.data();
}

// A reading's three columns, ",I,C,H": all empty without a reading, C without a carrier SNR, H
// without a chirp of the frame's own.
std::string readingColumns(const std::optional<FrameReading>& reading) {
    if (!reading) return ",,,";
    return column("%.5f", reading->bit_information) + column("%.4f", reading->carrier_snr_db) +
           column("%.4f", reading->chirp_snr_db);
}

}  // namespace

std::string runId() {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count();
    std::vector<char> text(24, '\0');
    std::snprintf(text.data(), text.size(), "%llx", static_cast<unsigned long long>(ns));
    return text.data();
}

bool openAppend(const std::string& path, const char* header, std::ofstream& file) {
    std::error_code error;
    const bool exists = std::filesystem::exists(path, error);
    const std::uintmax_t size = !error && exists ? std::filesystem::file_size(path, error) : 0;
    if (error || (size > 0 && !holdsHeader(path, header))) return true;
    file.open(path, std::ios::binary | std::ios::app);
    if (file && size == 0) file << header << '\n' << std::flush;
    return !file;
}

OutcomeFile::OutcomeFile(const std::string& path) : run_(runId()) {
    if (!path.empty()) failed_ = openAppend(path, kOutcomesHeader, file_);
}

void OutcomeFile::write(const OutcomePoint& point, std::span<const std::uint8_t> frames,
                        std::uint64_t first_seed,
                        std::span<const std::optional<FrameReading>> readings) {
    if (!file_.is_open() || failed_) return;
    std::vector<char> line(512, '\0');
    for (std::size_t f = 0; f < frames.size(); ++f) {
        const std::string reading =
            readingColumns(f < readings.size() ? readings[f] : std::nullopt);
        const int length = std::snprintf(
            line.data(), line.size(), "%s,%u,%s,%s,%s,%s,%zu,%s,%s,%s,%s,%s,%s,%llu,%d,%d%s\n",
            run_.c_str(), point.rung, point.geometry, point.channel.c_str(),
            point.if_filter.c_str(), point.dial_hz.c_str(), point.pilot_spacing,
            point.advance.c_str(), point.lock_error.c_str(), point.prior, point.noise,
            point.tx.c_str(), point.snr_db.c_str(), static_cast<unsigned long long>(first_seed) + f,
            (frames[f] & kFrameDecoded) != 0 ? 1 : 0, (frames[f] & kFrameResidualRead) != 0 ? 1 : 0,
            reading.c_str());
        if (length < 0 || static_cast<std::size_t>(length) >= line.size()) {
            failed_ = true;  // a line the buffer cannot hold is refused, never cut
            return;
        }
        file_.write(line.data(), length);
    }
    file_.flush();
    failed_ = !file_;
}

void OutcomeFile::close() {
    if (!file_.is_open()) return;
    file_.flush();
    file_.close();
    failed_ = failed_ || file_.fail();
}

}  // namespace ultra::sweep
