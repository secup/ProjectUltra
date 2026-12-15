#include "ofdm_fer/outcomes.hpp"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <optional>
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
bool holdsHeader(const std::string& path, const char* header) {
    std::ifstream in(path, std::ios::binary);
    std::string first;
    return in && std::getline(in, first) && !in.eof() && first == header;
}

// `path` opened to append, the header written to an empty file: whether that failed (a file
// holding another header is refused, never mixed).
bool openAppend(const std::string& path, const char* header, std::ofstream& file) {
    std::error_code error;
    const bool exists = std::filesystem::exists(path, error);
    const std::uintmax_t size = !error && exists ? std::filesystem::file_size(path, error) : 0;
    if (error || (size > 0 && !holdsHeader(path, header))) return true;
    file.open(path, std::ios::binary | std::ios::app);
    if (file && size == 0) file << header << '\n' << std::flush;
    return !file;
}

// One reliability line into `line`: its length, or a negative number when it does not fit.
int reliabilityLine(std::vector<char>& line, const std::string& head,
                    const std::optional<FrameReliability>& frame, std::size_t bin) {
    const char* stop = frame ? frame->stop : "NoRead";
    const int first = frame && frame->first_decoded ? 1 : 0;
    const int attempted = frame && frame->attempted ? 1 : 0;
    if (!frame || frame->bins.empty() || bin == kReliabilityEdges.size())
        return std::snprintf(line.data(), line.size(), "%s,%d,%s,%d,,0,0,0,0\n", head.c_str(),
                             first, stop, attempted);
    const double* sums = &frame->bins[kReliabilitySums * bin];
    return std::snprintf(line.data(), line.size(), "%s,%d,%s,%d,%g,%.0f,%.1f,%.9g,%.9g\n",
                         head.c_str(), first, stop, attempted, kReliabilityEdges[bin], sums[0],
                         sums[1], sums[2], sums[3]);
}

}  // namespace

Outcomes::Outcomes(const std::string& path, const std::string& reliability_path) : run_(runId()) {
    if (!path.empty()) failed_ = openAppend(path, kOutcomesHeader, file_);
    if (!failed_ && !reliability_path.empty())
        failed_ = openAppend(reliability_path, kReliabilityHeader, reliability_);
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

void Outcomes::writeReliability(const OutcomePoint& point,
                                std::span<const std::optional<FrameReliability>> reliability,
                                std::size_t frames, std::uint64_t first_seed) {
    if (!reliability_.is_open() || failed_) return;
    std::vector<char> line(640, '\0');
    for (std::size_t f = 0; f < frames; ++f) {
        const std::string head = run_ + "," + std::to_string(point.rung) + "," + point.geometry +
                                 "," + point.channel + "," + point.if_filter + "," + point.dial_hz +
                                 "," + std::to_string(point.pilot_spacing) + "," + point.advance +
                                 "," + point.lock_error + "," + point.prior + "," + point.noise +
                                 "," + point.tx + "," + point.snr_db + "," +
                                 std::to_string(first_seed + f);
        const std::optional<FrameReliability> none;
        const std::optional<FrameReliability>& frame =
            f < reliability.size() ? reliability[f] : none;
        bool wrote = false;
        for (std::size_t b = 0; frame && !frame->bins.empty() && b < kReliabilityEdges.size();
             ++b) {
            if (frame->bins[kReliabilitySums * b] == 0.0) continue;
            const int length = reliabilityLine(line, head, frame, b);
            if (length < 0 || static_cast<std::size_t>(length) >= line.size()) {
                failed_ = true;
                return;
            }
            reliability_.write(line.data(), length);
            wrote = true;
        }
        if (wrote) continue;
        const int length = reliabilityLine(line, head, frame, kReliabilityEdges.size());
        if (length < 0 || static_cast<std::size_t>(length) >= line.size()) {
            failed_ = true;
            return;
        }
        reliability_.write(line.data(), length);
    }
    reliability_.flush();
    failed_ = !reliability_;
}

void Outcomes::close() {
    for (std::ofstream* file : {&file_, &reliability_}) {
        if (!file->is_open()) continue;
        file->flush();
        file->close();
        failed_ = failed_ || file->fail();
    }
}

}  // namespace ultra::ofdmfer
