#include "ofdm_fer/outcomes.hpp"

#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "ofdm_fer/measure.hpp"

namespace ultra::ofdmfer {

namespace {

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

Outcomes::Outcomes(const std::string& path, const std::string& reliability_path) : outcomes_(path) {
    if (outcomes_.ok() && !reliability_path.empty())
        failed_ = sweep::openAppend(reliability_path, kReliabilityHeader, reliability_);
}

Outcomes::~Outcomes() = default;

void Outcomes::write(const OutcomePoint& point, std::span<const std::uint8_t> frames,
                     std::uint64_t first_seed,
                     std::span<const std::optional<sweep::FrameReading>> readings) {
    outcomes_.write(point, frames, first_seed, readings);
}

void Outcomes::writeReliability(const OutcomePoint& point,
                                std::span<const std::optional<FrameReliability>> reliability,
                                std::size_t frames, std::uint64_t first_seed) {
    if (!reliability_.is_open() || failed_) return;
    std::vector<char> line(640, '\0');
    for (std::size_t f = 0; f < frames; ++f) {
        const std::string head = outcomes_.run() + "," + std::to_string(point.rung) + "," +
                                 point.geometry + "," + point.channel + "," + point.if_filter +
                                 "," + point.dial_hz + "," + std::to_string(point.pilot_spacing) +
                                 "," + point.advance + "," + point.lock_error + "," + point.prior +
                                 "," + point.noise + "," + point.tx + "," + point.snr_db + "," +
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
    outcomes_.close();
    if (!reliability_.is_open()) return;
    reliability_.flush();
    reliability_.close();
    failed_ = failed_ || reliability_.fail();
}

}  // namespace ultra::ofdmfer
