#include "sync/lts_window_scan.hpp"

#include <algorithm>
#include <cstddef>

#include "phy/ofdm.hpp"

namespace ultra::sync {

LtsWindowScan::LtsWindowScan(const LtsSearch& search, SampleTime from, SampleTime to)
    : search_(&search), from_(from), to_(to), peaks_through_(from - 1) {}

void LtsWindowScan::advance(std::span<const dsp::Complex> stream, SampleTime offset, double cfo_hz,
                            std::vector<LtsCandidate>& found) {
    if (complete()) return;
    const SampleTime begin = std::max(offset, keepFrom());
    const SampleTime end = offset + static_cast<SampleTime>(stream.size());
    if (begin >= end) return;
    const LtsFind find = search_->find(stream.subspan(static_cast<std::size_t>(begin - offset)),
                                       begin, cfo_hz, from_, to_);
    for (const LtsCandidate& candidate : find.candidates)
        if (candidate.peak > peaks_through_ && candidate.peak < peak_end_)
            found.push_back(candidate);
    peaks_through_ = std::max(peaks_through_, find.peaks_through);
}

void LtsWindowScan::endBefore(SampleTime at) {
    to_ = std::min(to_, at - 1);
    peak_end_ = std::min(peak_end_, at);
}

bool LtsWindowScan::complete() const {
    return finished_ || to_ < from_ ||
           peaks_through_ >=
               std::min(to_ + static_cast<SampleTime>(phy::kDesignDelaySamples), peak_end_ - 1);
}

SampleTime LtsWindowScan::keepFrom() const {
    return std::max(from_, peaks_through_ + 1) -
           2 * static_cast<SampleTime>(search_->pairSamples());
}

}  // namespace ultra::sync
