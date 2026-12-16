#include <algorithm>
#include <cstddef>
#include <vector>

#include "tx/envelope_detail.hpp"

// The join pass's local reads (envelope_detail.hpp): a stretch or a gap of the burst read on its
// own, as a stream can.

namespace ultra::tx::detail {

// The join pass reads each stretch's analytic signal on its own: the stretch and kJoinReadGuard
// samples of the burst on each side (docs/design/tx.md, Phase correction to test: 24,576 fits
// inside each neighbouring wideband member). The analytic transform's kernel falls as 1/(pi d), so
// audio farther than the guard moves the read by at most its prefix sums' range over pi times the
// guard (tx.md, What a local read can certify); a stream can read no farther.
constexpr std::size_t kJoinReadGuard = 24576;

// The analytic signal of audio[start, start + length), read on that span and the guard either side.
// The transform is circular: a side short of its guard (the burst's own start or end) is padded
// with zeros to it, so the read's far end never wraps within a guard of the span (a burst's own
// ends are quiet, a span's neighbourhood inside it is not).
std::vector<dsp::Complex> localAnalytic(std::span<const float> audio, std::size_t start,
                                        std::size_t length) {
    const std::size_t first = start - std::min(start, kJoinReadGuard);
    const std::size_t last = std::min(audio.size(), start + length + kJoinReadGuard);
    const std::size_t pad_before = kJoinReadGuard - (start - first);
    std::vector<float> read(pad_before + (last - first) + kJoinReadGuard - (last - start - length),
                            0.0F);
    std::copy(audio.begin() + static_cast<std::ptrdiff_t>(first),
              audio.begin() + static_cast<std::ptrdiff_t>(last),
              read.begin() + static_cast<std::ptrdiff_t>(pad_before));
    const std::vector<dsp::Complex> z = analyticAtRate(read);
    return {z.begin() + static_cast<std::ptrdiff_t>(kJoinReadGuard),
            z.begin() + static_cast<std::ptrdiff_t>(kJoinReadGuard + length)};
}

// The PEP of the samples outside every stretch (the members' own), each gap read locally. The read
// takes the interpolation's reach of real samples past each end of the gap, outside its peak: the
// intersample values at an edge need the samples beyond it, which a slice cut there lacks.
double gapsPeak(std::span<const float> audio, const std::vector<bool>& inside) {
    constexpr auto kMargin = static_cast<std::size_t>(kInterpolationHalf);
    double peak = 0.0;
    std::size_t n = 0;
    while (n < audio.size()) {
        if (inside[n]) {
            ++n;
            continue;
        }
        std::size_t end = n;
        while (end < audio.size() && !inside[end])
            ++end;
        const std::size_t first = n - std::min(n, kMargin);
        const std::size_t last = std::min(audio.size(), end + kMargin);
        std::vector<bool> skip(last - first, true);
        std::fill(skip.begin() + static_cast<std::ptrdiff_t>(n - first),
                  skip.begin() + static_cast<std::ptrdiff_t>(end - first), false);
        peak = std::max(peak, localPeakOf(localAnalytic(audio, first, last - first), skip));
        n = end;
    }
    return peak;
}

}  // namespace ultra::tx::detail
