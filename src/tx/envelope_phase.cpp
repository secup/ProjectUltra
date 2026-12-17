#include <cassert>
#include <cmath>
#include <complex>

#include "tx/envelope_detail.hpp"

// The join pass's last step (envelope_detail.hpp, docs/design/tx.md "Phase correction"): each peak
// the runs left over the level, removed by a band-limited pulse of the right phase on it.

namespace ultra::tx::detail {

namespace {

// Adds `gain` times the analytic taps centred on `at` to the stretch: the real audio takes the
// pulse's real part, which is in band, and the analytic signal the whole (the analytic signal of
// Re(g h) is g h for in-band h).
void addPulse(std::span<const dsp::Complex> htaps, dsp::Complex gain, std::size_t at,
              std::span<float> audio, std::span<dsp::Complex> analytic) {
    const std::size_t half = (htaps.size() - 1) / 2;
    for (std::size_t j = 0; j < htaps.size(); ++j) {
        const dsp::Complex d = gain * htaps[j];
        audio[at + j - half] += d.real();
        analytic[at + j - half] += d;
    }
}

}  // namespace

PhaseResult correctPhase(const PhaseInput& in, std::span<float> audio,
                         std::span<dsp::Complex> analytic) {
    const std::size_t size = audio.size();
    assert(analytic.size() == size && in.reference.size() == size);
    const std::size_t half = (in.htaps.size() - 1) / 2;
    const dsp::Complex centre = in.htaps[half];
    PeakRead read = localPeakRead(analytic);
    PhaseResult result{.corrections = 0, .peak_over_level = read.peak / in.level, .refused = false};
    for (int k = 0; k < kLimitRuns && result.peak_over_level > 1.0 + kLimitTolerance; ++k) {
        const std::size_t at = read.at;
        // The pulse must stay inside the stretch's correctable part and its reach.
        const bool fixed =
            at < in.fixed_before || at + in.fixed_after >= size || at < half || at + half >= size;
        const dsp::Complex z = analytic[at];
        const double magnitude = std::abs(z);
        // A reference sample is corrected only where it is itself over the level.
        if (fixed || magnitude == 0.0 || (in.reference[at] && magnitude <= in.level)) {
            result.refused = true;
            break;
        }
        // Scale the sample by the read's excess: the pulse is smooth over the peak's few samples
        // (its main lobe ~2 fs / B), so the whole neighbourhood, the intersample peak included,
        // falls by about that factor. Removes just the radial excess: the phase is kept.
        const double target = magnitude * in.level / read.peak;
        const dsp::Complex gain = z * static_cast<float>(target / magnitude - 1.0) / centre;
        addPulse(in.htaps, gain, at, audio, analytic);
        const PeakRead next = localPeakRead(analytic);
        if (next.peak >= read.peak) {  // no progress: undone, and the stretch is refused
            addPulse(in.htaps, -gain, at, audio, analytic);
            result.refused = true;
            break;
        }
        read = next;
        result.peak_over_level = read.peak / in.level;
        ++result.corrections;
    }
    return result;
}

}  // namespace ultra::tx::detail
