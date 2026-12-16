#include "tx/robust_frame.hpp"

#include <cassert>

#include "phy/robust.hpp"
#include "sync/chirp.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_clip.hpp"

namespace ultra::tx {

// Use the chirp's band for robust frames and tone ACKs. A constant envelope has peak
// equal to its RMS. The band filter can regrow peaks at tone boundaries.
PeakControl constantEnvelopeControl() {
    constexpr int kPeakControlIterations = 4;
    return {.low_hz = sync::kWideChirp.low_hz,
            .high_hz = sync::kWideChirp.high_hz,
            .clip_ratio = 1.0,
            .iterations = kPeakControlIterations};
}

PeakControl robustPeakControl(Modulation modulation) {
    PeakControl control = constantEnvelopeControl();
    control.clip_ratio = robustClip(modulation);
    return control;
}

std::vector<float> robustFrame(Modulation modulation, std::span<const std::uint8_t> air,
                               std::size_t air_bits, double peak) {
    const std::vector<std::vector<std::uint8_t>> one{{air.begin(), air.end()}};
    return robustBurst(modulation, one, air_bits, peak);
}

std::vector<float> robustBurst(Modulation modulation,
                               std::span<const std::vector<std::uint8_t>> members,
                               std::size_t air_bits, double peak, sync::ChirpOrder order) {
    assert(air_bits % phy::robustBitsPerSymbol(modulation) == 0 && !members.empty());
    std::vector<float> audio = sync::dualChirp(sync::kWideChirp, peak, order);
    std::vector<float> payload;
    for (const std::vector<std::uint8_t>& air : members)
        phy::robustModulate(modulation, air, air_bits, 1.0, payload);
    const Controlled controlled = controlPeak(payload, robustPeakControl(modulation), peak);
    // The lead-in lies on the chirp's closing gap, so the first symbol starts where it did.
    assert(controlled.lead <= static_cast<std::size_t>(sync::sweepSpacingSamples(sync::kWideChirp) -
                                                       sync::sweepSamples(sync::kWideChirp)));
    const std::size_t start = audio.size() - controlled.lead;
    audio.resize(start + controlled.samples.size(), 0.0F);
    for (std::size_t n = 0; n < controlled.samples.size(); ++n)
        audio[start + n] += controlled.samples[n];
    return audio;
}

}  // namespace ultra::tx
