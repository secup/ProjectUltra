#include "tx/robust_frame.hpp"

#include <cassert>

#include "phy/robust.hpp"
#include "sync/chirp.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_clip.hpp"

namespace ultra::tx {

// Use the chirp's band for robust frames and tone ACKs. A constant envelope has peak
// equal to its RMS. The band filter can regrow peaks at tone boundaries.
PeakControl constantEnvelopeControl(Band band) {
    constexpr int kPeakControlIterations = 4;
    const sync::ChirpGeometry& chirp = sync::chirpOf(band);
    return {.low_hz = chirp.low_hz,
            .high_hz = chirp.high_hz,
            .clip_ratio = 1.0,
            .iterations = kPeakControlIterations};
}

PeakControl robustPeakControl(Band band, Modulation modulation) {
    PeakControl control = constantEnvelopeControl(band);
    control.clip_ratio = robustClip(band, modulation);
    return control;
}

std::vector<float> robustFrame(Band band, Modulation modulation, std::span<const std::uint8_t> air,
                               std::size_t air_bits, double peak) {
    const std::vector<std::vector<std::uint8_t>> one{{air.begin(), air.end()}};
    return robustBurst(modulation, one, air_bits, peak, {band});
}

std::vector<float> robustBurst(Modulation modulation,
                               std::span<const std::vector<std::uint8_t>> members,
                               std::size_t air_bits, double peak, RobustAnchor anchor) {
    const phy::RobustModem& modem = phy::robustModem(anchor.band, modulation);
    assert(modem.air_bits(air_bits) == air_bits && !members.empty());
    const sync::ChirpGeometry& chirp = sync::chirpOf(anchor.band, anchor.length);
    std::vector<float> audio = sync::dualChirp(chirp, peak, anchor.order);
    std::vector<float> payload;
    for (const std::vector<std::uint8_t>& air : members)
        modem.modulate(air, air_bits, 1.0, payload);
    const Controlled controlled =
        controlPeak(payload, robustPeakControl(anchor.band, modulation), peak);
    // The lead-in lies on the chirp's closing gap, so the first symbol starts where it did.
    assert(controlled.lead <=
           static_cast<std::size_t>(sync::sweepSpacingSamples(chirp) - sync::sweepSamples(chirp)));
    const std::size_t start = audio.size() - controlled.lead;
    audio.resize(start + controlled.samples.size(), 0.0F);
    for (std::size_t n = 0; n < controlled.samples.size(); ++n)
        audio[start + n] += controlled.samples[n];
    return audio;
}

}  // namespace ultra::tx
