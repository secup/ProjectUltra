#include "tx/robust_frame.hpp"

#include <cassert>

#include "phy/robust.hpp"
#include "sync/chirp.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_clip.hpp"

namespace ultra::tx {

// Peak control for each robust modulation. The band is the modem's specified passband (the
// chirp's): the carriers' or tones' spectral tails inside it are ours, and keeping them lowers
// what clipping has to remove. The clip ratio is the modem's (robust_clip.hpp, the clip rule on
// its descriptor; 1 for 16-FSK's constant envelope). Envelope PAPR plain -> controlled, and the
// distortion under the signal:
//   16-FSK, clip 1.0: 3.1 -> 0.85 dB, 34 dB. Its tone jumps are not narrowband, so its analytic
//     envelope (the radio's) overshoots its level by up to 29 % at symbol boundaries.
//   DBPSK, clip 1.1: 10.8 -> 3.1 dB, 10 dB.
//   DQPSK, clip 1.2: 9.8 -> 3.5 dB, 11.9 dB (mean of 64 frames; at its former 1.3, 3.8 dB and
//     13.5 dB).
// 16-FSK pays ~0.4 dB in the simulator, whose PA soft-clips the raw spikes for free (at -12 dB 0
// lost raw, 2 controlled); a real radio's PA turns those spikes into splatter.
namespace {
constexpr int kPeakControlIterations = 4;
}  // namespace

PeakControl robustPeakControl(Modulation modulation) {
    return {.low_hz = sync::kWideChirp.low_hz,
            .high_hz = sync::kWideChirp.high_hz,
            .clip_ratio = robustClip(modulation),
            .iterations = kPeakControlIterations};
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
