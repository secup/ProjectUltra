#include "tx/robust_frame.hpp"

#include <cassert>

#include "phy/dpsk.hpp"
#include "phy/fsk16.hpp"
#include "phy/robust.hpp"
#include "sync/chirp.hpp"
#include "tx/peak_control.hpp"

namespace ultra::tx {

namespace {

std::vector<std::uint8_t> unpack(std::span<const std::uint8_t> air, std::size_t air_bits) {
    std::vector<std::uint8_t> bits(air_bits);
    for (std::size_t i = 0; i < air_bits; ++i)
        bits[i] = static_cast<std::uint8_t>((air[i / 8] >> (7 - i % 8)) & 1U);
    return bits;
}

// Peak control for each robust modulation. The band is the modem's specified passband (the
// chirp's): the carriers' or tones' spectral tails inside it are ours, and keeping them lowers
// what clipping has to remove. Each clip ratio clips as hard as keeps the in-band distortion about
// 9 dB or more under the per-carrier SNR the rung works at near its floor, where it costs well
// under a dB. Envelope PAPR plain -> controlled, and the distortion under the signal:
//   16-FSK, clip 1.0: 3.1 -> 0.85 dB, 34 dB. Its tone jumps are not narrowband, so its analytic
//     envelope (the radio's) overshoots its level by up to 29 % at symbol boundaries.
//   DBPSK, clip 1.1 (carrier SNR about 0 dB at its floor): 10.8 -> 3.1 dB, 10 dB.
//   DQPSK, clip 1.3 (about +5 dB): 9.3 -> 3.8 dB, 13.6 dB.
// Measured through the simulated transmitter (ALC + Rapp PA) on the PEP SNR scale, short frame,
// 40 frames: DBPSK at -6 dB, 40 lost with the real samples' peak at PEP, 6 controlled (carrier
// SNR -3.6 -> +0.4 dB); DQPSK at -2 dB, 40 -> 10. 16-FSK pays ~0.4 dB in the simulator, whose PA
// soft-clips the raw spikes for free (at -12 dB 0 lost raw, 2 controlled); a real radio's PA
// turns those spikes into splatter.
constexpr int kPeakControlIterations = 4;

PeakControl peakControlFor(Modulation modulation) {
    double clip_ratio = 1.0;
    if (modulation == Modulation::Dbpsk) clip_ratio = 1.1;
    if (modulation == Modulation::Dqpsk) clip_ratio = 1.3;
    return {.low_hz = sync::kWideChirp.low_hz,
            .high_hz = sync::kWideChirp.high_hz,
            .clip_ratio = clip_ratio,
            .iterations = kPeakControlIterations};
}

}  // namespace

std::vector<float> robustFrame(Modulation modulation, std::span<const std::uint8_t> air,
                               std::size_t air_bits, double peak) {
    const std::vector<std::vector<std::uint8_t>> one{{air.begin(), air.end()}};
    return robustBurst(modulation, one, air_bits, peak);
}

std::vector<float> robustBurst(Modulation modulation,
                               std::span<const std::vector<std::uint8_t>> members,
                               std::size_t air_bits, double peak) {
    assert(air_bits % phy::robustBitsPerSymbol(modulation) == 0 && !members.empty());
    std::vector<float> audio = sync::dualChirp(sync::kWideChirp, peak);
    std::vector<float> payload;
    for (const std::vector<std::uint8_t>& air : members) {
        assert(air.size() * 8 >= air_bits);
        const std::vector<std::uint8_t> bits = unpack(air, air_bits);
        if (modulation == Modulation::Fsk16) {
            phy::fsk16Modulate(bits, 1.0, payload);
        } else {
            phy::dpskModulate(modulation, bits, 1.0, payload);
        }
    }
    const Controlled controlled = controlPeak(payload, peakControlFor(modulation), peak);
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
