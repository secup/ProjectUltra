#pragma once

// A DPSK frame on the shaped envelope's scale (phy/robust.hpp, ShapedEnvelope): its coded bits
// through AWGN at a cell SINR, the matched read's (a carrier's symbol bin over the noise's), read
// by the receiver's demodulator at the exact CFO and timing, one pass. bit_information is tabulated
// on these reads, and the decode thresholds (robust_awgn_thresholds.hpp) are measured on them.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "channel.hpp"
#include "fec/codec.hpp"
#include "phy/dpsk.hpp"
#include "phy/robust.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"

namespace ultra::phy::test {

// Each carrier's amplitude: low enough that the noise of the lowest SINR read stays inside the
// receiver's full scale.
inline constexpr double kDpskTrialAmplitude = 0.0005;
inline constexpr std::size_t kDpskTrialLead = 4800;

// The noise that puts `cell_sinr` on the matched read: a carrier of amplitude A reads A N / 2 in
// its bin, real white noise of variance s^2 reads N s^2 there.
inline double dpskTrialSigma(double cell_sinr) {
    return kDpskTrialAmplitude *
           std::sqrt(static_cast<double>(kRobustSymbolSamples) / (4.0 * cell_sinr));
}

// The soft bits (positive: 0) the demodulator reads from a frame of `bits` (one per element) at
// `cell_sinr`, the channel's noise drawn from `seed`.
inline std::vector<float> dpskTrial(Modulation modulation, std::span<const std::uint8_t> bits,
                                    double cell_sinr, std::uint64_t seed) {
    std::vector<float> audio(kDpskTrialLead, 0.0F);
    dpskModulate(modulation, bits, kDpskTrialAmplitude, audio);
    audio.resize(audio.size() + kDpskTrialLead, 0.0F);
    const Received received =
        throughChannel(audio, sim::PathConfig{}, dpskTrialSigma(cell_sinr), sim::Random(seed));
    DpskDemodulator demodulator(modulation);
    std::vector<float> llrs(bits.size());
    const auto stride = static_cast<double>(kRobustSymbolSamples);
    demodulator.demodulate(received.analytic,
                           {.first = static_cast<double>(kDpskTrialLead) + received.delay,
                            .stride = stride,
                            .count = bits.size() / dpskBitsPerSymbol(modulation) + 1},
                           0.0, llrs);
    return llrs;
}

// Whether one frame of `codec`'s code decodes in one pass at `cell_sinr`: an information block
// drawn from `seed`, encoded, read as dpskTrial reads it (the channel's noise from `seed` too) and
// decoded once against the block sent.
inline bool dpskFrameDecodes(Modulation modulation, fec::Codec& codec, double cell_sinr,
                             std::uint64_t seed) {
    const fec::CodeSpec& spec = codec.spec();
    sim::Random random = sim::Random(seed).child("information");
    std::vector<std::uint8_t> info(spec.info_bits / 8);
    for (std::uint8_t& byte : info)
        byte = static_cast<std::uint8_t>(random.next() >> 56U);
    std::vector<std::uint8_t> air((spec.air_bits + 7) / 8);
    codec.encode(info, air);
    const std::vector<float> llrs =
        dpskTrial(modulation, airBitsOf(air, spec.air_bits), cell_sinr, seed);
    const fec::InfoCheck sent{.accepts =
                                  [](std::span<const std::uint8_t> decided, const void* context) {
                                      return std::ranges::equal(
                                          decided,
                                          *static_cast<const std::vector<std::uint8_t>*>(context));
                                  },
                              .context = &info};
    std::vector<std::uint8_t> decided(info.size());
    return codec.decode(llrs, sent, decided).stop == fec::DecodeStop::Accepted;
}

}  // namespace ultra::phy::test
