#include "tx/robust_frame.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

#include "phy/dpsk.hpp"
#include "phy/fsk16.hpp"
#include "sync/chirp.hpp"

namespace ultra::tx {

namespace {

std::vector<std::uint8_t> unpack(std::span<const std::uint8_t> air, std::size_t air_bits) {
    std::vector<std::uint8_t> bits(air_bits);
    for (std::size_t i = 0; i < air_bits; ++i)
        bits[i] = static_cast<std::uint8_t>((air[i / 8] >> (7 - i % 8)) & 1U);
    return bits;
}

// Scales `samples` so the largest magnitude among them equals `peak`.
void scaleToPeak(std::span<float> samples, double peak) {
    float largest = 0.0F;
    for (const float s : samples)
        largest = std::max(largest, std::fabs(s));
    if (largest == 0.0F) return;
    const auto gain = static_cast<float>(peak / static_cast<double>(largest));
    for (float& s : samples)
        s *= gain;
}

}  // namespace

std::size_t robustBitsPerSymbol(Modulation modulation) {
    return modulation == Modulation::Fsk16 ? static_cast<std::size_t>(phy::kFsk16BitsPerSymbol)
                                           : phy::dpskBitsPerSymbol(modulation);
}

std::size_t robustAirBits(Modulation modulation, std::size_t min_air_bits) {
    const std::size_t per_symbol = robustBitsPerSymbol(modulation);
    return (min_air_bits + per_symbol - 1) / per_symbol * per_symbol;
}

std::vector<float> robustFrame(Modulation modulation, std::span<const std::uint8_t> air,
                               std::size_t air_bits, double peak) {
    assert(air_bits % robustBitsPerSymbol(modulation) == 0 && air.size() * 8 >= air_bits);
    std::vector<float> audio = sync::dualChirp(sync::kWideChirp, peak);
    const std::size_t chirp = audio.size();
    const std::vector<std::uint8_t> bits = unpack(air, air_bits);
    if (modulation == Modulation::Fsk16) {
        phy::fsk16Modulate(bits, peak, audio);
    } else {
        phy::dpskModulate(modulation, bits, 1.0, audio);
        scaleToPeak(std::span<float>(audio).subspan(chirp), peak);
    }
    return audio;
}

}  // namespace ultra::tx
