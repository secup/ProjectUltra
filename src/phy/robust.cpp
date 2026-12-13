#include "phy/robust.hpp"

#include <cassert>

namespace ultra::phy {

std::size_t robustBitsPerSymbol(Modulation modulation) {
    return modulation == Modulation::Fsk16 ? static_cast<std::size_t>(kFsk16BitsPerSymbol)
                                           : dpskBitsPerSymbol(modulation);
}

std::size_t robustAirBits(Modulation modulation, std::size_t min_air_bits) {
    const std::size_t per_symbol = robustBitsPerSymbol(modulation);
    return (min_air_bits + per_symbol - 1) / per_symbol * per_symbol;
}

std::size_t robustSymbols(Modulation modulation, std::size_t air_bits) {
    assert(air_bits % robustBitsPerSymbol(modulation) == 0);
    const std::size_t reference = modulation == Modulation::Fsk16 ? 0 : 1;
    return air_bits / robustBitsPerSymbol(modulation) + reference;
}

void robustModulate(Modulation modulation, std::span<const std::uint8_t> air, std::size_t air_bits,
                    double amplitude, std::vector<float>& audio) {
    assert(air.size() * 8 >= air_bits && air_bits % robustBitsPerSymbol(modulation) == 0);
    std::vector<std::uint8_t> bits(air_bits);
    for (std::size_t i = 0; i < air_bits; ++i)
        bits[i] = static_cast<std::uint8_t>((air[i / 8] >> (7 - i % 8)) & 1U);
    if (modulation == Modulation::Fsk16) {
        fsk16Modulate(bits, amplitude, audio);
    } else {
        dpskModulate(modulation, bits, amplitude, audio);
    }
}

FrameQuality RobustDemodulator::demodulate(const RobustRead& read,
                                           std::span<const dsp::Complex> analytic,
                                           std::span<float> llrs) {
    const SymbolGrid grid{.first = read.first,
                          .stride = read.stride,
                          .count = robustSymbols(read.modulation, llrs.size())};
    if (read.modulation == Modulation::Fsk16) {
        symbols_ = &fsk16_.symbols();
        return fsk16_.demodulate(analytic, grid, read.cfo_hz, llrs);
    }
    DpskDemodulator& dpsk = read.modulation == Modulation::Dbpsk ? dbpsk_ : dqpsk_;
    symbols_ = &dpsk.symbols();
    return dpsk.demodulate(analytic, grid, read.cfo_hz, llrs, read.residual);
}

}  // namespace ultra::phy
