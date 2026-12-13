#include "phy/ack_tone.hpp"

#include <cassert>

#include "phy/fsk16.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

namespace {

constexpr int kCostasPrime = 17;
constexpr int kCostasRoot = 3;
constexpr auto kBitsPerSymbol = static_cast<std::size_t>(kFsk16BitsPerSymbol);

}  // namespace

std::array<int, kAckSyncSymbols> ackSyncTones() {
    std::array<int, kAckSyncSymbols> tones{};
    int power = 1;
    for (int& tone : tones) {
        power = power * kCostasRoot % kCostasPrime;
        tone = power - 1;
    }
    return tones;
}

std::size_t ackSamples(std::size_t air_bits) {
    assert(air_bits % kBitsPerSymbol == 0);
    return (kAckSyncSymbols + air_bits / kBitsPerSymbol) * kRobustSymbolSamples;
}

void ackModulate(std::span<const std::uint8_t> bits, double amplitude, std::vector<float>& audio) {
    for (const int tone : ackSyncTones())
        fsk16AppendTone(tone, amplitude, audio);
    fsk16Modulate(bits, amplitude, audio);
}

}  // namespace ultra::phy
