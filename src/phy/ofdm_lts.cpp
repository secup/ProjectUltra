#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

#include "phy/ofdm.hpp"

namespace ultra::phy {

namespace {

// Each carrier's LTS phase in 1/65536 turns, lowest carrier first: the derivation's output
// (tests/phy/lts_search.hpp), frozen because both ends must hold the same cells. Envelope crest
// 0.83 dB wideband, 1.10 dB at 500 Hz.
constexpr std::array<std::uint16_t, 59> kWideLtsTurns = {
    57166, 1426,  4710,  6794,  9644,  11006, 16303, 23671, 33653, 46505, 56460, 1654,
    15352, 29350, 42011, 58776, 11462, 30789, 57946, 12474, 25867, 47843, 4879,  27483,
    60291, 22810, 47450, 9774,  39478, 4065,  38366, 7552,  44118, 18367, 54737, 20818,
    62640, 38957, 15870, 1366,  45727, 17460, 62558, 43225, 25349, 11578, 62005, 47196,
    35354, 24289, 10327, 64769, 56290, 49883, 47410, 43449, 40254, 35860, 24952};
constexpr std::array<std::uint16_t, 21> kNarrowLtsTurns = {
    45519, 52097, 61408, 18580, 20486, 32284, 16896, 612,   41048, 63966, 56962,
    44301, 44029, 6666,  61126, 47105, 55771, 26707, 55411, 11979, 47725};

}  // namespace

std::vector<dsp::Complex> ltsCells(const OfdmGeometry& geometry) {
    assert(geometry.carriers == kWideLtsTurns.size() ||
           geometry.carriers == kNarrowLtsTurns.size());
    const std::span<const std::uint16_t> turns =
        geometry.carriers == kWideLtsTurns.size() ? std::span<const std::uint16_t>(kWideLtsTurns)
                                                  : std::span<const std::uint16_t>(kNarrowLtsTurns);
    std::vector<dsp::Complex> cells;
    cells.reserve(turns.size());
    for (const std::uint16_t turn : turns) {
        const double angle = 2.0 * std::numbers::pi * static_cast<double>(turn) / 65536.0;
        cells.emplace_back(static_cast<float>(std::cos(angle)),
                           static_cast<float>(std::sin(angle)));
    }
    return cells;
}

}  // namespace ultra::phy
