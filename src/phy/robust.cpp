#include "phy/robust.hpp"

#include <algorithm>
#include <array>
#include <cassert>

#include "phy/dpsk.hpp"
#include "phy/fsk16.hpp"
#include "phy/spread.hpp"

namespace ultra::phy {

namespace {

// The decoder's extrinsic information goes back to the demapper scaled by 0.5, frozen at the
// measured optimum. Max-log-MAP overstates its extrinsic information (fec damps it by 0.75
// between its constituents for that reason), and its posterior minus its input removes a bit's
// own reading from the direct term only, not from what that reading fed the other bits over the
// iterations. 16-FSK R1/4, 8 passes, 200 frames at -13.5 dB AWGN: 106, 140, 150, 149 and 133
// decoded at 0.25, 0.375, 0.5, 0.625 and 0.75; ITU Good flat (docs/design/rx.md, Decode). No
// clip: the demapper takes any prior exactly.
constexpr float kExtrinsicScale = 0.5F;

}  // namespace

std::vector<std::uint8_t> airBitsOf(std::span<const std::uint8_t> air, std::size_t air_bits) {
    assert(air.size() * 8 >= air_bits);
    std::vector<std::uint8_t> bits(air_bits);
    for (std::size_t i = 0; i < air_bits; ++i)
        bits[i] = static_cast<std::uint8_t>((air[i / 8] >> (7 - i % 8)) & 1U);
    return bits;
}

SymbolReread::SymbolReread(std::size_t air_bits) {
    prior_.reserve(air_bits);
}

bool SymbolReread::reread(std::span<const float> air_posterior, std::span<float> llrs) {
    assert(symbols_ != nullptr && air_posterior.size() == llrs.size());
    if (symbols_->bits_per_group < 2) return false;
    prior_.resize(llrs.size());
    for (std::size_t a = 0; a < llrs.size(); ++a)
        prior_[a] = kExtrinsicScale * (air_posterior[a] - llrs[a]);
    softBits(*symbols_, prior_, llrs);
    return true;
}

std::span<const RobustModem> robustModems() {
    static const std::array<RobustModem, 4> modems{fsk16Modem(), dpskModem(Modulation::Dbpsk),
                                                   dpskModem(Modulation::Dqpsk), spreadModem()};
    return modems;
}

const RobustModem& robustModem(Modulation modulation) {
    const std::span<const RobustModem> modems = robustModems();
    const auto found = std::ranges::find(modems, modulation, &RobustModem::modulation);
    assert(found != modems.end());
    return *found;
}

}  // namespace ultra::phy
