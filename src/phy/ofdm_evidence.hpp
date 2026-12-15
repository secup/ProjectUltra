#pragma once

// The DATA cells of one OFDM member, before combining copies (docs/design/phy.md,
// OFDM DATA evidence). Values travel with the event, never a view of decoder scratch.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

#include "base/rung.hpp"
#include "phy/ofdm.hpp"

namespace ultra::phy {

struct OfdmSoftCells;

struct CarrierEvidence {
    float sinr = 0.0F;        // linear mean over the cells heard, 0 when all erased
    std::uint16_t coded = 0;  // erasures included
    std::uint16_t erased = 0;
};

// OFDM DATA rungs in catalog order. Use the same index for configuration
// powers and for each member's information per coded bit.
inline constexpr auto kOfdmDataRungs = [] {
    constexpr auto kCount = std::ranges::count(kRungs, Waveform::Ofdm, &Rung::waveform);
    std::array<RungCode, static_cast<std::size_t>(kCount)> codes{};
    std::size_t i = 0;
    for (const Rung& rung : kRungs)
        if (rung.waveform == Waveform::Ofdm) codes[i++] = rung.code;
    return codes;
}();

// Every target rung's information unavailable.
constexpr std::array<double, kOfdmDataRungs.size()> unavailableInformation() {
    std::array<double, kOfdmDataRungs.size()> values{};
    values.fill(std::numeric_limits<double>::quiet_NaN());
    return values;
}

struct MemberInformation {
    // NaN is unavailable. An all-erased member has ten measured zeros.
    std::array<double, kOfdmDataRungs.size()> per_bit = unavailableInformation();
    std::uint32_t censored_cells = 0;
};

struct OfdmDataEvidence {
    std::array<CarrierEvidence, kWideOfdm.carriers> bins{};  // in geometry order
    std::uint32_t carriers = 0;  // 0: unavailable, even an all-erased reading has a full count
    float hard_evm_db = std::numeric_limits<float>::quiet_NaN();  // reference over error power
    MemberInformation information{};
};

// The tables are ofdmTables' for a DATA member. Invalid dimensions or nonfinite
// statistics give no reading. An EVM without reference energy is NaN, a perfect
// match +inf. Hard decisions have the same definition on CRC passes and failures.
OfdmDataEvidence ofdmDataEvidence(const OfdmTables& tables, const OfdmSoftCells& soft);

// Offline calibration only. Use the accepted block re-encoded in packed air order
// to measure decision bias on the same cells. No reference is needed in service.
double ofdmReferenceEvmDb(const OfdmTables& tables, const OfdmSoftCells& soft,
                          std::span<const std::uint8_t> air);

}  // namespace ultra::phy
