#pragma once

// Physical ceilings use the encoded stream. A compressed message can deliver
// more application bits per second than the radio sends in that interval.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "base/units.hpp"
#include "engine/data_geometry.hpp"
#include "parity_call.hpp"
#include "transfer_sweep/accounting.hpp"
#include "transfer_sweep/cells.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::parity {

struct V2Bounds {
    double occupied_hz;
    double shannon_bps;
    std::uint64_t capacity_bytes = 0;
    std::array<double, kMaxRungCode + 1> raw_bps{};
};

// The whole-call sweep's convention. OFDM optimistically counts every carrier.
// A robust frame includes its pilots or differential reference, without its
// burst chirp. The information block includes the DATA header and CRC.
inline double rawRate(Band band, const Rung& rung) {
    const auto bound = sweep::ceilings(band, rung.code, 0.0);
    if (!bound || !bound->raw_bps) throw std::runtime_error("no ceiling for the rung");
    return *bound->raw_bps;
}

// The channel is as wide as the band's OFDM. Its spread waveform is narrower
// on either band (2360 of 2766 Hz, 442.5 of 492 Hz), so the bound covers a
// call on either waveform or both.
inline V2Bounds boundsOf(const sweep::TransferCell& cell, const V2Evidence& sent, Verdict verdict) {
    const auto channel = sweep::ceilingsOf(cell);
    if (!channel || channel->raw_bps || verdict.elapsed <= 0)
        throw std::runtime_error("invalid comparison channel");
    V2Bounds result{channel->occupied_hz, channel->shannon_bps};
    double fastest = 0.0;
    // Count complete members even on a repeat. Capacity is a bound, not a
    // measurement of distinct bytes. An unsent or partial turn earns nothing.
    for (const auto& rung : kRungs) {
        const auto i = rung.code.value;
        const auto n = sent.members.at(i);
        const auto turns = sent.bursts.at(i);
        if (n == 0 && turns == 0) continue;
        if (!carries(cell.band, rung) || n < turns ||
            n > static_cast<std::uint64_t>(turns) * engine::dataWindow(cell.band, rung.code))
            throw std::runtime_error("invalid completed member count");
        const auto bytes = engine::dataBlockBytes(cell.band, rung.code);
        result.capacity_bytes +=
            static_cast<std::uint64_t>(n) * wire::dataCapacityBytes(wire::contentBytes(bytes));
        result.raw_bps.at(i) = rawRate(cell.band, rung);
        fastest = std::max(fastest, result.raw_bps.at(i));
    }
    if (verdict.delivered) {
        const double rate =
            kSampleRateHz * 8.0 * sent.stream_bytes / static_cast<double>(verdict.elapsed);
        if (!sent.stream_bytes || sent.stream_bytes > result.capacity_bytes || rate > fastest ||
            rate > result.shannon_bps)
            throw std::runtime_error("v2 stream exceeds its physical ceiling");
    }
    return result;
}

}  // namespace ultra::parity
