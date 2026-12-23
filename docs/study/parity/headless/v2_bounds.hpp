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
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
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

// Use the whole-call sweep's optimistic all-carrier convention for OFDM.
// A robust frame includes its pilots or differential reference, without its
// burst chirp. The information block includes the DATA header and CRC.
inline double rawRate(const Rung& rung) {
    if (!isOfdm(rung)) {
        const auto samples = rx::frameSamples(Band::Wide, rx::robustDataShape(rung));
        return kSampleRateHz * rx::kDataInfoBits / static_cast<double>(samples);
    }
    const auto bound = sweep::ceilings(phy::kWideOfdm, rung.code, 0.0);
    if (!bound || !bound->raw_bps) throw std::runtime_error("missing OFDM ceiling");
    return *bound->raw_bps;
}

inline V2Bounds boundsOf(const sweep::TransferCell& cell, const V2Evidence& sent, Verdict verdict) {
    const auto wide = sweep::ceilingsOf(cell);
    if (!wide || wide->raw_bps || verdict.elapsed <= 0)
        throw std::runtime_error("invalid wideband comparison");
    V2Bounds result{wide->occupied_hz, wide->shannon_bps};
    double fastest = 0.0;
    // Count complete members even on a repeat. Capacity is a bound, not a
    // measurement of distinct bytes. An unsent or partial turn earns nothing.
    for (const auto& rung : kRungs) {
        const auto i = rung.code.value;
        const auto n = sent.members.at(i);
        const auto turns = sent.bursts.at(i);
        if (n < turns ||
            n > static_cast<std::uint64_t>(turns) * engine::dataWindow(Band::Wide, rung.code))
            throw std::runtime_error("invalid completed member count");
        if (n == 0) continue;
        const auto bytes = engine::dataBlockBytes(Band::Wide, rung.code);
        result.capacity_bytes +=
            static_cast<std::uint64_t>(n) * wire::dataCapacityBytes(wire::contentBytes(bytes));
        result.raw_bps.at(i) = rawRate(rung);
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
