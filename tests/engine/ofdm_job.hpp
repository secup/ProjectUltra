#pragma once

// A wideband OFDM data job for the engine's burst tests: the pump's (test_burst_pump.cpp) and the
// real-time stream's machine check (test_station_stream_threads.cpp).

#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/tx_job.hpp"

namespace ultra::engine {

inline std::vector<std::uint8_t> bytesOf(std::size_t n, std::uint64_t& state) {
    std::vector<std::uint8_t> out(n);
    for (std::uint8_t& b : out) {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        b = static_cast<std::uint8_t>(state >> 56);
    }
    return out;
}

// A wideband OFDM data job of `members` frames at `rung`, with a descriptor.
inline tx::TxJob ofdmJob(RungCode rung, std::size_t members, std::uint64_t seed) {
    const std::size_t air_bits = rx::ofdmDataCode(*rungOfCode(rung)).air_bits;
    tx::TxJob job;
    job.shape = tx::TxShape::OfdmBurst;
    job.geometry = &phy::kWideOfdm;
    job.rung = rung;
    std::uint64_t state = seed;
    job.descriptor_air = bytesOf(tx::kDescriptorAirBits / 8, state);
    const Modulation modulation = rungOfCode(rung)->modulation;
    for (std::size_t k = 0; k < members; ++k)
        job.frames.push_back(
            {.modulation = modulation, .air = bytesOf(air_bits / 8, state), .air_bits = air_bits});
    return job;
}

}  // namespace ultra::engine
