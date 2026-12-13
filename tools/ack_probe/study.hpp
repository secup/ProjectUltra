#pragma once

// ack_probe's noise study: what the receiver's candidate blocks on noise alone mean for wire's
// ACK check (docs/design/tools.md, ack_probe).

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "ack_probe/trial.hpp"

namespace ultra::ackprobe {

// CRC-24, polynomial 0x864CFB, initial value 0xB704CE, not reflected, no final XOR (wire's):
// "123456789" gives 0x21CF02.
std::uint32_t crc24(std::span<const std::uint8_t> bytes);

// The CRC seed under which `block` is an ACK: wire's check accepts a block under key k exactly
// when CRC-24(its first 4 bytes) XOR its stored CRC equals k's low 24 bits.
std::uint32_t acceptingSeed(std::span<const std::uint8_t> block);

// The distinct seeds that accept some block, in a check of `bits` bits (the seeds' low bits): a
// window whose blocks have D of them is accepted under exactly D of the 2^bits keys.
std::size_t distinctSeeds(std::span<const std::vector<std::uint8_t>> blocks, int bits);

struct NoiseStudy {
    std::uint64_t windows = 0;
    std::uint64_t with_candidates = 0;  // windows whose decode offered a block
    std::uint64_t candidates = 0;
    std::size_t most = 0;  // the most blocks one window offered
    // Per check width (6, 8, 10, 24 bits): the windows' mean D / 2^bits, a window's false
    // acceptance averaged over the keys (no independence assumed), and its standard error.
    struct Check {
        int bits;
        double per_window;
        double standard_error;
    };
    std::vector<Check> checks;
};

inline constexpr int kCheckBits[] = {6, 8, 10, 24};

// Throws std::runtime_error naming the first window that had other than one event: a window the
// receiver gave no verdict is not a rejected window.
NoiseStudy studyNoise(std::span<const NoiseTrial> windows);

}  // namespace ultra::ackprobe
