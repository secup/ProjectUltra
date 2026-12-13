#include "ack_probe/study.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "wire/ack_word.hpp"

namespace ultra::ackprobe {

std::uint32_t acceptingSeed(std::span<const std::uint8_t> block) {
    if (block.size() != wire::kAckBlockBytes)
        throw std::invalid_argument("an ACK block is 7 bytes");
    const std::span<const std::uint8_t> crc = block.subspan(wire::kAckContentBytes);
    const std::uint32_t stored =
        (std::uint32_t{crc[0]} << 16) | (std::uint32_t{crc[1]} << 8) | std::uint32_t{crc[2]};
    return wire::crc24(block.first(wire::kAckContentBytes)) ^ stored;
}

std::size_t distinctSeeds(std::span<const std::vector<std::uint8_t>> blocks, int bits) {
    const std::uint32_t mask = bits >= 24 ? 0xFFFFFFU : (1U << bits) - 1U;
    std::vector<std::uint32_t> seeds;
    seeds.reserve(blocks.size());
    for (const std::vector<std::uint8_t>& block : blocks)
        seeds.push_back(acceptingSeed(block) & mask);
    std::ranges::sort(seeds);
    return static_cast<std::size_t>(std::ranges::unique(seeds).begin() - seeds.begin());
}

NoiseStudy studyNoise(std::span<const NoiseTrial> windows) {
    NoiseStudy study;
    for (std::size_t w = 0; w < windows.size(); ++w) {
        if (windows[w].events != 1)
            throw std::runtime_error("window " + std::to_string(w) + ": " +
                                     std::to_string(windows[w].events) + " events, not one");
        ++study.windows;
        study.candidates += windows[w].offered.size();
        study.with_candidates += windows[w].offered.empty() ? 0 : 1;
        study.most = std::max(study.most, windows[w].offered.size());
    }
    for (const int bits : kCheckBits) {
        double sum = 0.0;
        double squares = 0.0;
        for (const NoiseTrial& window : windows) {
            const double rate =
                std::ldexp(static_cast<double>(distinctSeeds(window.offered, bits)), -bits);
            sum += rate;
            squares += rate * rate;
        }
        const double n = static_cast<double>(windows.size());
        const double mean = n > 0.0 ? sum / n : 0.0;
        const double variance =
            n > 1.0 ? std::max(0.0, squares - n * mean * mean) / (n - 1.0) : 0.0;
        study.checks.push_back({.bits = bits,
                                .per_window = mean,
                                .standard_error = n > 0.0 ? std::sqrt(variance / n) : 0.0});
    }
    return study;
}

}  // namespace ultra::ackprobe
