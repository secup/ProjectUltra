#include "ack_probe/study.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace ultra::ackprobe {

std::uint32_t crc24(std::span<const std::uint8_t> bytes) {
    std::uint32_t crc = 0xB704CE;
    for (const std::uint8_t b : bytes) {
        crc ^= std::uint32_t{b} << 16;
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 0x800000U) != 0 ? (crc << 1) ^ 0x864CFBU : crc << 1;
    }
    return crc & 0xFFFFFFU;
}

namespace {

constexpr std::size_t kContentBytes = 4;
constexpr std::size_t kBlockBytes = 7;

}  // namespace

std::uint32_t acceptingSeed(std::span<const std::uint8_t> block) {
    if (block.size() != kBlockBytes) throw std::invalid_argument("an ACK block is 7 bytes");
    const std::uint32_t stored =
        (std::uint32_t{block[4]} << 16) | (std::uint32_t{block[5]} << 8) | std::uint32_t{block[6]};
    return crc24(block.first(kContentBytes)) ^ stored;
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
