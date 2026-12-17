#pragma once

// FNV-1a, 64 bits: the modem's one non-cryptographic hash, for the digests two builds compare and
// the seeds and keys derived from names. It takes bytes; a 32-bit word goes in low byte first.

#include <cstdint>

namespace ultra {

class Fnv1a {
   public:
    constexpr void add(std::uint8_t byte) { hash_ = (hash_ ^ byte) * kPrime; }
    constexpr void addWord(std::uint32_t word) {
        for (unsigned shift = 0; shift < 32; shift += 8)
            add(static_cast<std::uint8_t>(word >> shift));
    }
    constexpr std::uint64_t value() const { return hash_; }

   private:
    static constexpr std::uint64_t kOffset = 0xCBF29CE484222325ULL;
    static constexpr std::uint64_t kPrime = 0x100000001B3ULL;
    std::uint64_t hash_ = kOffset;
};

}  // namespace ultra
