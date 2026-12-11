#pragma once
// FNV-1a 64: the one hash of a frame's bytes. The TX ledger (phy/frame.tx "hash"), the replay
// fingerprints and scores (ultra_replay replay_frames "payload_hash") and the monitor's frame
// identity all use it, so a transmitted frame and its decode are matched by value.

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace ultra {

inline uint64_t fnv1a64(const uint8_t* data, size_t n) {
    uint64_t h = 0xcbf29ce484222325ULL;
    for (size_t i = 0; i < n; ++i) {
        h ^= data[i];
        h *= 0x100000001b3ULL;
    }
    return h;
}

inline uint64_t fnv1a64(const std::vector<uint8_t>& bytes) {
    return fnv1a64(bytes.data(), bytes.size());
}

// 16 lowercase hex digits.
inline std::string fnv1a64Hex(uint64_t h) {
    char buf[17];
    std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(h));
    return buf;
}

inline std::string fnv1a64Hex(const std::vector<uint8_t>& bytes) {
    return fnv1a64Hex(fnv1a64(bytes));
}

}  // namespace ultra
