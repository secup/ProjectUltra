#pragma once

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <span>
#include <stdexcept>
#include <string_view>
#include <vector>

#include "v1_adapter.hpp"
#include "verdict.hpp"

namespace ultra::parity {

inline constexpr char kV1Filename[] = "sample.bin";

inline End v1End(const V1Report& station, bool sender) {
    const bool received = station.receipts != 0 || station.received >= 0;
    const bool confirmed = station.confirmations != 0 || station.confirmed >= 0;
    if (sender ? received : confirmed) throw std::runtime_error("unexpected v1 transfer direction");
    return {.connected = station.connected,
            .disconnected = station.disconnected,
            .success = sender ? station.confirmed : station.received,
            .failed = station.failed,
            .successes = sender ? station.confirmations : station.receipts};
}

struct V1Receipt {
    std::string_view value;  // exact message bytes or the path the receiver reports
    bool file;
};

// Only the receiver's own saved file in its fresh directory can prove delivery.
inline bool v1Matches(V1Receipt item, bool file, std::span<const std::uint8_t> expected,
                      const std::filesystem::path& folder) {
    namespace fs = std::filesystem;
    if (item.file != file) throw std::runtime_error("wrong v1 item kind");
    if (!file)
        return item.value.size() == expected.size() &&
               std::equal(expected.begin(), expected.end(),
                          reinterpret_cast<const std::uint8_t*>(item.value.data()));
    const fs::path path(item.value);
    if (path.filename() != kV1Filename || !fs::is_regular_file(fs::symlink_status(path)) ||
        fs::canonical(path).parent_path() != fs::canonical(folder) ||
        fs::hard_link_count(path) != 1 || fs::file_size(path) != expected.size())
        return false;
    std::vector<std::uint8_t> received(expected.size());
    std::ifstream in(path, std::ios::binary);
    in.read(reinterpret_cast<char*>(received.data()),
            static_cast<std::streamsize>(received.size()));
    return in && std::ranges::equal(received, expected);
}

}  // namespace ultra::parity
