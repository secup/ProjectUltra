#pragma once

#include <cstddef>

#include "link/file_stream.hpp"
#include "transfer_sweep/accounting.hpp"

namespace ultra::sweep {

// Synthetic traces with a known uncompressed body.
constexpr StreamLayout rawStream(std::size_t file_bytes) {
    return {link::kFileHeaderBytes + file_bytes, link::kFileHeaderBytes};
}

}  // namespace ultra::sweep
