#pragma once

// CodecFactory - Factory for creating FEC codec instances
//
// Usage:
//   auto codec = CodecFactory::create(CodecType::LDPC, CodeRate::R1_2);

#include "codec_interface.hpp"

namespace ultra {
namespace fec {

// Supported codec types (the never-implemented reserved entries were deleted 2026-12-04, R4)
enum class CodecType {
    LDPC,           // 802.11n LDPC (default, implemented)
};

// Codec factory
class CodecFactory {
public:
    // Create a codec by type
    // Throws std::runtime_error if codec type is not implemented
    static CodecPtr create(CodecType type, CodeRate rate = CodeRate::R1_2);
};

} // namespace fec
} // namespace ultra
