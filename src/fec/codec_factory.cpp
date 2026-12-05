#include "codec_factory.hpp"
#include "ldpc_codec.hpp"
#include <stdexcept>

namespace ultra {
namespace fec {

// ============================================================================
// Creation
// ============================================================================

CodecPtr CodecFactory::create(CodecType type, CodeRate rate) {
    switch (type) {
        case CodecType::LDPC:
            return std::make_unique<LDPCCodec>(rate);

        default:
            throw std::runtime_error("Unknown codec type");
    }
}

} // namespace fec
} // namespace ultra
