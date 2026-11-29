// StreamingDecoder - file-local helpers shared by the streaming_*_decode.cpp translation units.
// Private to src/gui/modem; moved verbatim from streaming_ofdm_decode.cpp (stateless, made inline).
#pragma once

#include "streaming_decoder.hpp"
#include "protocol/frame_v2.hpp"

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;  // same alias as the including .cpp files

inline bool decodedFrameHasMoreFrag(const DecodeResult& result) {
    if (result.frame_data.size() >= 4) {
        return (result.frame_data[3] & v2::Flags::MORE_FRAG) != 0;
    }
    if (result.has_partial_codewords) {
        return (result.partial_codewords.flags & v2::Flags::MORE_FRAG) != 0;
    }
    return false;
}

} // namespace gui
} // namespace ultra
