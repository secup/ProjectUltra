#include "codec_factory.hpp"
#include "ldpc_codec.hpp"
#include <algorithm>
#include <stdexcept>
#include <cctype>

namespace ultra {
namespace fec {

namespace {

// Convert string to lowercase for case-insensitive comparison
std::string toLower(const std::string& s) {
    std::string result = s;
    std::transform(result.begin(), result.end(), result.begin(),
                   [](unsigned char c) { return std::tolower(c); });
    return result;
}

// All known codec definitions
const std::vector<CodecInfo>& getCodecRegistry() {
    static const std::vector<CodecInfo> registry = {
        {
            CodecType::LDPC,
            "ldpc",
            "802.11n LDPC",
            "Low-Density Parity-Check code from IEEE 802.11n/ac. "
            "648-bit codewords, excellent performance within 0.5dB of Shannon limit.",
            {CodeRate::R1_4, CodeRate::R1_2, CodeRate::R2_3, CodeRate::R3_4, CodeRate::R5_6},
            648,
            true,   // supports soft decode
            true    // implemented
        },
    };
    return registry;
}

} // anonymous namespace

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

CodecPtr CodecFactory::createByName(const std::string& name, CodeRate rate) {
    return create(nameToType(name), rate);
}

// ============================================================================
// Information
// ============================================================================

std::vector<CodecInfo> CodecFactory::getAllCodecs() {
    return getCodecRegistry();
}

std::vector<CodecInfo> CodecFactory::getAvailableCodecs() {
    std::vector<CodecInfo> available;
    for (const auto& info : getCodecRegistry()) {
        if (info.is_implemented) {
            available.push_back(info);
        }
    }
    return available;
}

CodecInfo CodecFactory::getCodecInfo(CodecType type) {
    for (const auto& info : getCodecRegistry()) {
        if (info.type == type) {
            return info;
        }
    }
    throw std::runtime_error("Unknown codec type");
}

bool CodecFactory::isImplemented(CodecType type) {
    for (const auto& info : getCodecRegistry()) {
        if (info.type == type) {
            return info.is_implemented;
        }
    }
    return false;
}

// ============================================================================
// Utility
// ============================================================================

std::string CodecFactory::typeToName(CodecType type) {
    for (const auto& info : getCodecRegistry()) {
        if (info.type == type) {
            return info.name;
        }
    }
    return "unknown";
}

CodecType CodecFactory::nameToType(const std::string& name) {
    std::string lower_name = toLower(name);

    for (const auto& info : getCodecRegistry()) {
        if (toLower(info.name) == lower_name) {
            return info.type;
        }
    }

    // Also check display names
    for (const auto& info : getCodecRegistry()) {
        if (toLower(info.display_name) == lower_name) {
            return info.type;
        }
    }

    throw std::runtime_error("Unknown codec name: " + name);
}

} // namespace fec
} // namespace ultra
