#include "rx/data_shape.hpp"

#include <optional>

#include "base/rung.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm.hpp"
#include "rx/frame_span.hpp"

namespace ultra::rx {

std::optional<RungCode> rungOfShape(Modulation modulation, const fec::CodeSpec& code) {
    const RobustShape read{.modulation = modulation, .code = code};
    for (const Rung& rung : kRungs) {
        if (rung.waveform == Waveform::Ofdm) continue;
        if (sameShape(read, robustDataShape(rung))) return rung.code;
    }
    for (const Rung& rung : kRungs) {
        if (rung.waveform != Waveform::Ofdm || rung.modulation != modulation) continue;
        const fec::CodeSpec ofdm = ofdmDataCode(rung);
        if (ofdm == code) return rung.code;
    }
    return std::nullopt;
}

bool isDataCode(const fec::CodeSpec& code) {
    for (const Rung& rung : kRungs) {
        const fec::CodeSpec data =
            rung.waveform == Waveform::Ofdm ? ofdmDataCode(rung) : robustDataShape(rung).code;
        if (data == code) return true;
    }
    return false;
}

std::optional<OfdmDataShape> ofdmDataShape(const phy::OfdmGeometry& geometry, RungCode rung) {
    const Rung* entry = rungOfCode(rung);
    if (entry == nullptr || entry->waveform != Waveform::Ofdm) return std::nullopt;
    const fec::CodeSpec code = ofdmDataCode(*entry);
    const std::optional<phy::OfdmShape> shape = phy::ofdmShape(geometry, rung, code.air_bits);
    if (!shape) return std::nullopt;
    return OfdmDataShape{.shape = *shape, .code = code};
}

}  // namespace ultra::rx
